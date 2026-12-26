`timescale 1ns / 1ps

// ============================================================================
// Memoryless Hardware PA Pre-Distortion (DPD) Complex AM-AM / AM-PM LUT
// ============================================================================
// Sits post-interpolator (full AD9363A DAC sample rate) so 3rd/5th-order
// pre-distortion intermodulation products pass cleanly to the external PA/LNA
// to cancel spectral regrowth shoulders and linearize 64-QAM / 256-QAM peaks.
//
// Architecture:
//   - 128-entry x 32-bit True Dual-Port BRAM (0.5 RAMB36 = 1x RAMB18E1)
//     * Port A (wr_clk = s_axi_aclk, 100 MHz): AXI4-Lite read/write access
//     * Port B (clk = iq_clk): indexed by radial envelope r = |I + jQ| [14:8]
//     * Format: {g_q[15:0], g_i[15:0]} signed Q13 (8192 = +1.0, range +-4.0x)
//     * Power-on init: identity {0, +8192} across all 128 entries
//   - 0-DSP 3-segment alpha-max + beta-min envelope detector (+-0.5% accuracy)
//   - 4-DSP48E1 complex multiplier + Q13 rounding + 16-bit saturation
//   - Zero-overhead bit-exact bypass when dpd_en == 0
// ============================================================================

module tx_dpd_lut (
    // Port A: AXI-Lite configuration (100 MHz s_axi_aclk)
    input  wire        wr_clk,
    input  wire        wr_en,
    input  wire [6:0]  wr_addr,
    input  wire [31:0] wr_data,
    input  wire [6:0]  rd_addr_axi,
    output reg  [31:0] rd_data_axi,

    // Port B: Baseband TX DAC datapath (iq_clk)
    input  wire        clk,
    input  wire        rst_n,
    input  wire        dpd_en,

    input  wire        in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,

    output wire        out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q,
    output wire        out_clip
);

    // 128 x 32-bit complex gain table (initialized to identity: g_i = 8192, g_q = 0)
    (* ram_style = "block" *) reg [31:0] dpd_mem [0:127];
    integer idx_i;
    initial begin
        for (idx_i = 0; idx_i < 128; idx_i = idx_i + 1)
            dpd_mem[idx_i] = 32'h0000_2000; // Q13: 1.0 + j0.0
    end

    // Port A: AXI4-Lite write & synchronous readback (s_axi_aclk)
    // Single muxed address per port so Vivado infers 1x RAMB18E1 TDP cleanly.
    wire [6:0] port_a_addr = wr_en ? wr_addr : rd_addr_axi;
    always @(posedge wr_clk) begin
        if (wr_en)
            dpd_mem[port_a_addr] <= wr_data;
        else
            rd_data_axi <= dpd_mem[port_a_addr];
    end

    // Stage 1: 0-DSP 3-segment radial envelope |I + jQ| -> 7-bit LUT index [14:8]
    wire signed [16:0] ni    = -$signed({in_i[15], in_i});
    wire signed [16:0] nq    = -$signed({in_q[15], in_q});
    wire [16:0]        abs_i = in_i[15] ? ni[16:0] : {1'b0, in_i};
    wire [16:0]        abs_q = in_q[15] ? nq[16:0] : {1'b0, in_q};
    wire [16:0]        mag_a = (abs_i >= abs_q) ? abs_i : abs_q;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [16:0]        mag_b = (abs_i >= abs_q) ? abs_q : abs_i;
    /* verilator lint_on UNUSEDSIGNAL */

    wire [17:0] r_s0 = {1'b0, mag_a} + {4'd0, mag_b[16:3]};
    wire [17:0] r_s1 = {1'b0, mag_a} - {5'd0, mag_a[16:4]} + {3'd0, mag_b[16:2]} + {4'd0, mag_b[16:3]};
    wire [17:0] r_s2 = {1'b0, mag_a} - {4'd0, mag_a[16:3]} - {6'd0, mag_a[16:5]} + {2'd0, mag_b[16:1]} + {5'd0, mag_b[16:4]};
    wire [17:0] r_01 = (r_s0 >= r_s1) ? r_s0 : r_s1;
    wire [17:0] r_18 = (r_01 >= r_s2) ? r_01 : r_s2;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [14:0] r_clamped = (|r_18[17:15]) ? 15'h7FFF : r_18[14:0];
    /* verilator lint_on UNUSEDSIGNAL */
    wire [6:0]  lut_addr  = r_clamped[14:8];

    reg               s1_valid;
    reg signed [15:0] s1_i;
    reg signed [15:0] s1_q;
    reg [31:0]        s1_lut;

    // Port B BRAM read (no reset on BRAM output reg to ensure clean RAMB18E1 inference)
    always @(posedge clk) begin
        if (in_valid && dpd_en)
            s1_lut <= dpd_mem[lut_addr];
    end

    // Stage 2: Complex multiply (s1_i + j*s1_q) * (g_i + j*g_q) >>> 13 + saturate
    // Keep wire blocks Vivado DSP48E1 BREG absorption from stealing s1_lut off RAMB18E1
    // (prevents LUTRAM fallback and eliminates fake clk_fpga_0 -> iq_clk hold paths).
    (* keep = "true" *) wire [31:0] s1_lut_keep = s1_lut;
    wire signed [15:0] g_i = $signed(s1_lut_keep[15:0]);
    wire signed [15:0] g_q = $signed(s1_lut_keep[31:16]);

    wire signed [31:0] p_ii = s1_i * g_i;
    wire signed [31:0] p_qq = s1_q * g_q;
    wire signed [31:0] p_iq = s1_i * g_q;
    wire signed [31:0] p_qi = s1_q * g_i;

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] re_sum = {p_ii[31], p_ii} - {p_qq[31], p_qq} + 33'sd4096;
    wire signed [32:0] im_sum = {p_iq[31], p_iq} + {p_qi[31], p_qi} + 33'sd4096;
    /* verilator lint_on UNUSEDSIGNAL */

    wire signed [19:0] re_20  = re_sum[32:13];
    wire signed [19:0] im_20  = im_sum[32:13];
    wire               clip_i = (re_20 > 20'sd32767) || (re_20 < -20'sd32768);
    wire               clip_q = (im_20 > 20'sd32767) || (im_20 < -20'sd32768);

    function signed [15:0] sat16_20;
        input signed [19:0] v;
        begin
            if (v > 20'sd32767)
                sat16_20 = 16'sd32767;
            else if (v < -20'sd32768)
                sat16_20 = -16'sd32768;
            else
                sat16_20 = v[15:0];
        end
    endfunction

    reg               s2_valid;
    reg               s2_clip;
    reg signed [15:0] s2_i;
    reg signed [15:0] s2_q;

    always @(posedge clk) begin
        if (!rst_n || !dpd_en) begin
            s1_valid <= 1'b0;
            s1_i     <= 16'sd0;
            s1_q     <= 16'sd0;
            s2_valid <= 1'b0;
            s2_clip  <= 1'b0;
            s2_i     <= 16'sd0;
            s2_q     <= 16'sd0;
        end else begin
            s1_valid <= in_valid;
            if (in_valid) begin
                s1_i <= in_i;
                s1_q <= in_q;
            end
            s2_valid <= s1_valid;
            s2_clip  <= s1_valid && (clip_i || clip_q);
            if (s1_valid) begin
                s2_i <= sat16_20(re_20);
                s2_q <= sat16_20(im_20);
            end
        end
    end

    assign out_valid = dpd_en ? s2_valid : in_valid;
    assign out_i     = dpd_en ? s2_i     : in_i;
    assign out_q     = dpd_en ? s2_q     : in_q;
    assign out_clip  = dpd_en ? s2_clip  : 1'b0;

endmodule
