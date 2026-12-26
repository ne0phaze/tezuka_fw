`timescale 1ns / 1ps

// ============================================================================
// FPGA Analog NTSC (AM-VSB & FM-ATV) Hardware RX Baseband & Audio Demodulator
// ============================================================================
// Offloads the entire 9.6 MSPS (AM-VSB) and 14.4 MSPS (FM-ATV) per-sample RF
// demodulation, sound-carrier trapping, visual-carrier synchronous PLL, FM
// wideband quadrature discriminator, and 160 kHz -> 16 kHz FM sound subcarrier
// demodulator from the Zynq ARM Cortex-A9 into FPGA fabric:
//   - AM-VSB (ntsc_mode = 2'd1, 9.6 MSPS):
//       Complex IIR sound trap (r=15/16, deep notch at f_aud)
//       -> 2nd-order synchronous visual-carrier PLL (shared BRAM+DSP atan2)
//       -> linear Re{} CVBS video output packed 2:1 into 32-bit DMA words
//   - FM-ATV (ntsc_mode = 2'd2, 14.4 MSPS):
//       Wideband conjugate discriminator + shared 1-BRAM/1-DSP atan2 (>65 dB SNR)
//       -> exact 3-tap symmetric audio-subcarrier notch (e.g. 6.0 MHz null)
//       -> CVBS video output packed 2:1 into 32-bit DMA words
//   - Hardware Sound Subcarrier Demodulator (AM-VSB 4.5 MHz / FM-ATV 6.0 MHz):
//       24-bit NCO down-mix -> CIC decimate by 60/90 to 160 kHz -> time-shared
//       BRAM+DSP atan2 FM discriminator -> 75 us de-emphasis -> /10 to 16 kHz
//       packed {pcm1, pcm0} 32-bit words -> external 512x32 async audio FIFO.
//
// Packing 2x 16-bit real CVBS samples per 32-bit DMA word cuts DDR3 DMA
// bandwidth by 50% and cuts ARM NTSC RX CPU usage from ~75-85% down to ~8-12%!
// ============================================================================

module ntsc_rx_dsp (
    input  wire               clk,
    input  wire               rst_n,

    // Mode & configuration (latched in iq_clk domain via AXI CDC)
    input  wire [1:0]         ntsc_mode,      // 0=off, 1=AM-VSB, 2=FM-ATV
    input  wire               cfg_invert,     // 1=invert CVBS polarity
    input  wire               cfg_aud_en,     // 1=enable sound trap + HW audio demod
    input  wire               cfg_fm_notch_en,// 1=enable FM-ATV 3-tap audio notch
    input  wire [7:0]         cfg_aud_decim,  // 60 @ 9.6 MSPS, 90 @ 14.4 MSPS -> 160 kHz
    input  wire signed [15:0] cfg_fm_a0,      // Q15 center tap for 3-tap FM audio notch
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire signed [31:0] cfg_vc_w0,      // Nominal AM-VSB visual-carrier NCO step (top 24b used)
    input  wire [31:0]        cfg_aud_w0,     // Sound-subcarrier NCO step (top 24b used)
    input  wire [31:0]        cfg_trap1,      // {im[15:0], re[15:0]} Q14 e^(j*w_trap1)
    input  wire [31:0]        cfg_trap2,      // Reserved (kept for AXI reg map compatibility)
    /* verilator lint_on UNUSEDSIGNAL */

    // Raw 16-bit IQ samples from AD9363A
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,

    // Packed 2:1 CVBS output -> util_ad9361_adc_pack ({out_q=cvbs1, out_i=cvbs0})
    output reg                out_valid,
    output reg  [15:0]        out_i,
    output reg  [15:0]        out_q,

    // Hardware 16 kHz packed PCM audio output -> 512x32 async FIFO
    output reg                aud_word_valid,
    output reg  [31:0]        aud_word_data,

    // Live status telemetry
    output reg                vc_locked,
    output reg  [11:0]        iq_peak_out
);

    wire active = rst_n && (ntsc_mode != 2'd0);
    wire is_am  = (ntsc_mode == 2'd1);
    wire is_fm  = (ntsc_mode == 2'd2);

    // ------------------------------------------------------------------------
    // 32-entry Quarter-Wave Sine LUT (Q11: 0..2048, single lookup per sin/cos)
    // ------------------------------------------------------------------------
    function [11:0] qsin_lut;
        input [4:0] idx;
        begin
            case (idx)
                5'd0:  qsin_lut = 12'd0;     5'd1:  qsin_lut = 12'd100;
                5'd2:  qsin_lut = 12'd201;   5'd3:  qsin_lut = 12'd301;
                5'd4:  qsin_lut = 12'd400;   5'd5:  qsin_lut = 12'd498;
                5'd6:  qsin_lut = 12'd595;   5'd7:  qsin_lut = 12'd690;
                5'd8:  qsin_lut = 12'd784;   5'd9:  qsin_lut = 12'd875;
                5'd10: qsin_lut = 12'd965;   5'd11: qsin_lut = 12'd1052;
                5'd12: qsin_lut = 12'd1138;  5'd13: qsin_lut = 12'd1220;
                5'd14: qsin_lut = 12'd1300;  5'd15: qsin_lut = 12'd1376;
                5'd16: qsin_lut = 12'd1448;  5'd17: qsin_lut = 12'd1518;
                5'd18: qsin_lut = 12'd1583;  5'd19: qsin_lut = 12'd1645;
                5'd20: qsin_lut = 12'd1703;  5'd21: qsin_lut = 12'd1757;
                5'd22: qsin_lut = 12'd1806;  5'd23: qsin_lut = 12'd1852;
                5'd24: qsin_lut = 12'd1892;  5'd25: qsin_lut = 12'd1928;
                5'd26: qsin_lut = 12'd1960;  5'd27: qsin_lut = 12'd1987;
                5'd28: qsin_lut = 12'd2009;  5'd29: qsin_lut = 12'd2026;
                5'd30: qsin_lut = 12'd2038;  default: qsin_lut = 12'd2046;
            endcase
        end
    endfunction

    // Pre-fold quadrant index so Vivado instantiates 1x 32x11 LUT per sin/cos (4 total vs 8)
    function signed [12:0] sin_q11;
        input [6:0] ph;
        reg [4:0]  q_idx;
        reg [11:0] mag;
        begin
            q_idx   = ph[5] ? (5'd0 - ph[4:0]) : ph[4:0];
            mag     = (ph[5] && (ph[4:0] == 5'd0)) ? 12'd2048 : qsin_lut(q_idx);
            sin_q11 = ph[6] ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
        end
    endfunction

    function signed [12:0] cos_q11;
        input [6:0] ph;
        begin
            cos_q11 = sin_q11(ph + 7'd32);
        end
    endfunction

    function signed [15:0] sat16_20;
        input signed [19:0] v;
        begin
            if (v > 20'sd32767)       sat16_20 = 16'sd32767;
            else if (v < -20'sd32768) sat16_20 = -16'sd32768;
            else                      sat16_20 = v[15:0];
        end
    endfunction

    // ------------------------------------------------------------------------
    // Live ADC peak amplitude tracker (for status telemetry)
    // ------------------------------------------------------------------------
    wire [15:0] in_abs_i = in_i[15] ? (~in_i + 16'd1) : in_i;
    wire [15:0] in_abs_q = in_q[15] ? (~in_q + 16'd1) : in_q;
    wire [15:0] in_abs_m = (in_abs_i >= in_abs_q) ? in_abs_i : in_abs_q;
    reg  [14:0] pk_win_cnt;
    reg  [15:0] pk_win_max;

    // ------------------------------------------------------------------------
    // 1. AM-VSB Complex IIR Sound Trap (r = 15/16, 4 DSPs)
    //    y[n] = x[n] + e^(j*w_aud) * ((15/16)*y[n-1] - x[n-1])
    // ------------------------------------------------------------------------
    wire signed [15:0] t1_re = $signed(cfg_trap1[15:0]);
    wire signed [15:0] t1_im = $signed(cfg_trap1[31:16]);

    reg signed [15:0] prev_in_i, prev_in_q;
    reg signed [15:0] tr1_yi, tr1_yq;

    wire signed [17:0] d1_i = $signed({{2{tr1_yi[15]}}, tr1_yi}) - $signed({{6{tr1_yi[15]}}, tr1_yi[15:4]}) - $signed({{2{prev_in_i[15]}}, prev_in_i});
    wire signed [17:0] d1_q = $signed({{2{tr1_yq[15]}}, tr1_yq}) - $signed({{6{tr1_yq[15]}}, tr1_yq[15:4]}) - $signed({{2{prev_in_q[15]}}, prev_in_q});
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [34:0] rot1_i = (d1_i * t1_re) - (d1_q * t1_im) + 35'sd8192;
    wire signed [34:0] rot1_q = (d1_i * t1_im) + (d1_q * t1_re) + 35'sd8192;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [19:0] s1_i_20 = $signed({{4{in_i[15]}}, in_i}) + $signed(rot1_i[33:14]);
    wire signed [19:0] s1_q_20 = $signed({{4{in_q[15]}}, in_q}) + $signed(rot1_q[33:14]);
    wire signed [15:0] s1_i = sat16_20(s1_i_20);
    wire signed [15:0] s1_q = sat16_20(s1_q_20);

    reg               tr1_valid;
    reg signed [15:0] tr1_out_i, tr1_out_q;
    reg signed [15:0] fm_s1_i, fm_s1_q, fm_s1_pi, fm_s1_pq;

    // ------------------------------------------------------------------------
    // 2. Shared 4-DSP Complex Mixer (AM-VSB Carrier Down-Mix / FM-ATV Discrim)
    // ------------------------------------------------------------------------
    reg [23:0]        vc_ph;       // 24-bit NCO (0.57 Hz step @ 9.6 MSPS)
    reg signed [23:0] vc_freq;
    reg signed [15:0] vc_err_reg;  // Latched PLL phase error (strobe-rate-independent: works at 1x/2x/4x l_clk!)
    reg signed [19:0] vc_lpf_i, vc_lpf_q; // 16-bit + 4 fractional bits (DC gain 16x)
    reg [10:0]        vc_lock_cnt;

    wire signed [12:0] vc_c = cos_q11(vc_ph[23:17]);
    wire signed [12:0] vc_s = sin_q11(vc_ph[23:17]);

    wire signed [15:0] cm_ai = is_fm ? fm_s1_i  : tr1_out_i;
    wire signed [15:0] cm_aq = is_fm ? fm_s1_q  : tr1_out_q;
    wire signed [15:0] cm_bi = is_fm ? fm_s1_pi : $signed({{3{vc_c[12]}}, vc_c});
    wire signed [15:0] cm_bq = is_fm ? fm_s1_pq : $signed({{3{vc_s[12]}}, vc_s});

    wire signed [31:0] cm_p1 = cm_ai * cm_bi;
    wire signed [31:0] cm_p2 = cm_aq * cm_bq;
    wire signed [31:0] cm_p3 = cm_aq * cm_bi;
    wire signed [31:0] cm_p4 = cm_ai * cm_bq;
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] cm_re = $signed({cm_p1[31], cm_p1}) + $signed({cm_p2[31], cm_p2});
    wire signed [32:0] cm_im = $signed({cm_p3[31], cm_p3}) - $signed({cm_p4[31], cm_p4});
    /* verilator lint_on UNUSEDSIGNAL */

    reg               mx_valid;
    reg signed [32:0] mx_re, mx_im;
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] am_re_r = mx_re + 33'sd1024;
    wire signed [32:0] am_im_r = mx_im + 33'sd1024;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [15:0] am_bi_s = sat16_20($signed(am_re_r[30:11]));
    wire signed [15:0] am_bq_s = sat16_20($signed(am_im_r[30:11]));

    // Low-LUT sign-extension prescaler -> 13-bit signed atan2 input
    wire fm_hi = (mx_re[32:21] != {12{mx_re[32]}}) || (mx_im[32:21] != {12{mx_im[32]}});
    wire fm_md = (mx_re[32:15] != {18{mx_re[32]}}) || (mx_im[32:15] != {18{mx_im[32]}});
    wire signed [12:0] fm_cx_in = fm_hi ? mx_re[31:19] : (fm_md ? mx_re[21:9] : mx_re[15:3]);
    wire signed [12:0] fm_cy_in = fm_hi ? mx_im[31:19] : (fm_md ? mx_im[21:9] : mx_im[15:3]);

    wire vc_hi = (vc_lpf_i[19:12] != {8{vc_lpf_i[19]}}) || (vc_lpf_q[19:12] != {8{vc_lpf_q[19]}});
    wire signed [12:0] vc_cx_in = vc_hi ? vc_lpf_i[19:7] : vc_lpf_i[12:0];
    wire signed [12:0] vc_cy_in = vc_hi ? vc_lpf_q[19:7] : vc_lpf_q[12:0];

    wire signed [12:0] vid_cx = is_fm ? fm_cx_in : vc_cx_in;
    wire signed [12:0] vid_cy = is_fm ? fm_cy_in : vc_cy_in;

    // ------------------------------------------------------------------------
    // 3. Shared 2x RAMB18 (= 1.0 RAMB36) + 1-DSP48E1 atan2(y, x) (Video + Audio)
    //    Accuracy < 0.03 deg (>65 dB SNR), 1 sample/clock, ~200 LUTs total.
    // ------------------------------------------------------------------------
    reg               aud_mul_v;
    reg signed [15:0] aud_cur_i, aud_cur_q;
    reg signed [15:0] aud_prev_i, aud_prev_q;
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [32:0] aud_dre = (aud_cur_i * aud_prev_i) + (aud_cur_q * aud_prev_q);
    wire signed [32:0] aud_dim = (aud_cur_q * aud_prev_i) - (aud_cur_i * aud_prev_q);
    /* verilator lint_on UNUSEDSIGNAL */
    wire aud_hi = (aud_dre[32:21] != {12{aud_dre[32]}}) || (aud_dim[32:21] != {12{aud_dim[32]}});
    wire aud_md = (aud_dre[32:14] != {19{aud_dre[32]}}) || (aud_dim[32:14] != {19{aud_dim[32]}});
    wire signed [12:0] aud_cx = aud_hi ? aud_dre[31:19] : (aud_md ? aud_dre[21:9] : aud_dre[14:2]);
    wire signed [12:0] aud_cy = aud_hi ? aud_dim[31:19] : (aud_md ? aud_dim[21:9] : aud_dim[14:2]);

    // Mux: 160 kHz audio gets 1-cycle priority (1 in 60..90 samples)
    wire               at_v0   = aud_mul_v || mx_valid;
    wire               at_aud0 = aud_mul_v;
    wire signed [12:0] at_x0   = aud_mul_v ? aud_cx : vid_cx;
    wire signed [12:0] at_y0   = aud_mul_v ? aud_cy : vid_cy;

    wire        at_sx0 = at_x0[12];
    wire        at_sy0 = at_y0[12];
    wire [12:0] at_nx0 = -$signed(at_x0);
    wire [12:0] at_ny0 = -$signed(at_y0);
    wire [11:0] at_ax0 = at_sx0 ? (at_nx0[12] ? 12'hFFF : at_nx0[11:0]) : at_x0[11:0];
    wire [11:0] at_ay0 = at_sy0 ? (at_ny0[12] ? 12'hFFF : at_ny0[11:0]) : at_y0[11:0];
    wire        at_sw0 = (at_ay0 > at_ax0);
    wire [11:0] at_a0  = at_sw0 ? at_ay0 : at_ax0;
    wire [11:0] at_b0  = at_sw0 ? at_ax0 : at_ay0;
    wire        at_z0  = (at_a0 == 12'd0);

    // Priority normalize a into [512..1023] (10-bit unsigned, MSB=1 when a!=0)
    /* verilator lint_off UNUSEDSIGNAL */
    reg [9:0] at_an0;
    /* verilator lint_on UNUSEDSIGNAL */
    reg [9:0] at_bn0;
    always @(*) begin
        if      (at_a0[11]) begin at_an0 = at_a0[11:2];          at_bn0 = at_b0[11:2];          end
        else if (at_a0[10]) begin at_an0 = at_a0[10:1];          at_bn0 = at_b0[10:1];          end
        else if (at_a0[9])  begin at_an0 = at_a0[9:0];           at_bn0 = at_b0[9:0];           end
        else if (at_a0[8])  begin at_an0 = {at_a0[8:0], 1'd0};   at_bn0 = {at_b0[8:0], 1'd0};   end
        else if (at_a0[7])  begin at_an0 = {at_a0[7:0], 2'd0};   at_bn0 = {at_b0[7:0], 2'd0};   end
        else if (at_a0[6])  begin at_an0 = {at_a0[6:0], 3'd0};   at_bn0 = {at_b0[6:0], 3'd0};   end
        else if (at_a0[5])  begin at_an0 = {at_a0[5:0], 4'd0};   at_bn0 = {at_b0[5:0], 4'd0};   end
        else if (at_a0[4])  begin at_an0 = {at_a0[4:0], 5'd0};   at_bn0 = {at_b0[4:0], 5'd0};   end
        else if (at_a0[3])  begin at_an0 = {at_a0[3:0], 6'd0};   at_bn0 = {at_b0[3:0], 6'd0};   end
        else                begin at_an0 = {at_a0[2:0], 7'd0};   at_bn0 = {at_b0[2:0], 7'd0};   end
    end

    // Two explicit single-port RAMB18E1 ROMs = EXACTLY 1.0 RAMB36 total, 0 LUTs!
    //   inv_rom[0..511]  (512x16  = 0.5 RAMB36): round(65536*512 / a_norm)
    //   ang_rom[0..1023] (1024x14 = 0.5 RAMB36): round(atan(u/1024) * 32768 / pi)
    (* ram_style = "block" *) reg [15:0] inv_rom [0:511];
    (* ram_style = "block" *) reg [13:0] ang_rom [0:1023];
    `include "ntsc_atan_rom.vh"

    reg [15:0] inv_rd;
    reg [13:0] ang_rd;
    reg [9:0]  at_u2;

    always @(posedge clk) begin
        inv_rd <= inv_rom[at_an0[8:0]];
        ang_rd <= ang_rom[at_u2];
    end

    // Pipeline control & octant metadata (3 stages: 1=inv_rd, 2=u2, 3=ang_rd)
    reg       at_v1, at_aud1, at_sx1, at_sy1, at_sw1, at_z1, at_fh1;
    reg [9:0] at_b1;
    reg       at_v2, at_aud2, at_sx2, at_sy2, at_sw2, at_z2, at_fh2;
    reg       at_v3, at_aud3, at_sx3, at_sy3, at_sw3, at_z3, at_fh3;

    // Keep wire blocks Vivado DSP48E1 BREG absorption from stealing inv_rd off RAMB18E1
    (* keep = "true" *) wire [15:0] inv_rd_keep = inv_rd;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [25:0] at_prod = ({16'd0, at_b1} * {10'd0, inv_rd_keep}) + 26'd16384; // 10x16 -> 1 DSP48E1
    /* verilator lint_on UNUSEDSIGNAL */
    wire [9:0]  at_u_nxt = at_prod[25] ? 10'd1023 : at_prod[24:15];

    always @(posedge clk) begin
        if (!active) begin
            at_v1 <= 1'b0; at_aud1 <= 1'b0; at_sx1 <= 1'b0; at_sy1 <= 1'b0; at_sw1 <= 1'b0; at_z1 <= 1'b1; at_fh1 <= 1'b0; at_b1 <= 10'd0;
            at_v2 <= 1'b0; at_aud2 <= 1'b0; at_sx2 <= 1'b0; at_sy2 <= 1'b0; at_sw2 <= 1'b0; at_z2 <= 1'b1; at_fh2 <= 1'b0; at_u2 <= 10'd0;
            at_v3 <= 1'b0; at_aud3 <= 1'b0; at_sx3 <= 1'b0; at_sy3 <= 1'b0; at_sw3 <= 1'b0; at_z3 <= 1'b1; at_fh3 <= 1'b0;
        end else begin
            // Stage 1: aligned with inv_rd
            at_v1   <= at_v0;
            at_aud1 <= at_aud0;
            at_sx1  <= at_sx0;
            at_sy1  <= at_sy0;
            at_sw1  <= at_sw0;
            at_z1   <= at_z0;
            at_fh1  <= is_fm && mx_valid && aud_mul_v;
            at_b1   <= at_bn0;
            // Stage 2: 1-DSP multiply -> at_u2
            at_v2   <= at_v1;
            at_aud2 <= at_aud1;
            at_sx2  <= at_sx1;
            at_sy2  <= at_sy1;
            at_sw2  <= at_sw1;
            at_z2   <= at_z1;
            at_fh2  <= at_fh1;
            at_u2   <= at_u_nxt;
            // Stage 3: aligned with ang_rd
            at_v3   <= at_v2;
            at_aud3 <= at_aud2;
            at_sx3  <= at_sx2;
            at_sy3  <= at_sy2;
            at_sw3  <= at_sw2;
            at_z3   <= at_z2;
            at_fh3  <= at_fh2;
        end
    end

    // Octant unfold -> exact signed 16-bit phase in [-32768..+32767]
    wire [15:0] ang_q1   = at_sw3 ? (16'd16384 - {2'd0, ang_rd}) : {2'd0, ang_rd};
    wire [15:0] ang_half = at_sx3 ? (16'd32767 - ang_q1) : ang_q1;
    wire signed [15:0] atan_out_z = at_z3 ? 16'sd0 : (at_sy3 ? -$signed(ang_half) : $signed(ang_half));

    reg signed [15:0] fm_last_z;
    wire               cordic_out_v = (at_v3 && !at_aud3) || at_fh3;
    wire signed [15:0] cordic_out_z = (at_v3 && !at_aud3) ? atan_out_z : fm_last_z;
    wire               aud_ang_v    = at_v3 && at_aud3;

    // ------------------------------------------------------------------------
    // 4. FM-ATV Exact 3-Tap Symmetric Audio-Subcarrier Notch (2 DSPs, 0 LUT mults)
    //    y[n] = a0*x[n-1] + a1*(x[n] + x[n-2]), where a1 = (32768 - a0)/2
    // ------------------------------------------------------------------------
    reg signed [15:0] fm_z1, fm_z2;
    wire signed [16:0] fm_a1_s = (17'sd32768 - $signed({cfg_fm_a0[15], cfg_fm_a0})) >>> 1;
    wire signed [16:0] fm_sum2 = $signed({cordic_out_z[15], cordic_out_z}) + $signed({fm_z2[15], fm_z2});
    wire signed [31:0] fm_p0   = cfg_fm_a0 * fm_z1;        // 16x16 -> 1 DSP48E1
    wire signed [33:0] fm_p1   = fm_a1_s * fm_sum2;        // 17x17 -> 1 DSP48E1
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [33:0] fm_not_full = $signed({{2{fm_p0[31]}}, fm_p0}) + fm_p1 + 34'sd16384;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [15:0] fm_notched  = sat16_20($signed({fm_not_full[33], fm_not_full[33:15]}));
    wire signed [15:0] fm_cvbs_raw = cfg_fm_notch_en ? fm_notched : cordic_out_z;
    wire signed [15:0] fm_cvbs_out = cfg_invert ? -fm_cvbs_raw : fm_cvbs_raw;
    wire signed [15:0] am_cvbs_out = cfg_invert ? am_bi_s : -am_bi_s;

    // ------------------------------------------------------------------------
    // 5. Hardware Sound Subcarrier Demodulator (AM-VSB 4.5 MHz / FM-ATV 6.0 MHz)
    //    24-bit NCO down-mix -> CIC decimate to 160 kHz -> shared BRAM+DSP atan2 ->
    //    75 us de-emphasis -> /10 -> 16 kHz packed PCM
    // ------------------------------------------------------------------------
    reg [23:0]        aud_ph;
    wire signed [12:0] aud_c = cos_q11(aud_ph[23:17]);
    wire signed [12:0] aud_s = sin_q11(aud_ph[23:17]);

    wire               aud_in_v = cfg_aud_en && (is_am ? in_valid : cordic_out_v);
    wire signed [15:0] aud_in_i = is_am ? in_i : cordic_out_z;
    wire signed [15:0] aud_in_q = is_am ? in_q : 16'sd0;

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [29:0] aud_mix_i = (aud_in_i * aud_c) + (aud_in_q * aud_s);
    wire signed [29:0] aud_mix_q = (aud_in_q * aud_c) - (aud_in_i * aud_s);
    /* verilator lint_on UNUSEDSIGNAL */

    reg [7:0]         aud_cnt1;
    reg signed [23:0] aud_acc_i, aud_acc_q;

    reg signed [19:0] aud_deemph;   // Q4 fractional bits for clean 75 us de-emphasis
    reg [3:0]         aud_cnt2;
    reg signed [23:0] aud_acc2;
    reg               aud_pcm_half;
    reg signed [15:0] aud_pcm0;

    // ------------------------------------------------------------------------
    // Main Sequential Pipeline
    // ------------------------------------------------------------------------
    reg               pack_half;
    reg signed [15:0] pack_even;

    // 24-bit PLL clamp bounds around cfg_vc_w0[31:8] (+-250 kHz @ 9.6 MSPS = +-436907)
    wire signed [23:0] vc_w0_24 = $signed(cfg_vc_w0[31:8]);
    wire signed [24:0] vc_f_lo  = $signed({vc_w0_24[23], vc_w0_24}) - 25'sd436907;
    wire signed [24:0] vc_f_hi  = $signed({vc_w0_24[23], vc_w0_24}) + 25'sd436907;
    // Critically damped 2nd-order PLL (zeta=0.707, wn=8.4 kHz @ 9.6 MSPS): ki=>>>7, kp=<<<1
    wire signed [24:0] vc_f_try = $signed({vc_freq[23], vc_freq}) + $signed({{16{cordic_out_z[15]}}, cordic_out_z[15:7]});
    wire signed [23:0] vc_f_nxt = (vc_f_try > vc_f_hi) ? vc_f_hi[23:0] :
                                  (vc_f_try < vc_f_lo) ? vc_f_lo[23:0] : vc_f_try[23:0];

    wire [15:0] lpf_abs_i = vc_lpf_i[19] ? (~vc_lpf_i[19:4] + 16'd1) : vc_lpf_i[19:4];
    wire [15:0] lpf_abs_q = vc_lpf_q[19] ? (~vc_lpf_q[19:4] + 16'd1) : vc_lpf_q[19:4];
    wire        vc_sig_ok = ({1'b0, lpf_abs_i} + {1'b0, lpf_abs_q}) > 17'd16;
    wire [15:0] ph_abs    = cordic_out_z[15] ? (~cordic_out_z + 16'd1) : cordic_out_z;

    wire [7:0]  aud_dec_m1 = (cfg_aud_decim > 8'd2) ? (cfg_aud_decim - 8'd1) : 8'd59;
    // In AM-VSB, track transmitter RF crystal offset (vc_freq - vc_w0_24) onto sound subcarrier NCO (registered!)
    wire [23:0] vc_df_24   = vc_freq - vc_w0_24;
    reg  [23:0] aud_w_reg;

    always @(posedge clk) begin
        if (!active) begin
            pk_win_cnt     <= 15'd0;
            pk_win_max     <= 16'd0;
            iq_peak_out    <= 12'd0;
            prev_in_i      <= 16'sd0;
            prev_in_q      <= 16'sd0;
            tr1_yi         <= 16'sd0;
            tr1_yq         <= 16'sd0;
            tr1_valid      <= 1'b0;
            tr1_out_i      <= 16'sd0;
            tr1_out_q      <= 16'sd0;
            fm_s1_i        <= 16'sd0;
            fm_s1_q        <= 16'sd0;
            fm_s1_pi       <= 16'sd0;
            fm_s1_pq       <= 16'sd0;
            mx_valid       <= 1'b0;
            mx_re          <= 33'sd0;
            mx_im          <= 33'sd0;
            vc_ph          <= 24'd0;
            vc_freq        <= vc_w0_24;
            vc_err_reg     <= 16'sd0;
            vc_lpf_i       <= 20'sd0;
            vc_lpf_q       <= 20'sd0;
            vc_lock_cnt    <= 11'd0;
            vc_locked      <= 1'b0;
            fm_last_z      <= 16'sd0;
            fm_z1          <= 16'sd0;
            fm_z2          <= 16'sd0;
            pack_half      <= 1'b0;
            pack_even      <= 16'sd0;
            out_valid      <= 1'b0;
            out_i          <= 16'd0;
            out_q          <= 16'd0;
            aud_ph         <= 24'd0;
            aud_w_reg      <= cfg_aud_w0[31:8];
            aud_cnt1       <= 8'd0;
            aud_acc_i      <= 24'sd0;
            aud_acc_q      <= 24'sd0;
            aud_prev_i     <= 16'sd0;
            aud_prev_q     <= 16'sd0;
            aud_cur_i      <= 16'sd0;
            aud_cur_q      <= 16'sd0;
            aud_mul_v      <= 1'b0;
            aud_deemph     <= 20'sd0;
            aud_cnt2       <= 4'd0;
            aud_acc2       <= 24'sd0;
            aud_pcm_half   <= 1'b0;
            aud_pcm0       <= 16'sd0;
            aud_word_valid <= 1'b0;
            aud_word_data  <= 32'd0;
        end else begin
            out_valid      <= 1'b0;
            aud_word_valid <= 1'b0;
            aud_mul_v      <= 1'b0;

            // Live ADC peak amplitude tracker (~32K samples/window)
            if (in_valid) begin
                if (pk_win_cnt == 15'h7FFF) begin
                    iq_peak_out <= (pk_win_max > 16'd4095) ? 12'hFFF : pk_win_max[11:0];
                    pk_win_max  <= in_abs_m;
                    pk_win_cnt  <= 15'd0;
                end else begin
                    if (in_abs_m > pk_win_max) pk_win_max <= in_abs_m;
                    pk_win_cnt <= pk_win_cnt + 15'd1;
                end
            end

            // Stage 1: Sound Trap (AM-VSB) / Sample Delay (FM-ATV)
            tr1_valid <= in_valid;
            if (in_valid) begin
                if (is_am && cfg_aud_en) begin
                    tr1_yi    <= s1_i;
                    tr1_yq    <= s1_q;
                    tr1_out_i <= s1_i;
                    tr1_out_q <= s1_q;
                end else begin
                    tr1_out_i <= in_i;
                    tr1_out_q <= in_q;
                end
                fm_s1_i   <= in_i;
                fm_s1_q   <= in_q;
                fm_s1_pi  <= prev_in_i;
                fm_s1_pq  <= prev_in_q;
                prev_in_i <= in_i;
                prev_in_q <= in_q;
            end

            // Stage 2: Shared 4-DSP Complex Mixer / Discriminator
            mx_valid <= tr1_valid;
            if (tr1_valid) begin
                mx_re <= cm_re;
                mx_im <= cm_im;
                if (is_am) begin
                    vc_ph <= vc_ph + vc_freq + {{7{vc_err_reg[15]}}, vc_err_reg, 1'b0};
                end
            end

            // Stage 3: AM-VSB Visual-Carrier LPF + 2nd-Order PLL & CVBS Packing
            if (is_am) begin
                if (mx_valid) begin
                    vc_lpf_i <= vc_lpf_i - (vc_lpf_i >>> 4) + $signed({{4{am_bi_s[15]}}, am_bi_s});
                    vc_lpf_q <= vc_lpf_q - (vc_lpf_q >>> 4) + $signed({{4{am_bq_s[15]}}, am_bq_s});
                    if (!pack_half) begin
                        pack_even <= am_cvbs_out;
                        pack_half <= 1'b1;
                    end else begin
                        out_valid <= 1'b1;
                        out_i     <= pack_even;
                        out_q     <= am_cvbs_out;
                        pack_half <= 1'b0;
                    end
                end
                if (cordic_out_v) begin
                    if (vc_sig_ok) begin
                        vc_freq    <= vc_f_nxt;
                        vc_err_reg <= cordic_out_z;
                        if (ph_abs < 16'd4096) begin
                            if (vc_lock_cnt < 11'd1024) vc_lock_cnt <= vc_lock_cnt + 11'd1;
                            else                        vc_locked   <= 1'b1;
                        end else begin
                            if (vc_lock_cnt > 11'd8)    vc_lock_cnt <= vc_lock_cnt - 11'd8;
                            else begin
                                vc_lock_cnt <= 11'd0;
                                vc_locked   <= 1'b0;
                            end
                        end
                    end else begin
                        vc_err_reg  <= 16'sd0;
                        vc_lock_cnt <= 11'd0;
                        vc_locked   <= 1'b0;
                    end
                end
            end else if (is_fm) begin
                vc_locked <= 1'b0;
                if (at_v3 && !at_aud3) fm_last_z <= atan_out_z;
                if (cordic_out_v) begin
                    fm_z2 <= fm_z1;
                    fm_z1 <= cordic_out_z;
                    if (!pack_half) begin
                        pack_even <= fm_cvbs_out;
                        pack_half <= 1'b1;
                    end else begin
                        out_valid <= 1'b1;
                        out_i     <= pack_even;
                        out_q     <= fm_cvbs_out;
                        pack_half <= 1'b0;
                    end
                end
            end

            // Stage 4: Hardware Sound Subcarrier Demodulator (160 kHz -> 16 kHz PCM)
            aud_w_reg <= is_am ? (cfg_aud_w0[31:8] + vc_df_24) : cfg_aud_w0[31:8];
            if (aud_in_v) begin
                aud_ph <= aud_ph + aud_w_reg;
                if (aud_cnt1 >= aud_dec_m1) begin
                    begin : blk_aud_dec
                        /* verilator lint_off UNUSEDSIGNAL */
                        reg signed [23:0] ai_fin, aq_fin;
                        /* verilator lint_on UNUSEDSIGNAL */
                        ai_fin    = aud_acc_i + $signed({{5{aud_mix_i[29]}}, aud_mix_i[29:11]});
                        aq_fin    = aud_acc_q + $signed({{5{aud_mix_q[29]}}, aud_mix_q[29:11]});
                        aud_cur_i <= $signed(ai_fin[21:6]);
                        aud_cur_q <= $signed(aq_fin[21:6]);
                    end
                    aud_mul_v <= 1'b1;
                    aud_acc_i <= 24'sd0;
                    aud_acc_q <= 24'sd0;
                    aud_cnt1  <= 8'd0;
                end else begin
                    aud_acc_i <= aud_acc_i + $signed({{5{aud_mix_i[29]}}, aud_mix_i[29:11]});
                    aud_acc_q <= aud_acc_q + $signed({{5{aud_mix_q[29]}}, aud_mix_q[29:11]});
                    aud_cnt1  <= aud_cnt1 + 8'd1;
                end
            end

            if (aud_mul_v) begin
                aud_prev_i <= aud_cur_i;
                aud_prev_q <= aud_cur_q;
            end

            // Shared atan2 result for 160 kHz audio -> 75 us de-emphasis -> /10 16 kHz PCM
            if (aud_ang_v) begin
                begin : blk_aud_out
                    reg signed [19:0] d_err;
                    reg signed [19:0] d_nxt;
                    reg signed [23:0] a_sum;
                    /* verilator lint_off UNUSEDSIGNAL */
                    reg signed [23:0] pcm_sc;
                    /* verilator lint_on UNUSEDSIGNAL */
                    reg signed [15:0] pcm_16;
                    d_err  = $signed({atan_out_z, 4'd0}) - aud_deemph;
                    d_nxt  = aud_deemph + (d_err >>> 4) + (d_err >>> 6);
                    aud_deemph <= d_nxt;
                    a_sum  = aud_acc2 + $signed({{4{d_nxt[19]}}, d_nxt});
                    if (aud_cnt2 >= 4'd9) begin
                        pcm_sc = (a_sum >>> 7) + (a_sum >>> 9) + (a_sum >>> 10);
                        pcm_16 = sat16_20(pcm_sc[19:0]);
                        aud_acc2 <= 24'sd0;
                        aud_cnt2 <= 4'd0;
                        if (!aud_pcm_half) begin
                            aud_pcm0     <= pcm_16;
                            aud_pcm_half <= 1'b1;
                        end else begin
                            aud_word_valid <= 1'b1;
                            aud_word_data  <= {pcm_16, aud_pcm0};
                            aud_pcm_half   <= 1'b0;
                        end
                    end else begin
                        aud_acc2 <= a_sum;
                        aud_cnt2 <= aud_cnt2 + 4'd1;
                    end
                end
            end
        end
    end

endmodule
