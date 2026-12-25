`timescale 1ns / 1ps

// ============================================================================
// Narrowband 2x / 4x / 8x Half-Band Decimator Cascade (0 BRAM, 6 DSP48E1)
// ============================================================================
// Sits on the high-rate ADC side ahead of decim3_fir (41-tap 3x Remez FIR):
//   nb_div == 2'd0 : 1x combinational zero-latency bypass (2..8 MHz unchanged)
//   nb_div == 2'd1 : 2x  (HB11)                 ->  6x total w/ decim3 (1.0 MHz @ 6.857M, 750 kHz @ 5.143M)
//   nb_div == 2'd2 : 4x  (HB7_B -> HB11)        -> 12x total w/ decim3 (500 kHz @ 6.857M, 333 kHz @ 4.571M)
//   nb_div == 2'd3 : 8x  (HB7_A -> HB7_B -> HB11) -> 24x total w/ decim3 (250 kHz @ 6.857M full-duplex!)
//
// Filter specifications (exact linear-phase half-band, unity DC gain):
//   - HB7  (0 DSPs): [-1, 0, +9, +16, +9, 0, -1] / 32
//       Stage A (24x -> 12x, fp=0.0174): +/-0.0003 dB PB, -90 dB SB
//       Stage B (12x ->  6x, fp=0.0347): +/-0.004  dB PB, -66 dB SB
//   - HB11 (6 DSPs): [254, 0, -1766, 0, 9704, 16384, 9704, 0, -1766, 0, 254] / 32768
//       Stage C ( 6x ->  3x, fp=0.0694): +/-0.0010 dB PB, -79.15 dB SB
// ============================================================================

module nb_decim_hb (
    input  wire               clk,
    input  wire               rst_n,
    input  wire [1:0]         nb_div,    // 0=1x, 1=2x, 2=4x, 3=8x
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,
    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q
);
    wire               s1_v, s2_v;
    wire signed [15:0] s1_i, s1_q, s2_i, s2_q;

    // Outer Stage A (enabled for 8x only)
    nb_decim_hb7 u_hb7_a (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (nb_div == 2'd3),
        .in_valid  (in_valid),
        .in_i      (in_i),
        .in_q      (in_q),
        .out_valid (s1_v),
        .out_i     (s1_i),
        .out_q     (s1_q)
    );

    // Middle Stage B (enabled for 4x and 8x)
    nb_decim_hb7 u_hb7_b (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (nb_div >= 2'd2),
        .in_valid  (s1_v),
        .in_i      (s1_i),
        .in_q      (s1_q),
        .out_valid (s2_v),
        .out_i     (s2_i),
        .out_q     (s2_q)
    );

    // Inner Stage C (enabled for 2x, 4x, and 8x — tightest -79.15 dB Remez HB11 next to decim3_fir)
    nb_decim_hb11 u_hb11 (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (nb_div != 2'd0),
        .in_valid  (s2_v),
        .in_i      (s2_i),
        .in_q      (s2_q),
        .out_valid (out_valid),
        .out_i     (out_i),
        .out_q     (out_q)
    );
endmodule

/* verilator lint_off DECLFILENAME */
module nb_decim_hb7 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,
    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q
);
    // 7-tap shift register: x[0]=newest .. x[6]=oldest; center=x[3]
    reg signed [15:0] sr_i [0:6];
    reg signed [15:0] sr_q [0:6];
    reg               ph;
    reg               v_r;
    reg signed [15:0] oi_r, oq_r;

    // Symmetric sums (center=sr[3]*16, pair0=(sr[2]+sr[4])*9, pair1=-(sr[0]+sr[6]))
    wire signed [16:0] p0_i = $signed({sr_i[2][15], sr_i[2]}) + $signed({sr_i[4][15], sr_i[4]});
    wire signed [16:0] p0_q = $signed({sr_q[2][15], sr_q[2]}) + $signed({sr_q[4][15], sr_q[4]});
    wire signed [16:0] p1_i = $signed({sr_i[0][15], sr_i[0]}) + $signed({sr_i[6][15], sr_i[6]});
    wire signed [16:0] p1_q = $signed({sr_q[0][15], sr_q[0]}) + $signed({sr_q[6][15], sr_q[6]});

    // 9*p0 = (p0 << 3) + p0; center*16 = sr[3] << 4; total / 32 with +16 rounding
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [21:0] acc_i = ($signed({{2{sr_i[3][15]}}, sr_i[3], 4'd0}))
                             + ($signed({{2{p0_i[16]}}, p0_i, 3'd0}) + $signed({{5{p0_i[16]}}, p0_i}))
                             - $signed({{5{p1_i[16]}}, p1_i}) + 22'sd16;
    wire signed [21:0] acc_q = ($signed({{2{sr_q[3][15]}}, sr_q[3], 4'd0}))
                             + ($signed({{2{p0_q[16]}}, p0_q, 3'd0}) + $signed({{5{p0_q[16]}}, p0_q}))
                             - $signed({{5{p1_q[16]}}, p1_q}) + 22'sd16;
    /* verilator lint_on UNUSEDSIGNAL */

    wire signed [16:0] sc_i = acc_i[21:5];
    wire signed [16:0] sc_q = acc_q[21:5];

    function signed [15:0] sat16_17;
        input signed [16:0] v;
        begin
            if (v > 17'sd32767)       sat16_17 = 16'sd32767;
            else if (v < -17'sd32768) sat16_17 = -16'sd32768;
            else                      sat16_17 = v[15:0];
        end
    endfunction

    integer k;
    always @(posedge clk) begin
        if (!rst_n || !en) begin
            ph   <= 1'b0;
            v_r  <= 1'b0;
            oi_r <= 16'sd0;
            oq_r <= 16'sd0;
            for (k = 0; k < 7; k = k + 1) begin
                sr_i[k] <= 16'sd0;
                sr_q[k] <= 16'sd0;
            end
        end else begin
            v_r <= 1'b0;
            if (in_valid) begin
                sr_i[0] <= in_i;
                sr_q[0] <= in_q;
                for (k = 1; k < 7; k = k + 1) begin
                    sr_i[k] <= sr_i[k - 1];
                    sr_q[k] <= sr_q[k - 1];
                end
                ph <= ~ph;
                if (ph) begin
                    v_r  <= 1'b1;
                    oi_r <= sat16_17(sc_i);
                    oq_r <= sat16_17(sc_q);
                end
            end
        end
    end

    assign out_valid = en ? v_r  : in_valid;
    assign out_i     = en ? oi_r : in_i;
    assign out_q     = en ? oq_r : in_q;
endmodule

module nb_decim_hb11 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,
    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q
);
    // 11-tap Remez equiripple HB (Q15: center=16384, odd=[9704, -1766, 254], -79.15 dB SB)
    localparam signed [15:0] C0 =  16'sd9704;
    localparam signed [15:0] C1 = -16'sd1766;
    localparam signed [15:0] C2 =  16'sd254;

    reg signed [15:0] sr_i [0:10];
    reg signed [15:0] sr_q [0:10];
    reg               ph;

    // Stage 1: pre-add symmetric pairs -> 6 DSP48E1 multiplies (registered)
    reg               s1_v;
    reg signed [15:0] s1_ci, s1_cq;
    reg signed [32:0] m0_i, m1_i, m2_i;
    reg signed [32:0] m0_q, m1_q, m2_q;

    wire signed [16:0] p0_i = $signed({sr_i[4][15], sr_i[4]}) + $signed({sr_i[6][15], sr_i[6]});
    wire signed [16:0] p1_i = $signed({sr_i[2][15], sr_i[2]}) + $signed({sr_i[8][15], sr_i[8]});
    wire signed [16:0] p2_i = $signed({sr_i[0][15], sr_i[0]}) + $signed({sr_i[10][15], sr_i[10]});
    wire signed [16:0] p0_q = $signed({sr_q[4][15], sr_q[4]}) + $signed({sr_q[6][15], sr_q[6]});
    wire signed [16:0] p1_q = $signed({sr_q[2][15], sr_q[2]}) + $signed({sr_q[8][15], sr_q[8]});
    wire signed [16:0] p2_q = $signed({sr_q[0][15], sr_q[0]}) + $signed({sr_q[10][15], sr_q[10]});

    // Stage 2: sum + round/saturate (>> 15)
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [34:0] acc_i = $signed({{5{s1_ci[15]}}, s1_ci, 14'd0})
                             + $signed({{2{m0_i[32]}}, m0_i})
                             + $signed({{2{m1_i[32]}}, m1_i})
                             + $signed({{2{m2_i[32]}}, m2_i}) + 35'sd16384;
    wire signed [34:0] acc_q = $signed({{5{s1_cq[15]}}, s1_cq, 14'd0})
                             + $signed({{2{m0_q[32]}}, m0_q})
                             + $signed({{2{m1_q[32]}}, m1_q})
                             + $signed({{2{m2_q[32]}}, m2_q}) + 35'sd16384;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [19:0] sc_i = acc_i[34:15];
    wire signed [19:0] sc_q = acc_q[34:15];

    function signed [15:0] sat16_20;
        input signed [19:0] v;
        begin
            if (v > 20'sd32767)       sat16_20 = 16'sd32767;
            else if (v < -20'sd32768) sat16_20 = -16'sd32768;
            else                      sat16_20 = v[15:0];
        end
    endfunction

    reg               v_r;
    reg signed [15:0] oi_r, oq_r;

    integer k;
    always @(posedge clk) begin
        if (!rst_n || !en) begin
            ph    <= 1'b0;
            s1_v  <= 1'b0;
            s1_ci <= 16'sd0; s1_cq <= 16'sd0;
            m0_i  <= 33'sd0; m1_i <= 33'sd0; m2_i <= 33'sd0;
            m0_q  <= 33'sd0; m1_q <= 33'sd0; m2_q <= 33'sd0;
            v_r   <= 1'b0;
            oi_r  <= 16'sd0; oq_r <= 16'sd0;
            for (k = 0; k < 11; k = k + 1) begin
                sr_i[k] <= 16'sd0;
                sr_q[k] <= 16'sd0;
            end
        end else begin
            s1_v <= 1'b0;
            if (in_valid) begin
                sr_i[0] <= in_i;
                sr_q[0] <= in_q;
                for (k = 1; k < 11; k = k + 1) begin
                    sr_i[k] <= sr_i[k - 1];
                    sr_q[k] <= sr_q[k - 1];
                end
                ph <= ~ph;
                if (ph) begin
                    s1_v  <= 1'b1;
                    s1_ci <= sr_i[5];
                    s1_cq <= sr_q[5];
                    m0_i  <= p0_i * C0;
                    m1_i  <= p1_i * C1;
                    m2_i  <= p2_i * C2;
                    m0_q  <= p0_q * C0;
                    m1_q  <= p1_q * C1;
                    m2_q  <= p2_q * C2;
                end
            end

            v_r <= s1_v;
            if (s1_v) begin
                oi_r <= sat16_20(sc_i);
                oq_r <= sat16_20(sc_q);
            end
        end
    end

    assign out_valid = en ? v_r  : in_valid;
    assign out_i     = en ? oi_r : in_i;
    assign out_q     = en ? oq_r : in_q;
endmodule
/* verilator lint_on DECLFILENAME */
