`timescale 1ns / 1ps

// ============================================================================
// Narrowband 2x / 4x / 8x Half-Band Interpolator Cascade (0 BRAM, 6 DSP48E1)
// ============================================================================
// Sits on the high-rate DAC side AFTER interp3_fir (57-tap -67.6 dB 3x FIR):
//   nb_div == 2'd0 : 1x combinational zero-latency bypass (2..8 MHz unchanged)
//   nb_div == 2'd1 : 2x  (HB11)                   ->  6x total w/ interp3 (1.0 MHz @ 6.857M, 750 kHz @ 5.143M)
//   nb_div == 2'd2 : 4x  (HB11 -> HB7_B)          -> 12x total w/ interp3 (500 kHz @ 6.857M, 333 kHz @ 4.571M)
//   nb_div == 2'd3 : 8x  (HB11 -> HB7_B -> HB7_A) -> 24x total w/ interp3 (250 kHz @ 6.857M full-duplex!)
//
// Each 2x polyphase half-band stage uses a tiny 8-entry input slip FIFO so
// upstream latency (interp3_fir 3 cycles or nested HB stages) and DAC
// backpressure never drop or duplicate a sample.
// ============================================================================

module nb_interp_hb (
    input  wire               clk,
    input  wire               rst_n,
    input  wire [1:0]         nb_div,    // 0=1x, 1=2x, 2=4x, 3=8x
    output wire               in_req,
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,
    input  wire               out_req,
    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q,
    output wire               out_clip
);
    wire               req_12, req_23;
    wire               v_12, v_23;
    wire               c1, c2, c3;
    wire signed [15:0] i_12, q_12, i_23, q_23;

    // Inner Stage C (enabled for 2x, 4x, 8x — tightest -79.15 dB Remez HB11 right after interp3_fir)
    nb_interp_hb11 u_hb11 (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (nb_div != 2'd0),
        .in_req    (in_req),
        .in_valid  (in_valid),
        .in_i      (in_i),
        .in_q      (in_q),
        .out_req   (req_12),
        .out_valid (v_12),
        .out_i     (i_12),
        .out_q     (q_12),
        .out_clip  (c1)
    );

    // Middle Stage B (enabled for 4x, 8x)
    nb_interp_hb7 u_hb7_b (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (nb_div >= 2'd2),
        .in_req    (req_12),
        .in_valid  (v_12),
        .in_i      (i_12),
        .in_q      (q_12),
        .out_req   (req_23),
        .out_valid (v_23),
        .out_i     (i_23),
        .out_q     (q_23),
        .out_clip  (c2)
    );

    // Outer Stage A (enabled for 8x only)
    nb_interp_hb7 u_hb7_a (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (nb_div == 2'd3),
        .in_req    (req_23),
        .in_valid  (v_23),
        .in_i      (i_23),
        .in_q      (q_23),
        .out_req   (out_req),
        .out_valid (out_valid),
        .out_i     (out_i),
        .out_q     (out_q),
        .out_clip  (c3)
    );

    assign out_clip = c1 | c2 | c3;
endmodule

/* verilator lint_off DECLFILENAME */
module nb_interp_hb11 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,
    output wire               in_req,
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,
    input  wire               out_req,
    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q,
    output wire               out_clip
);
    // 11-tap Remez equiripple 2x interpolator (unity DC gain):
    //   phase 0 (even): sr[3] (exact 1.0x center tap, 0 muls!)
    //   phase 1 (odd) : (C0*(sr[2]+sr[3]) + C1*(sr[1]+sr[4]) + C2*(sr[0]+sr[5]) + 8192) >>> 14
    localparam signed [15:0] C0 =  16'sd9704;
    localparam signed [15:0] C1 = -16'sd1766;
    localparam signed [15:0] C2 =  16'sd254;

    // 8-entry slip FIFO (absorbs arbitrary upstream latency & backpressure)
    reg signed [15:0] q_i [0:7];
    reg signed [15:0] q_q [0:7];
    reg [2:0]         q_wr, q_rd;
    reg [3:0]         q_cnt;

    reg signed [15:0] sr_i [0:5];
    reg signed [15:0] sr_q [0:5];
    reg               ph; // 0: pull + emit even; 1: emit odd

    assign in_req = en ? (out_req && !ph) : out_req;

    wire pop_now = en && out_req && ph;
    wire have_q  = (q_cnt != 4'd0);
    wire use_in  = !have_q && in_valid;
    wire signed [15:0] next_i = have_q ? q_i[q_rd] : (in_valid ? in_i : 16'sd0);
    wire signed [15:0] next_q = have_q ? q_q[q_rd] : (in_valid ? in_q : 16'sd0);

    // Stage 1: registered DSP multiplies on phase 1 (or pass center tap on phase 0)
    reg               s1_v;
    reg               s1_ph;
    reg signed [15:0] s1_even_i, s1_even_q;
    reg signed [32:0] m0_i, m1_i, m2_i;
    reg signed [32:0] m0_q, m1_q, m2_q;

    wire signed [16:0] p0_i = $signed({sr_i[2][15], sr_i[2]}) + $signed({sr_i[3][15], sr_i[3]});
    wire signed [16:0] p1_i = $signed({sr_i[1][15], sr_i[1]}) + $signed({sr_i[4][15], sr_i[4]});
    wire signed [16:0] p2_i = $signed({sr_i[0][15], sr_i[0]}) + $signed({sr_i[5][15], sr_i[5]});
    wire signed [16:0] p0_q = $signed({sr_q[2][15], sr_q[2]}) + $signed({sr_q[3][15], sr_q[3]});
    wire signed [16:0] p1_q = $signed({sr_q[1][15], sr_q[1]}) + $signed({sr_q[4][15], sr_q[4]});
    wire signed [16:0] p2_q = $signed({sr_q[0][15], sr_q[0]}) + $signed({sr_q[5][15], sr_q[5]});

    // Stage 2: sum + round/saturate (>>> 14 because 2x interpolation gain = 2 * Q15)
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [34:0] acc_i = $signed({{2{m0_i[32]}}, m0_i})
                             + $signed({{2{m1_i[32]}}, m1_i})
                             + $signed({{2{m2_i[32]}}, m2_i}) + 35'sd8192;
    wire signed [34:0] acc_q = $signed({{2{m0_q[32]}}, m0_q})
                             + $signed({{2{m1_q[32]}}, m1_q})
                             + $signed({{2{m2_q[32]}}, m2_q}) + 35'sd8192;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [20:0] sc_i = acc_i[34:14];
    wire signed [20:0] sc_q = acc_q[34:14];
    wire clip_odd = (sc_i > 21'sd32767) || (sc_i < -21'sd32768) ||
                    (sc_q > 21'sd32767) || (sc_q < -21'sd32768);

    function signed [15:0] sat16_21;
        input signed [20:0] v;
        begin
            if (v > 21'sd32767)       sat16_21 = 16'sd32767;
            else if (v < -21'sd32768) sat16_21 = -16'sd32768;
            else                      sat16_21 = v[15:0];
        end
    endfunction

    reg               v_r;
    reg               clip_r;
    reg signed [15:0] oi_r, oq_r;

    integer k;
    always @(posedge clk) begin
        if (!rst_n || !en) begin
            q_wr      <= 3'd0; q_rd <= 3'd0; q_cnt <= 4'd0;
            ph        <= 1'b0;
            s1_v      <= 1'b0; s1_ph <= 1'b0;
            s1_even_i <= 16'sd0; s1_even_q <= 16'sd0;
            m0_i      <= 33'sd0; m1_i <= 33'sd0; m2_i <= 33'sd0;
            m0_q      <= 33'sd0; m1_q <= 33'sd0; m2_q <= 33'sd0;
            v_r       <= 1'b0; clip_r <= 1'b0;
            oi_r      <= 16'sd0; oq_r <= 16'sd0;
            for (k = 0; k < 8; k = k + 1) begin q_i[k] <= 16'sd0; q_q[k] <= 16'sd0; end
            for (k = 0; k < 6; k = k + 1) begin sr_i[k] <= 16'sd0; sr_q[k] <= 16'sd0; end
        end else begin
            // Slip FIFO push/pop
            if (in_valid && !(pop_now && use_in)) begin
                if (q_cnt < 4'd8) begin
                    q_i[q_wr] <= in_i;
                    q_q[q_wr] <= in_q;
                    q_wr      <= q_wr + 3'd1;
                end
            end
            if (pop_now && have_q) begin
                q_rd <= q_rd + 3'd1;
            end
            case ({(in_valid && !(pop_now && use_in) && (q_cnt < 4'd8)), (pop_now && have_q)})
                2'b10: q_cnt <= q_cnt + 4'd1;
                2'b01: q_cnt <= q_cnt - 4'd1;
                default: ;
            endcase

            s1_v <= out_req;
            if (out_req) begin
                s1_ph     <= ph;
                s1_even_i <= sr_i[3];
                s1_even_q <= sr_q[3];
                if (ph) begin
                    m0_i <= p0_i * C0;
                    m1_i <= p1_i * C1;
                    m2_i <= p2_i * C2;
                    m0_q <= p0_q * C0;
                    m1_q <= p1_q * C1;
                    m2_q <= p2_q * C2;
                    // Shift in next baseband sample after launching odd-phase products
                    sr_i[0] <= next_i;
                    sr_q[0] <= next_q;
                    for (k = 1; k < 6; k = k + 1) begin
                        sr_i[k] <= sr_i[k - 1];
                        sr_q[k] <= sr_q[k - 1];
                    end
                end
                ph <= ~ph;
            end

            v_r <= s1_v;
            if (s1_v) begin
                if (s1_ph) begin
                    oi_r   <= sat16_21(sc_i);
                    oq_r   <= sat16_21(sc_q);
                    clip_r <= clip_odd;
                end else begin
                    oi_r   <= s1_even_i;
                    oq_r   <= s1_even_q;
                    clip_r <= 1'b0;
                end
            end else begin
                clip_r <= 1'b0;
            end
        end
    end

    assign out_valid = en ? v_r    : in_valid;
    assign out_i     = en ? oi_r   : in_i;
    assign out_q     = en ? oq_r   : in_q;
    assign out_clip  = en ? clip_r : 1'b0;
endmodule

module nb_interp_hb7 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,
    output wire               in_req,
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,
    input  wire               out_req,
    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q,
    output wire               out_clip
);
    // 7-tap CSD 2x interpolator (0 DSPs, unity DC gain):
    //   phase 0 (even): sr[2]
    //   phase 1 (odd) : (9*(sr[1]+sr[2]) - (sr[0]+sr[3]) + 8) >>> 4
    reg signed [15:0] q_i [0:7];
    reg signed [15:0] q_q [0:7];
    reg [2:0]         q_wr, q_rd;
    reg [3:0]         q_cnt;

    reg signed [15:0] sr_i [0:3];
    reg signed [15:0] sr_q [0:3];
    reg               ph;

    assign in_req = en ? (out_req && !ph) : out_req;

    wire pop_now = en && out_req && ph;
    wire have_q  = (q_cnt != 4'd0);
    wire use_in  = !have_q && in_valid;
    wire signed [15:0] next_i = have_q ? q_i[q_rd] : (in_valid ? in_i : 16'sd0);
    wire signed [15:0] next_q = have_q ? q_q[q_rd] : (in_valid ? in_q : 16'sd0);

    wire signed [16:0] p0_i = $signed({sr_i[1][15], sr_i[1]}) + $signed({sr_i[2][15], sr_i[2]});
    wire signed [16:0] p0_q = $signed({sr_q[1][15], sr_q[1]}) + $signed({sr_q[2][15], sr_q[2]});
    wire signed [16:0] p1_i = $signed({sr_i[0][15], sr_i[0]}) + $signed({sr_i[3][15], sr_i[3]});
    wire signed [16:0] p1_q = $signed({sr_q[0][15], sr_q[0]}) + $signed({sr_q[3][15], sr_q[3]});

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [20:0] acc_i = ($signed({{1{p0_i[16]}}, p0_i, 3'd0}) + $signed({{4{p0_i[16]}}, p0_i}))
                             - $signed({{4{p1_i[16]}}, p1_i}) + 21'sd8;
    wire signed [20:0] acc_q = ($signed({{1{p0_q[16]}}, p0_q, 3'd0}) + $signed({{4{p0_q[16]}}, p0_q}))
                             - $signed({{4{p1_q[16]}}, p1_q}) + 21'sd8;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [16:0] sc_i = acc_i[20:4];
    wire signed [16:0] sc_q = acc_q[20:4];
    wire clip_odd = (sc_i > 17'sd32767) || (sc_i < -17'sd32768) ||
                    (sc_q > 17'sd32767) || (sc_q < -17'sd32768);

    function signed [15:0] sat16_17;
        input signed [16:0] v;
        begin
            if (v > 17'sd32767)       sat16_17 = 16'sd32767;
            else if (v < -17'sd32768) sat16_17 = -16'sd32768;
            else                      sat16_17 = v[15:0];
        end
    endfunction

    reg               v_r;
    reg               clip_r;
    reg signed [15:0] oi_r, oq_r;

    integer k;
    always @(posedge clk) begin
        if (!rst_n || !en) begin
            q_wr   <= 3'd0; q_rd <= 3'd0; q_cnt <= 4'd0;
            ph     <= 1'b0;
            v_r    <= 1'b0; clip_r <= 1'b0;
            oi_r   <= 16'sd0; oq_r <= 16'sd0;
            for (k = 0; k < 8; k = k + 1) begin q_i[k] <= 16'sd0; q_q[k] <= 16'sd0; end
            for (k = 0; k < 4; k = k + 1) begin sr_i[k] <= 16'sd0; sr_q[k] <= 16'sd0; end
        end else begin
            if (in_valid && !(pop_now && use_in)) begin
                if (q_cnt < 4'd8) begin
                    q_i[q_wr] <= in_i;
                    q_q[q_wr] <= in_q;
                    q_wr      <= q_wr + 3'd1;
                end
            end
            if (pop_now && have_q) begin
                q_rd <= q_rd + 3'd1;
            end
            case ({(in_valid && !(pop_now && use_in) && (q_cnt < 4'd8)), (pop_now && have_q)})
                2'b10: q_cnt <= q_cnt + 4'd1;
                2'b01: q_cnt <= q_cnt - 4'd1;
                default: ;
            endcase

            v_r <= out_req;
            if (out_req) begin
                if (ph) begin
                    oi_r   <= sat16_17(sc_i);
                    oq_r   <= sat16_17(sc_q);
                    clip_r <= clip_odd;
                    sr_i[0] <= next_i;
                    sr_q[0] <= next_q;
                    for (k = 1; k < 4; k = k + 1) begin
                        sr_i[k] <= sr_i[k - 1];
                        sr_q[k] <= sr_q[k - 1];
                    end
                end else begin
                    oi_r   <= sr_i[2];
                    oq_r   <= sr_q[2];
                    clip_r <= 1'b0;
                end
                ph <= ~ph;
            end else begin
                clip_r <= 1'b0;
            end
        end
    end

    assign out_valid = en ? v_r    : in_valid;
    assign out_i     = en ? oi_r   : in_i;
    assign out_q     = en ? oq_r   : in_q;
    assign out_clip  = en ? clip_r : 1'b0;
endmodule
/* verilator lint_on DECLFILENAME */
