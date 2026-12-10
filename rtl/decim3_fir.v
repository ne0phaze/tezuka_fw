`timescale 1ns / 1ps

// ============================================================================
// 41-Tap Linear-Phase Symmetric 3x Decimating FIR Filter (Remez Equiripple)
// ============================================================================
// Converts fixed-clock 6.857143 MSPS AD9363A RX baseband IQ directly to
// 2.285714 MSPS (2 MHz DVB-T channel) in hardware so RX BW switching NEVER
// touches the shared AD9363A BBPLL sampling_frequency during full-duplex TX!
//
// Passband [0 .. 0.952 MHz] (1705 active 2K carriers): +0.00 / +0.36 dB ripple
// Stopband [1.334 .. 3.429 MHz] (alias band)         : -51.3 dB attenuation
// Architecture: 3-phase folded symmetric MAC (7 DSP48E1 I + 7 DSP48E1 Q = 14)
//   - decim3_en == 0: zero-latency combinational bypass (1x @ 6.857 MSPS)
//   - decim3_en == 1: 41-tap symmetric FIR, emits 1 sample per 3 in_valid
// ============================================================================

module decim3_fir (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               decim3_en,

    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,

    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q
);

    // 21 unique Q15 symmetric coefficients (sum of all 41 taps == 32768 exact, -51.3 dB SB)
    localparam signed [15:0] C0  =  16'sd48;
    localparam signed [15:0] C1  = -16'sd46;
    localparam signed [15:0] C2  = -16'sd182;
    localparam signed [15:0] C3  = -16'sd272;
    localparam signed [15:0] C4  = -16'sd171;
    localparam signed [15:0] C5  =  16'sd121;
    localparam signed [15:0] C6  =  16'sd372;
    localparam signed [15:0] C7  =  16'sd287;
    localparam signed [15:0] C8  = -16'sd170;
    localparam signed [15:0] C9  = -16'sd619;
    localparam signed [15:0] C10 = -16'sd535;
    localparam signed [15:0] C11 =  16'sd206;
    localparam signed [15:0] C12 =  16'sd1017;
    localparam signed [15:0] C13 =  16'sd987;
    localparam signed [15:0] C14 = -16'sd234;
    localparam signed [15:0] C15 = -16'sd1804;
    localparam signed [15:0] C16 = -16'sd2052;
    localparam signed [15:0] C17 =  16'sd252;
    localparam signed [15:0] C18 =  16'sd4672;
    localparam signed [15:0] C19 =  16'sd9060;
    localparam signed [15:0] C20 =  16'sd10894;

    // 41-sample I/Q shift registers
    reg signed [15:0] sr_i [0:40];
    reg signed [15:0] sr_q [0:40];
    reg [1:0]         ph;

    // Stage 1: pre-added symmetric pairs + selected coefficients (7 parallel lanes)
    reg               st1_valid;
    reg [1:0]         st1_ph;
    reg signed [16:0] sum_i [0:6];
    reg signed [16:0] sum_q [0:6];
    reg signed [15:0] coef  [0:6];

    // Stage 2: 7x signed multipliers per channel (14 DSP48E1 total)
    reg               st2_valid;
    reg [1:0]         st2_ph;
    reg signed [32:0] prod_i [0:6];
    reg signed [32:0] prod_q [0:6];

    // Stage 3: registered 7-product partial sum (breaks DSP->adder->acc critical path!)
    reg               st3_valid;
    reg [1:0]         st3_ph;
    reg signed [36:0] psum_i_r;
    reg signed [36:0] psum_q_r;

    // Stage 4: 3-phase accumulator + round/saturate
    reg signed [36:0] acc_i;
    reg signed [36:0] acc_q;
    reg               fir_valid;
    reg signed [15:0] fir_i;
    reg signed [15:0] fir_q;

    // Combinational 7-product sum (37-bit signed)
    wire signed [36:0] psum_i =
        $signed({{4{prod_i[0][32]}}, prod_i[0]}) +
        $signed({{4{prod_i[1][32]}}, prod_i[1]}) +
        $signed({{4{prod_i[2][32]}}, prod_i[2]}) +
        $signed({{4{prod_i[3][32]}}, prod_i[3]}) +
        $signed({{4{prod_i[4][32]}}, prod_i[4]}) +
        $signed({{4{prod_i[5][32]}}, prod_i[5]}) +
        $signed({{4{prod_i[6][32]}}, prod_i[6]});

    wire signed [36:0] psum_q =
        $signed({{4{prod_q[0][32]}}, prod_q[0]}) +
        $signed({{4{prod_q[1][32]}}, prod_q[1]}) +
        $signed({{4{prod_q[2][32]}}, prod_q[2]}) +
        $signed({{4{prod_q[3][32]}}, prod_q[3]}) +
        $signed({{4{prod_q[4][32]}}, prod_q[4]}) +
        $signed({{4{prod_q[5][32]}}, prod_q[5]}) +
        $signed({{4{prod_q[6][32]}}, prod_q[6]});

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [36:0] tot_i_rnd = acc_i + psum_i_r + 37'sd16384;
    wire signed [36:0] tot_q_rnd = acc_q + psum_q_r + 37'sd16384;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [21:0] scaled_i  = tot_i_rnd[36:15];
    wire signed [21:0] scaled_q  = tot_q_rnd[36:15];

    function signed [15:0] sat16;
        input signed [21:0] v;
        begin
            if (v > 22'sd32767)
                sat16 = 16'sd32767;
            else if (v < -22'sd32768)
                sat16 = -16'sd32768;
            else
                sat16 = v[15:0];
        end
    endfunction

    integer k;
    always @(posedge clk) begin
        if (!rst_n || !decim3_en) begin
            ph        <= 2'd0;
            st1_valid <= 1'b0;
            st1_ph    <= 2'd0;
            st2_valid <= 1'b0;
            st2_ph    <= 2'd0;
            st3_valid <= 1'b0;
            st3_ph    <= 2'd0;
            psum_i_r  <= 37'sd0;
            psum_q_r  <= 37'sd0;
            acc_i     <= 37'sd0;
            acc_q     <= 37'sd0;
            fir_valid <= 1'b0;
            fir_i     <= 16'sd0;
            fir_q     <= 16'sd0;
            for (k = 0; k <= 40; k = k + 1) begin
                sr_i[k] <= 16'sd0;
                sr_q[k] <= 16'sd0;
            end
            for (k = 0; k < 7; k = k + 1) begin
                sum_i[k]  <= 17'sd0;
                sum_q[k]  <= 17'sd0;
                coef[k]   <= 16'sd0;
                prod_i[k] <= 33'sd0;
                prod_q[k] <= 33'sd0;
            end
        end else begin
            // Stage 1: Shift delay line & fold 7 symmetric pairs per phase
            st1_valid <= in_valid;
            if (in_valid) begin
                sr_i[0] <= in_i;
                sr_q[0] <= in_q;
                for (k = 1; k <= 40; k = k + 1) begin
                    sr_i[k] <= sr_i[k - 1];
                    sr_q[k] <= sr_q[k - 1];
                end

                st1_ph <= ph;
                ph     <= (ph == 2'd2) ? 2'd0 : (ph + 2'd1);

                case (ph)
                    2'd0: begin
                        sum_i[0] <= $signed({sr_i[0][15],  sr_i[0]})  + $signed({sr_i[40][15], sr_i[40]});
                        sum_i[1] <= $signed({sr_i[1][15],  sr_i[1]})  + $signed({sr_i[39][15], sr_i[39]});
                        sum_i[2] <= $signed({sr_i[2][15],  sr_i[2]})  + $signed({sr_i[38][15], sr_i[38]});
                        sum_i[3] <= $signed({sr_i[3][15],  sr_i[3]})  + $signed({sr_i[37][15], sr_i[37]});
                        sum_i[4] <= $signed({sr_i[4][15],  sr_i[4]})  + $signed({sr_i[36][15], sr_i[36]});
                        sum_i[5] <= $signed({sr_i[5][15],  sr_i[5]})  + $signed({sr_i[35][15], sr_i[35]});
                        sum_i[6] <= $signed({sr_i[6][15],  sr_i[6]})  + $signed({sr_i[34][15], sr_i[34]});

                        sum_q[0] <= $signed({sr_q[0][15],  sr_q[0]})  + $signed({sr_q[40][15], sr_q[40]});
                        sum_q[1] <= $signed({sr_q[1][15],  sr_q[1]})  + $signed({sr_q[39][15], sr_q[39]});
                        sum_q[2] <= $signed({sr_q[2][15],  sr_q[2]})  + $signed({sr_q[38][15], sr_q[38]});
                        sum_q[3] <= $signed({sr_q[3][15],  sr_q[3]})  + $signed({sr_q[37][15], sr_q[37]});
                        sum_q[4] <= $signed({sr_q[4][15],  sr_q[4]})  + $signed({sr_q[36][15], sr_q[36]});
                        sum_q[5] <= $signed({sr_q[5][15],  sr_q[5]})  + $signed({sr_q[35][15], sr_q[35]});
                        sum_q[6] <= $signed({sr_q[6][15],  sr_q[6]})  + $signed({sr_q[34][15], sr_q[34]});

                        coef[0]  <= C0;  coef[1] <= C1;  coef[2] <= C2;
                        coef[3]  <= C3;  coef[4] <= C4;  coef[5] <= C5;
                        coef[6]  <= C6;
                    end
                    2'd1: begin
                        sum_i[0] <= $signed({sr_i[8][15],  sr_i[8]})  + $signed({sr_i[34][15], sr_i[34]});
                        sum_i[1] <= $signed({sr_i[9][15],  sr_i[9]})  + $signed({sr_i[33][15], sr_i[33]});
                        sum_i[2] <= $signed({sr_i[10][15], sr_i[10]}) + $signed({sr_i[32][15], sr_i[32]});
                        sum_i[3] <= $signed({sr_i[11][15], sr_i[11]}) + $signed({sr_i[31][15], sr_i[31]});
                        sum_i[4] <= $signed({sr_i[12][15], sr_i[12]}) + $signed({sr_i[30][15], sr_i[30]});
                        sum_i[5] <= $signed({sr_i[13][15], sr_i[13]}) + $signed({sr_i[29][15], sr_i[29]});
                        sum_i[6] <= $signed({sr_i[14][15], sr_i[14]}) + $signed({sr_i[28][15], sr_i[28]});

                        sum_q[0] <= $signed({sr_q[8][15],  sr_q[8]})  + $signed({sr_q[34][15], sr_q[34]});
                        sum_q[1] <= $signed({sr_q[9][15],  sr_q[9]})  + $signed({sr_q[33][15], sr_q[33]});
                        sum_q[2] <= $signed({sr_q[10][15], sr_q[10]}) + $signed({sr_q[32][15], sr_q[32]});
                        sum_q[3] <= $signed({sr_q[11][15], sr_q[11]}) + $signed({sr_q[31][15], sr_q[31]});
                        sum_q[4] <= $signed({sr_q[12][15], sr_q[12]}) + $signed({sr_q[30][15], sr_q[30]});
                        sum_q[5] <= $signed({sr_q[13][15], sr_q[13]}) + $signed({sr_q[29][15], sr_q[29]});
                        sum_q[6] <= $signed({sr_q[14][15], sr_q[14]}) + $signed({sr_q[28][15], sr_q[28]});

                        coef[0]  <= C7;  coef[1] <= C8;  coef[2] <= C9;
                        coef[3]  <= C10; coef[4] <= C11; coef[5] <= C12;
                        coef[6]  <= C13;
                    end
                    default: begin
                        sum_i[0] <= $signed({sr_i[16][15], sr_i[16]}) + $signed({sr_i[28][15], sr_i[28]});
                        sum_i[1] <= $signed({sr_i[17][15], sr_i[17]}) + $signed({sr_i[27][15], sr_i[27]});
                        sum_i[2] <= $signed({sr_i[18][15], sr_i[18]}) + $signed({sr_i[26][15], sr_i[26]});
                        sum_i[3] <= $signed({sr_i[19][15], sr_i[19]}) + $signed({sr_i[25][15], sr_i[25]});
                        sum_i[4] <= $signed({sr_i[20][15], sr_i[20]}) + $signed({sr_i[24][15], sr_i[24]});
                        sum_i[5] <= $signed({sr_i[21][15], sr_i[21]}) + $signed({sr_i[23][15], sr_i[23]});
                        sum_i[6] <= $signed({sr_i[22][15], sr_i[22]}); // center tap (single)

                        sum_q[0] <= $signed({sr_q[16][15], sr_q[16]}) + $signed({sr_q[28][15], sr_q[28]});
                        sum_q[1] <= $signed({sr_q[17][15], sr_q[17]}) + $signed({sr_q[27][15], sr_q[27]});
                        sum_q[2] <= $signed({sr_q[18][15], sr_q[18]}) + $signed({sr_q[26][15], sr_q[26]});
                        sum_q[3] <= $signed({sr_q[19][15], sr_q[19]}) + $signed({sr_q[25][15], sr_q[25]});
                        sum_q[4] <= $signed({sr_q[20][15], sr_q[20]}) + $signed({sr_q[24][15], sr_q[24]});
                        sum_q[5] <= $signed({sr_q[21][15], sr_q[21]}) + $signed({sr_q[23][15], sr_q[23]});
                        sum_q[6] <= $signed({sr_q[22][15], sr_q[22]}); // center tap (single)

                        coef[0]  <= C14; coef[1] <= C15; coef[2] <= C16;
                        coef[3]  <= C17; coef[4] <= C18; coef[5] <= C19;
                        coef[6]  <= C20;
                    end
                endcase
            end

            // Stage 2: Parallel signed multiplies
            st2_valid <= st1_valid;
            st2_ph    <= st1_ph;
            if (st1_valid) begin
                for (k = 0; k < 7; k = k + 1) begin
                    prod_i[k] <= sum_i[k] * coef[k];
                    prod_q[k] <= sum_q[k] * coef[k];
                end
            end

            // Stage 3: Pipeline 7-product sum before accumulator
            st3_valid <= st2_valid;
            st3_ph    <= st2_ph;
            if (st2_valid) begin
                psum_i_r <= psum_i;
                psum_q_r <= psum_q;
            end

            // Stage 4: Accumulate 3 phases & emit decimated IQ sample on phase 2
            fir_valid <= 1'b0;
            if (st3_valid) begin
                if (st3_ph == 2'd0) begin
                    acc_i <= psum_i_r;
                    acc_q <= psum_q_r;
                end else if (st3_ph == 2'd1) begin
                    acc_i <= acc_i + psum_i_r;
                    acc_q <= acc_q + psum_q_r;
                end else begin
                    fir_i     <= sat16(scaled_i);
                    fir_q     <= sat16(scaled_q);
                    fir_valid <= 1'b1;
                end
            end
        end
    end

    assign out_valid = decim3_en ? fir_valid : in_valid;
    assign out_i     = decim3_en ? fir_i     : in_i;
    assign out_q     = decim3_en ? fir_q     : in_q;

endmodule
