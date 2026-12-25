`timescale 1ns / 1ps

// ============================================================================
// 57-Tap Polyphase 3x Interpolating FIR Filter (Remez Equiripple, -67.6 dB SB)
// ============================================================================
// Upsamples 2.285714 MSPS (2 MHz DVB-T) -> 6.857143 MSPS (fixed full-duplex
// AD9363A DAC clock) in hardware so TX never touches the shared AD9363A clock
// and achieves a clean >65 dB out-of-band spectral shoulder!
//
// Passband [0 .. 0.952 MHz] (1705 active 2K carriers): +/- 0.065 dB ripple
// Stopband [1.334 .. 3.429 MHz] (alias image band)   : -67.62 dB attenuation
//
// v8 Bit-Exact Symmetric/Antisymmetric Folded Architecture (20 DSP48E1 total, -18 DSPs!):
//   Because p2[k] == p0[18-k] and p1[k] == p1[18-k]:
//     ph=0: A    = sum_{k=0..8} (x[k]+x[18-k])*(p0[k]+p0[18-k]) + x[9]*(2*p0[9]) [10 muls]
//     ph=1: B    = sum_{k=0..8} (x[k]-x[18-k])*(p0[k]-p0[18-k])                  [ 9 muls]
//                  -> emit y_p0 = (A + B) >>> 16, save y_p2 = (A - B) >>> 16
//     ph=2: y_p1 = sum_{k=0..8} (x[k]+x[18-k])*p1[k] + x[9]*p1[9]                [10 muls]
//                  -> emit y_p1 >>> 15
//     next ph=0: emit saved y_p2 while computing next A!
//   - interp3_en == 0: zero-latency bypass (1x @ 3..8 MHz TX)
//   - interp3_en == 1: exact 1 sample per out_req, bit-identical -67.62 dB response!
// ============================================================================

module interp3_fir (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               interp3_en,

    // Pull interface to upstream GI inserter
    output wire               in_req,
    input  wire               in_valid,
    input  wire signed [15:0] in_i,
    input  wire signed [15:0] in_q,

    // Paced output to DAC path (1 sample per out_req tick)
    input  wire               out_req,
    output wire               out_valid,
    output wire signed [15:0] out_i,
    output wire signed [15:0] out_q,
    output wire               out_clip
);

    // 19-entry shift register at baseband rate + pending sample buffer
    reg signed [15:0] sr_i [0:18];
    reg signed [15:0] sr_q [0:18];
    reg signed [15:0] pend_i;
    reg signed [15:0] pend_q;
    reg [1:0]         ph; // 0: A (emit prev p2), 1: B (emit p0, save p2), 2: p1 (emit p1)

    // Folded coefficient ROM (exact Q15 Remez: p0[k]+p0[18-k], p0[k]-p0[18-k], p1[k])
    // Max magnitude = 2*p0[9] = 53530 -> fits in 17-bit signed (18x25 DSP48E1!)
    function signed [16:0] fold_coef;
        input [1:0] p;
        input [3:0] k;
        begin
            case (p)
                2'd0: case (k) // c_even[k] = p0[k] + p0[18-k]; k=9 -> 2*p0[9]
                    4'd0: fold_coef =  17'sd195;
                    4'd1: fold_coef = -17'sd417;
                    4'd2: fold_coef =  17'sd362;
                    4'd3: fold_coef = -17'sd679;
                    4'd4: fold_coef =  17'sd822;
                    4'd5: fold_coef = -17'sd1148;
                    4'd6: fold_coef =  17'sd1546;
                    4'd7: fold_coef = -17'sd2540;
                    4'd8: fold_coef =  17'sd7856;
                    default: fold_coef = 17'sd53530; // 2 * 26765
                endcase
                2'd1: case (k) // c_odd[k] = p0[k] - p0[18-k]; k=9 -> 0
                    4'd0: fold_coef = -17'sd49;
                    4'd1: fold_coef =  17'sd329;
                    4'd2: fold_coef = -17'sd668;
                    4'd3: fold_coef =  17'sd1145;
                    4'd4: fold_coef = -17'sd1916;
                    4'd5: fold_coef =  17'sd3060;
                    4'd6: fold_coef = -17'sd4926;
                    4'd7: fold_coef =  17'sd8506;
                    4'd8: fold_coef = -17'sd20034;
                    default: fold_coef = 17'sd0;
                endcase
                default: case (k) // p1[k] (symmetric)
                    4'd0: fold_coef =  17'sd138;
                    4'd1: fold_coef = -17'sd280;
                    4'd2: fold_coef =  17'sd273;
                    4'd3: fold_coef = -17'sd451;
                    4'd4: fold_coef =  17'sd531;
                    4'd5: fold_coef = -17'sd668;
                    4'd6: fold_coef =  17'sd756;
                    4'd7: fold_coef = -17'sd844;
                    4'd8: fold_coef =  17'sd889;
                    default: fold_coef = 17'sd32095;
                endcase
            endcase
        end
    endfunction

    // Request a new baseband sample on phase 0 of every 3 out_req pulses
    assign in_req = interp3_en ? (out_req && (ph == 2'd0)) : out_req;

    // Select current baseband history vector x[0..18] (identical across ph 0, 1, 2)
    // Bypass pend_i/q when in_valid coincides with ph==0 (exact 3-cycle upstream pipeline match!)
    wire signed [15:0] cur_in_i = in_valid ? in_i : pend_i;
    wire signed [15:0] cur_in_q = in_valid ? in_q : pend_q;
    wire signed [15:0] tap_i [0:18];
    wire signed [15:0] tap_q [0:18];
    assign tap_i[0] = (ph == 2'd0) ? cur_in_i : sr_i[0];
    assign tap_q[0] = (ph == 2'd0) ? cur_in_q : sr_q[0];
    genvar g;
    generate
        for (g = 1; g < 19; g = g + 1) begin : gen_tap_mux
            assign tap_i[g] = (ph == 2'd0) ? sr_i[g - 1] : sr_i[g];
            assign tap_q[g] = (ph == 2'd0) ? sr_q[g - 1] : sr_q[g];
        end
    endgenerate

    // Pre-add / pre-subtract symmetric pairs (uses DSP48E1 25-bit pre-adder!)
    wire signed [16:0] op_i [0:9];
    wire signed [16:0] op_q [0:9];
    generate
        for (g = 0; g < 9; g = g + 1) begin : gen_fold_op
            assign op_i[g] = (ph == 2'd1)
                ? ($signed({tap_i[g][15], tap_i[g]}) - $signed({tap_i[18 - g][15], tap_i[18 - g]}))
                : ($signed({tap_i[g][15], tap_i[g]}) + $signed({tap_i[18 - g][15], tap_i[18 - g]}));
            assign op_q[g] = (ph == 2'd1)
                ? ($signed({tap_q[g][15], tap_q[g]}) - $signed({tap_q[18 - g][15], tap_q[18 - g]}))
                : ($signed({tap_q[g][15], tap_q[g]}) + $signed({tap_q[18 - g][15], tap_q[18 - g]}));
        end
    endgenerate
    assign op_i[9] = $signed({tap_i[9][15], tap_i[9]});
    assign op_q[9] = $signed({tap_q[9][15], tap_q[9]});

    // Pipeline Stage 1: 10 parallel multiplies per channel (20 DSP48E1 total!)
    reg               st1_valid;
    reg [1:0]         st1_ph;
    reg signed [33:0] prod_i [0:9];
    reg signed [33:0] prod_q [0:9];

    // Pipeline Stage 2: 2-group partial sums -> 38-bit total sum
    reg               st2_valid;
    reg [1:0]         st2_ph;
    reg signed [37:0] sum_i;
    reg signed [37:0] sum_q;

    // Stage 3: Combine A +/- B, save p2, round & saturate to signed 16-bit
    reg signed [37:0] save_a_i, save_a_q;
    reg               have_p2;
    reg               save_p2_clip;
    reg signed [15:0] save_p2_i, save_p2_q;

    reg               fir_valid;
    reg               fir_clip;
    reg signed [15:0] fir_i;
    reg signed [15:0] fir_q;

    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [38:0] p0_rnd_i = $signed({save_a_i[37], save_a_i}) + $signed({sum_i[37], sum_i}) + 39'sd32768;
    wire signed [38:0] p0_rnd_q = $signed({save_a_q[37], save_a_q}) + $signed({sum_q[37], sum_q}) + 39'sd32768;
    wire signed [38:0] p2_rnd_i = $signed({save_a_i[37], save_a_i}) - $signed({sum_i[37], sum_i}) + 39'sd32768;
    wire signed [38:0] p2_rnd_q = $signed({save_a_q[37], save_a_q}) - $signed({sum_q[37], sum_q}) + 39'sd32768;
    wire signed [38:0] p1_rnd_i = $signed({sum_i[37], sum_i}) + 39'sd16384;
    wire signed [38:0] p1_rnd_q = $signed({sum_q[37], sum_q}) + 39'sd16384;
    /* verilator lint_on UNUSEDSIGNAL */

    wire signed [22:0] sc_p0_i = p0_rnd_i[38:16];
    wire signed [22:0] sc_p0_q = p0_rnd_q[38:16];
    wire signed [22:0] sc_p2_i = p2_rnd_i[38:16];
    wire signed [22:0] sc_p2_q = p2_rnd_q[38:16];
    wire signed [23:0] sc_p1_i = p1_rnd_i[38:15];
    wire signed [23:0] sc_p1_q = p1_rnd_q[38:15];

    wire clip_p0 = (sc_p0_i > 23'sd32767) || (sc_p0_i < -23'sd32768) ||
                   (sc_p0_q > 23'sd32767) || (sc_p0_q < -23'sd32768);
    wire clip_p2 = (sc_p2_i > 23'sd32767) || (sc_p2_i < -23'sd32768) ||
                   (sc_p2_q > 23'sd32767) || (sc_p2_q < -23'sd32768);
    wire clip_p1 = (sc_p1_i > 24'sd32767) || (sc_p1_i < -24'sd32768) ||
                   (sc_p1_q > 24'sd32767) || (sc_p1_q < -24'sd32768);

    function signed [15:0] sat16_24;
        input signed [23:0] v;
        begin
            if (v > 24'sd32767)
                sat16_24 = 16'sd32767;
            else if (v < -24'sd32768)
                sat16_24 = -16'sd32768;
            else
                sat16_24 = v[15:0];
        end
    endfunction

    integer k;
    always @(posedge clk) begin
        if (!rst_n || !interp3_en) begin
            ph           <= 2'd0;
            pend_i       <= 16'sd0;
            pend_q       <= 16'sd0;
            st1_valid    <= 1'b0;
            st1_ph       <= 2'd0;
            st2_valid    <= 1'b0;
            st2_ph       <= 2'd0;
            sum_i        <= 38'sd0;
            sum_q        <= 38'sd0;
            save_a_i     <= 38'sd0;
            save_a_q     <= 38'sd0;
            have_p2      <= 1'b0;
            save_p2_clip <= 1'b0;
            save_p2_i    <= 16'sd0;
            save_p2_q    <= 16'sd0;
            fir_valid    <= 1'b0;
            fir_clip     <= 1'b0;
            fir_i        <= 16'sd0;
            fir_q        <= 16'sd0;
            for (k = 0; k < 19; k = k + 1) begin
                sr_i[k] <= 16'sd0;
                sr_q[k] <= 16'sd0;
            end
            for (k = 0; k < 10; k = k + 1) begin
                prod_i[k] <= 34'sd0;
                prod_q[k] <= 34'sd0;
            end
        end else begin
            // Capture incoming baseband sample into pending buffer
            if (in_valid) begin
                pend_i <= in_i;
                pend_q <= in_q;
            end

            // Stage 1: Evaluate 10 folded products per channel on each out_req
            st1_valid <= out_req;
            st1_ph    <= ph;
            if (out_req) begin
                ph <= (ph == 2'd2) ? 2'd0 : (ph + 2'd1);
                if (ph == 2'd0) begin
                    sr_i[0] <= cur_in_i;
                    sr_q[0] <= cur_in_q;
                    for (k = 1; k < 19; k = k + 1) begin
                        sr_i[k] <= sr_i[k - 1];
                        sr_q[k] <= sr_q[k - 1];
                    end
                end
                for (k = 0; k < 10; k = k + 1) begin
                    prod_i[k] <= op_i[k] * fold_coef(ph, k[3:0]);
                    prod_q[k] <= op_q[k] * fold_coef(ph, k[3:0]);
                end
            end

            // Stage 2: Sum 10 products into 38-bit signed A, B, or y_p1
            st2_valid <= st1_valid;
            st2_ph    <= st1_ph;
            if (st1_valid) begin
                sum_i <=
                    $signed({{4{prod_i[0][33]}}, prod_i[0]}) +
                    $signed({{4{prod_i[1][33]}}, prod_i[1]}) +
                    $signed({{4{prod_i[2][33]}}, prod_i[2]}) +
                    $signed({{4{prod_i[3][33]}}, prod_i[3]}) +
                    $signed({{4{prod_i[4][33]}}, prod_i[4]}) +
                    $signed({{4{prod_i[5][33]}}, prod_i[5]}) +
                    $signed({{4{prod_i[6][33]}}, prod_i[6]}) +
                    $signed({{4{prod_i[7][33]}}, prod_i[7]}) +
                    $signed({{4{prod_i[8][33]}}, prod_i[8]}) +
                    $signed({{4{prod_i[9][33]}}, prod_i[9]});
                sum_q <=
                    $signed({{4{prod_q[0][33]}}, prod_q[0]}) +
                    $signed({{4{prod_q[1][33]}}, prod_q[1]}) +
                    $signed({{4{prod_q[2][33]}}, prod_q[2]}) +
                    $signed({{4{prod_q[3][33]}}, prod_q[3]}) +
                    $signed({{4{prod_q[4][33]}}, prod_q[4]}) +
                    $signed({{4{prod_q[5][33]}}, prod_q[5]}) +
                    $signed({{4{prod_q[6][33]}}, prod_q[6]}) +
                    $signed({{4{prod_q[7][33]}}, prod_q[7]}) +
                    $signed({{4{prod_q[8][33]}}, prod_q[8]}) +
                    $signed({{4{prod_q[9][33]}}, prod_q[9]});
            end

            // Stage 3: Emit y_p0, y_p1, y_p2 in exact 1-per-out_req order
            fir_valid <= st2_valid;
            if (st2_valid) begin
                case (st2_ph)
                    2'd0: begin
                        save_a_i <= sum_i;
                        save_a_q <= sum_q;
                        fir_i    <= have_p2 ? save_p2_i    : 16'sd0;
                        fir_q    <= have_p2 ? save_p2_q    : 16'sd0;
                        fir_clip <= have_p2 ? save_p2_clip : 1'b0;
                    end
                    2'd1: begin
                        fir_i        <= sat16_24({sc_p0_i[22], sc_p0_i});
                        fir_q        <= sat16_24({sc_p0_q[22], sc_p0_q});
                        fir_clip     <= clip_p0;
                        save_p2_i    <= sat16_24({sc_p2_i[22], sc_p2_i});
                        save_p2_q    <= sat16_24({sc_p2_q[22], sc_p2_q});
                        save_p2_clip <= clip_p2;
                        have_p2      <= 1'b1;
                    end
                    default: begin
                        fir_i    <= sat16_24(sc_p1_i);
                        fir_q    <= sat16_24(sc_p1_q);
                        fir_clip <= clip_p1;
                    end
                endcase
            end
        end
    end

    // Bypass when interp3_en == 0 (1x mode for 3..8 MHz DVB-T TX)
    assign out_valid = interp3_en ? fir_valid : in_valid;
    assign out_i     = interp3_en ? fir_i     : in_i;
    assign out_q     = interp3_en ? fir_q     : in_q;
    assign out_clip  = interp3_en ? fir_clip  : 1'b0;

endmodule
