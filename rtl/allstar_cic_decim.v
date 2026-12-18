// ============================================================================
// allstar_cic_decim.v — 3-Stage CIC Decimator (R=32: 1.536 MSPS -> 48 kSPS)
// + Channel Selectivity LPF for Narrowband FM (12.5 kHz / 25 kHz)
// ============================================================================
// Target: LibreSDR Zynq-7020 (XC7Z020) / AD9363A @ Fs = 1.536 MSPS
//   - 0 DSP48 slices (shift-and-add CIC + 2-pole shift IIR channel LPF)
//   - Exact power-of-2 CIC gain: R^3 = 32^3 = 32768 = 2^15
//   - Optional fine digital frequency offset via 16-bit quarter-wave NCO?
//     Kept lean: 2-stage IIR channel LPF cleanly rejects adjacent 12.5/25 kHz
//     channels before CORDIC FM discrimination.
// ============================================================================
`timescale 1ns / 1ps

module allstar_cic_decim (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        bw_narrow,     // 0 = 25 kHz wide FM, 1 = 12.5 kHz narrow FM
    input  wire        low_if_en,     // 1 = shift incoming +Fs/8 (+192 kHz) Low-IF down to 0 Hz!
    input  wire signed [15:0] re_in,
    input  wire signed [15:0] im_in,
    input  wire        strobe_in,
    output reg  signed [15:0] i_out,
    output reg  signed [15:0] q_out,
    output reg         valid_out
);

    // 3-stage CIC integrator width: 16 + 3*log2(32) = 16 + 15 = 31 -> use 32-bit signed
    reg signed [31:0] int_i1, int_i2, int_i3;
    reg signed [31:0] int_q1, int_q2, int_q3;

    // 3-stage comb registers at 48 kSPS
    reg signed [31:0] comb_i1_d, comb_i2_d, comb_i3_d;
    reg signed [31:0] comb_q1_d, comb_q2_d, comb_q3_d;

    // Decimation counter (0..31) & 8-state Low-IF (-Fs/8 = -192 kHz) NCO mixer
    // Putting RX_LO at f_rx - 192 kHz moves AD9363A RX DC offset, BBDC/RFDC notch, and
    // 1/f noise to -192 kHz = -4 * 48 kHz (an exact 3rd-order CIC infinite null!).
    reg [4:0] dec_cnt;
    reg [2:0] lif_ph;
    reg signed [15:0] mix_i, mix_q;
    reg               mix_valid;

    // Exact 0-DSP48 shift-add multiplication by 1/sqrt(2) ~= 23170/32768 (-97 dB image!)
    function automatic signed [15:0] mul_inv_sqrt2;
        input signed [16:0] v;
        reg signed [31:0] ext;
        /* verilator lint_off UNUSEDSIGNAL */
        reg signed [31:0] prod;
        /* verilator lint_on UNUSEDSIGNAL */
        reg signed [16:0] scaled;
        begin
            ext    = {{15{v[16]}}, v};
            prod   = (ext <<< 14) + (ext <<< 12) + (ext <<< 11) + (ext <<< 9) + (ext <<< 7) + (ext <<< 1);
            scaled = prod[31:15];
            if (scaled > 17'sd32767)       mul_inv_sqrt2 = 16'sd32767;
            else if (scaled < -17'sd32768) mul_inv_sqrt2 = -16'sd32768;
            else                           mul_inv_sqrt2 = scaled[15:0];
        end
    endfunction

    wire signed [16:0] rq_sum  = {re_in[15], re_in} + {im_in[15], im_in};
    wire signed [16:0] rq_diff = {re_in[15], re_in} - {im_in[15], im_in};
    wire signed [15:0] sum_s2  = mul_inv_sqrt2(rq_sum);
    wire signed [15:0] diff_s2 = mul_inv_sqrt2(rq_diff);

    // 2-pole IIR channel LPF state (Q15 + guard bits)
    reg signed [23:0] lpf_i1, lpf_i2;
    reg signed [23:0] lpf_q1, lpf_q2;

    wire signed [31:0] re_ext = {{16{mix_i[15]}}, mix_i};
    wire signed [31:0] im_ext = {{16{mix_q[15]}}, mix_q};

    // Combinational next-comb wires when dec_cnt == 5'd31
    wire signed [31:0] ni1 = int_i1 + re_ext;
    wire signed [31:0] ni2 = int_i2 + ni1;
    wire signed [31:0] ni3 = int_i3 + ni2;

    wire signed [31:0] nq1 = int_q1 + im_ext;
    wire signed [31:0] nq2 = int_q2 + nq1;
    wire signed [31:0] nq3 = int_q3 + nq2;

    wire signed [31:0] ci1 = ni3 - comb_i1_d;
    wire signed [31:0] ci2 = ci1 - comb_i2_d;
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [31:0] ci3 = ci2 - comb_i3_d;

    wire signed [31:0] cq1 = nq3 - comb_q1_d;
    wire signed [31:0] cq2 = cq1 - comb_q2_d;
    wire signed [31:0] cq3 = cq2 - comb_q3_d;
    /* verilator lint_on UNUSEDSIGNAL */

    // Scaled CIC output (divide by 2^15 = 32768)
    wire signed [23:0] cic_i_s = {{7{ci3[31]}}, ci3[31:15]};
    wire signed [23:0] cic_q_s = {{7{cq3[31]}}, cq3[31:15]};

    // Channel LPF alpha (2-pole @ 48 kSPS, 0 DSP48):
    //   bw_narrow=0 (25 kHz wide FM):   alpha = 3/4 -> -3 dB at +/-7.7 kHz (15.4 kHz IF BW, passes full +/-5 kHz dev + 3 kHz voice!)
    //   bw_narrow=1 (12.5 kHz narrow):  alpha = 5/8 -> -3 dB at +/-5.1 kHz (10.2 kHz IF BW, passes full +/-2.5 kHz dev + 2.5 kHz voice!)
    wire signed [23:0] d_i1 = cic_i_s - lpf_i1;
    wire signed [23:0] d_q1 = cic_q_s - lpf_q1;
    wire signed [23:0] next_lpf_i1 = lpf_i1 + (d_i1 >>> 1) + (bw_narrow ? (d_i1 >>> 3) : (d_i1 >>> 2));
    wire signed [23:0] next_lpf_q1 = lpf_q1 + (d_q1 >>> 1) + (bw_narrow ? (d_q1 >>> 3) : (d_q1 >>> 2));

    wire signed [23:0] d_i2 = next_lpf_i1 - lpf_i2;
    wire signed [23:0] d_q2 = next_lpf_q1 - lpf_q2;
    wire signed [23:0] next_lpf_i2 = lpf_i2 + (d_i2 >>> 1) + (bw_narrow ? (d_i2 >>> 3) : (d_i2 >>> 2));
    wire signed [23:0] next_lpf_q2 = lpf_q2 + (d_q2 >>> 1) + (bw_narrow ? (d_q2 >>> 3) : (d_q2 >>> 2));

    // Saturate 24-bit to signed 16-bit
    function signed [15:0] sat16;
        input signed [23:0] v;
        begin
            if (v > 24'sd32767)       sat16 = 16'sd32767;
            else if (v < -24'sd32768) sat16 = -16'sd32768;
            else                      sat16 = v[15:0];
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n || !en) begin
            int_i1    <= 32'sd0;
            int_i2    <= 32'sd0;
            int_i3    <= 32'sd0;
            int_q1    <= 32'sd0;
            int_q2    <= 32'sd0;
            int_q3    <= 32'sd0;
            comb_i1_d <= 32'sd0;
            comb_i2_d <= 32'sd0;
            comb_i3_d <= 32'sd0;
            comb_q1_d <= 32'sd0;
            comb_q2_d <= 32'sd0;
            comb_q3_d <= 32'sd0;
            lpf_i1    <= 24'sd0;
            lpf_i2    <= 24'sd0;
            lpf_q1    <= 24'sd0;
            lpf_q2    <= 24'sd0;
            dec_cnt   <= 5'd0;
            lif_ph    <= 3'd0;
            mix_i     <= 16'sd0;
            mix_q     <= 16'sd0;
            mix_valid <= 1'b0;
            i_out     <= 16'sd0;
            q_out     <= 16'sd0;
            valid_out <= 1'b0;
        end else begin
            valid_out <= 1'b0;
            mix_valid <= strobe_in;

            // Stage 0: Optional -Fs/8 (-192 kHz) Low-IF down-conversion mixer (registered)
            if (strobe_in) begin
                if (!low_if_en) begin
                    mix_i  <= re_in;
                    mix_q  <= im_in;
                    lif_ph <= 3'd0;
                end else begin
                    case (lif_ph)
                        3'd0: begin mix_i <=  re_in;   mix_q <=  im_in;   end
                        3'd1: begin mix_i <=  sum_s2;  mix_q <= -diff_s2; end
                        3'd2: begin mix_i <=  im_in;   mix_q <= -re_in;   end
                        3'd3: begin mix_i <= -diff_s2; mix_q <= -sum_s2;  end
                        3'd4: begin mix_i <= -re_in;   mix_q <= -im_in;   end
                        3'd5: begin mix_i <= -sum_s2;  mix_q <=  diff_s2; end
                        3'd6: begin mix_i <= -im_in;   mix_q <=  re_in;   end
                        3'd7: begin mix_i <=  diff_s2; mix_q <=  sum_s2;  end
                    endcase
                    lif_ph <= lif_ph + 3'd1;
                end
            end

            // Stage 1: 3-Stage CIC Decimator (R=32) + 2-Pole Channel Selectivity LPF
            if (mix_valid) begin
                int_i1 <= ni1;
                int_i2 <= ni2;
                int_i3 <= ni3;
                int_q1 <= nq1;
                int_q2 <= nq2;
                int_q3 <= nq3;

                if (dec_cnt == 5'd31) begin
                    dec_cnt   <= 5'd0;
                    comb_i1_d <= ni3;
                    comb_i2_d <= ci1;
                    comb_i3_d <= ci2;
                    comb_q1_d <= nq3;
                    comb_q2_d <= cq1;
                    comb_q3_d <= cq2;

                    lpf_i1    <= next_lpf_i1;
                    lpf_i2    <= next_lpf_i2;
                    lpf_q1    <= next_lpf_q1;
                    lpf_q2    <= next_lpf_q2;

                    i_out     <= sat16(next_lpf_i2);
                    q_out     <= sat16(next_lpf_q2);
                    valid_out <= 1'b1;
                end else begin
                    dec_cnt <= dec_cnt + 5'd1;
                end
            end
        end
    end

endmodule
