`timescale 1ns / 1ps

// ============================================================================
// DVB-T RX FEC Stage 1: 4-bit Soft Quantizer + Rate-Smoothing FIFO + Depuncturer
// ============================================================================
// Accepts 1512 de-interleaved signed 8-bit QPSK soft pairs (in_x, in_y) per
// OFDM symbol from sym_deinterleaver.v, quantizes to 4-bit unsigned [0..15]
// (u = {~s[7], s[6:4]}), buffers bursts in a 1024x8 BRAM FIFO (1 RAMB18E1),
// and emits 1 mother rate-1/2 soft pair per clock to dvbt_rx_viterbi.v:
//   - fec_rate_23 == 0 (Rate 1/2): (c0, c1, ex=0)
//   - fec_rate_23 == 1 (Rate 2/3, ETSI EN 300 744 Table 4):
//       step 0: (c0, c1, ex=0)
//       step 1: (0,  c2, ex=1)  [punctured X2 marked as unbiased erasure]
//
// In 6 MHz Rate 2/3, 1512 input pairs expand to 2016 output pairs across the
// 2112-clock OFDM symbol (peak FIFO occupancy = 378 pairs < 1024).
// ============================================================================

module dvbt_rx_depunc (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              flush,        // Sync clear FIFO & reload punc_phase
    input  wire              fec_rate_23,  // 0 = Rate 1/2, 1 = Rate 2/3
    input  wire [1:0]        punc_phase,   // 0, 1, or 2 bytes skipped on flush

    // Signed 8-bit QPSK soft pairs from sym_deinterleaver.v (top 3 bits quantized)
    input  wire              in_valid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire signed [7:0] in_x,
    input  wire signed [7:0] in_y,
    /* verilator lint_on UNUSEDSIGNAL */

    // 4-bit unsigned mother rate-1/2 pairs + X erasure flag -> dvbt_rx_viterbi
    output reg               out_valid,
    output reg  [3:0]        out_ux,
    output reg  [3:0]        out_uy,
    output reg               out_ex
);

    // 4-bit unsigned soft quantization: (uint8_t)(s ^ 0x80) >> 4 == {~s[7], s[6:4]}
    wire [3:0] in_ux = {~in_x[7], in_x[6:4]};
    wire [3:0] in_uy = {~in_y[7], in_y[6:4]};

    // 1024 x 8-bit Simple Dual-Port Block RAM FIFO (still fits in 1 RAMB18E1!)
    (* ram_style = "block" *) reg [7:0] fifo_mem [0:1023];
    reg [9:0]  fifo_wr_ptr;
    reg [9:0]  fifo_rd_ptr;
    reg [10:0] fifo_count;
    reg        fifo_rd_v;
    reg [7:0]  fifo_rd_data;

    // 6-entry 4-bit coded soft-symbol shift queue (feeds 1 or 2 symbols/clk)
    reg [3:0]  q0, q1, q2, q3, q4, q5;
    reg [2:0]  q_cnt;
    reg [1:0]  skip_rem;
    reg        sub_step; // Rate-2/3 sub-step: 0 = emit (c0,c1), 1 = emit (erasure, c2)

    // Combinational consume decision for current cycle
    reg [1:0]  consume;
    reg        emit_en;
    reg [3:0]  emit_ux;
    reg [3:0]  emit_uy;
    reg        emit_ex;
    reg        dec_skip;
    reg        next_sub;

    always @(*) begin
        consume  = 2'd0;
        emit_en  = 1'b0;
        emit_ux  = 4'd0;
        emit_uy  = 4'd0;
        emit_ex  = 1'b0;
        dec_skip = 1'b0;
        next_sub = sub_step;

        if (skip_rem != 2'd0) begin
            if (q_cnt >= 3'd1) begin
                consume  = 2'd1;
                dec_skip = 1'b1;
            end
        end else if (!fec_rate_23) begin
            if (q_cnt >= 3'd2) begin
                consume = 2'd2;
                emit_en = 1'b1;
                emit_ux = q0;
                emit_uy = q1;
                emit_ex = 1'b0;
            end
        end else begin
            if (!sub_step) begin
                if (q_cnt >= 3'd2) begin
                    consume  = 2'd2;
                    emit_en  = 1'b1;
                    emit_ux  = q0;
                    emit_uy  = q1;
                    emit_ex  = 1'b0;
                    next_sub = 1'b1;
                end
            end else begin
                if (q_cnt >= 3'd1) begin
                    consume  = 2'd1;
                    emit_en  = 1'b1;
                    emit_ux  = 4'd0;
                    emit_uy  = q0;
                    emit_ex  = 1'b1;
                    next_sub = 1'b0;
                end
            end
        end
    end

    wire [2:0] q_after_cons = q_cnt - {1'b0, consume};
    wire [2:0] q_next_cnt   = q_after_cons + (fifo_rd_v ? 3'd2 : 3'd0);

    // Pop from FIFO whenever queue after current arrival will still have room for 2 more symbols
    wire fifo_wr_en = in_valid && !flush && (fifo_count < 11'd1023);
    wire fifo_rd_en = !flush && (fifo_count > 11'd0) && (q_next_cnt <= 3'd4);

    // Reset-free BRAM inference block
    always @(posedge clk) begin
        if (rst_n && fifo_wr_en) begin
            fifo_mem[fifo_wr_ptr] <= {in_uy, in_ux};
        end
        if (fifo_rd_en) begin
            fifo_rd_data <= fifo_mem[fifo_rd_ptr];
        end
    end

    // Shift queue update helper (combinational next values)
    reg [3:0] nq0, nq1, nq2, nq3, nq4, nq5;
    wire [3:0] arr_x = fifo_rd_data[3:0];
    wire [3:0] arr_y = fifo_rd_data[7:4];

    always @(*) begin
        // 1. Shift out consumed symbols
        case (consume)
            2'd1: begin
                nq0 = q1; nq1 = q2; nq2 = q3; nq3 = q4; nq4 = q5; nq5 = 4'd0;
            end
            2'd2: begin
                nq0 = q2; nq1 = q3; nq2 = q4; nq3 = q5; nq4 = 4'd0; nq5 = 4'd0;
            end
            default: begin
                nq0 = q0; nq1 = q1; nq2 = q2; nq3 = q3; nq4 = q4; nq5 = q5;
            end
        endcase

        // 2. Append arriving FIFO pair at q_after_cons
        if (fifo_rd_v) begin
            case (q_after_cons)
                3'd0: begin nq0 = arr_x; nq1 = arr_y; end
                3'd1: begin nq1 = arr_x; nq2 = arr_y; end
                3'd2: begin nq2 = arr_x; nq3 = arr_y; end
                3'd3: begin nq3 = arr_x; nq4 = arr_y; end
                3'd4: begin nq4 = arr_x; nq5 = arr_y; end
                default: ;
            endcase
        end
    end

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            fifo_wr_ptr <= 10'd0;
            fifo_rd_ptr <= 10'd0;
            fifo_count  <= 11'd0;
            fifo_rd_v   <= 1'b0;
            q0          <= 4'd0;
            q1          <= 4'd0;
            q2          <= 4'd0;
            q3          <= 4'd0;
            q4          <= 4'd0;
            q5          <= 4'd0;
            q_cnt       <= 3'd0;
            skip_rem    <= fec_rate_23 ? punc_phase : 2'd0;
            sub_step    <= 1'b0;
            out_valid   <= 1'b0;
            out_ux      <= 4'd0;
            out_uy      <= 4'd0;
            out_ex      <= 1'b0;
        end else begin
            if (fifo_wr_en) fifo_wr_ptr <= fifo_wr_ptr + 10'd1;
            if (fifo_rd_en) fifo_rd_ptr <= fifo_rd_ptr + 10'd1;
            case ({fifo_wr_en, fifo_rd_en})
                2'b10:   fifo_count <= fifo_count + 11'd1;
                2'b01:   fifo_count <= fifo_count - 11'd1;
                default: fifo_count <= fifo_count;
            endcase
            fifo_rd_v <= fifo_rd_en;

            q0 <= nq0; q1 <= nq1; q2 <= nq2;
            q3 <= nq3; q4 <= nq4; q5 <= nq5;
            q_cnt <= q_next_cnt;

            if (dec_skip) skip_rem <= skip_rem - 2'd1;
            sub_step <= next_sub;

            out_valid <= emit_en;
            if (emit_en) begin
                out_ux <= emit_ux;
                out_uy <= emit_uy;
                out_ex <= emit_ex;
            end
        end
    end

endmodule
