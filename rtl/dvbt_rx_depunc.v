`timescale 1ns / 1ps

// ============================================================================
// DVB-T RX FEC Stage 1: Depuncturer (4-bit Soft Decisions, Rates 1/2 .. 7/8)
// ============================================================================
// Reads 4-bit unsigned soft pairs {uy[3:0], ux[3:0]} (quantized by dvbt_rx_fec.v
// as u = {~s[7], s[6:4]}, matching our v8/v9 4-bit dvbt_rx_viterbi.v) from the
// dual-clock FIFO / serializer in dvbt_rx_fec.v, and emits 1 mother rate-1/2
// soft pair per clock to dvbt_rx_viterbi.v. A punctured bit is sent as an
// erasure (ex / ey), which the Viterbi scores as neutral.
//
// Puncturing (ETSI EN 300 744 Table 3), one row per mother step of the period;
// the transmitted order inside a step is X then Y:
//   fec_code 0 = 1/2: (X Y)
//   fec_code 1 = 2/3: (X Y) (- Y)
//   fec_code 2 = 3/4: (X Y) (- Y) (X -)
//   fec_code 3 = 5/6: (X Y) (- Y) (X -) (- Y) (X -)
//   fec_code 4 = 7/8: (X Y) (- Y) (- Y) (- Y) (X -) (- Y) (X -)
// ============================================================================

module dvbt_rx_depunc (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              flush,        // Sync clear queue & reload punc_phase
    input  wire [2:0]        fec_code,     // 0..4 = 1/2, 2/3, 3/4, 5/6, 7/8
    input  wire [2:0]        punc_phase,   // coded symbols skipped on flush (0..7)

    // Soft-pair FIFO read port (registered data, valid the cycle after fifo_rd_en)
    input  wire              fifo_empty,
    output wire              fifo_rd_en,
    input  wire [7:0]        fifo_rd_data,  // {uy[3:0], ux[3:0]}

    // 4-bit unsigned mother rate-1/2 pairs + erasure flags -> dvbt_rx_viterbi
    output reg               out_valid,
    output reg  [3:0]        out_ux,
    output reg  [3:0]        out_uy,
    output reg               out_ex,
    output reg               out_ey
);

    reg        fifo_rd_v;

    // 6-entry 4-bit coded soft-symbol shift queue (feeds 1 or 2 symbols/clk)
    reg [3:0]  q0, q1, q2, q3, q4, q5;
    reg [2:0]  q_cnt;
    reg [2:0]  skip_rem;
    reg [2:0]  step;      // mother step inside the puncturing period

    // Puncturing table: {has_x, has_y} of mother step s for each code rate
    function [1:0] punc_xy;
        input [2:0] code;
        input [2:0] s;
        begin
            punc_xy = 2'b11;
            case (code)
                3'd1: punc_xy = (s == 3'd0) ? 2'b11 : 2'b01;
                3'd2: case (s)
                          3'd0:    punc_xy = 2'b11;
                          3'd1:    punc_xy = 2'b01;
                          default: punc_xy = 2'b10;
                      endcase
                3'd3: case (s)
                          3'd0:    punc_xy = 2'b11;
                          3'd1:    punc_xy = 2'b01;
                          3'd2:    punc_xy = 2'b10;
                          3'd3:    punc_xy = 2'b01;
                          default: punc_xy = 2'b10;
                      endcase
                3'd4: case (s)
                          3'd0:    punc_xy = 2'b11;
                          3'd4:    punc_xy = 2'b10;
                          3'd6:    punc_xy = 2'b10;
                          default: punc_xy = 2'b01;
                      endcase
                default: punc_xy = 2'b11;
            endcase
        end
    endfunction

    // Last mother step of the period: 1/2 -> 0, 2/3 -> 1, 3/4 -> 2, 5/6 -> 4, 7/8 -> 6
    reg [2:0] step_last;
    always @(*) begin
        case (fec_code)
            3'd1:    step_last = 3'd1;
            3'd2:    step_last = 3'd2;
            3'd3:    step_last = 3'd4;
            3'd4:    step_last = 3'd6;
            default: step_last = 3'd0;
        endcase
    end

    wire [1:0] xy = punc_xy(fec_code, step);

    // Combinational consume decision for current cycle
    reg [1:0]  consume;
    reg        emit_en;
    reg [3:0]  emit_ux;
    reg [3:0]  emit_uy;
    reg        emit_ex;
    reg        emit_ey;
    reg        dec_skip;

    always @(*) begin
        consume  = 2'd0;
        emit_en  = 1'b0;
        emit_ux  = 4'd0;
        emit_uy  = 4'd0;
        emit_ex  = 1'b0;
        emit_ey  = 1'b0;
        dec_skip = 1'b0;

        if (skip_rem != 3'd0) begin
            if (q_cnt >= 3'd1) begin
                consume  = 2'd1;
                dec_skip = 1'b1;
            end
        end else if (xy == 2'b11) begin
            if (q_cnt >= 3'd2) begin
                consume = 2'd2;
                emit_en = 1'b1;
                emit_ux = q0;
                emit_uy = q1;
            end
        end else if (q_cnt >= 3'd1) begin
            consume = 2'd1;
            emit_en = 1'b1;
            if (xy[1]) begin          // X only, Y punctured
                emit_ux = q0;
                emit_ey = 1'b1;
            end else begin            // Y only, X punctured
                emit_uy = q0;
                emit_ex = 1'b1;
            end
        end
    end

    wire [2:0] q_after_cons = q_cnt - {1'b0, consume};
    wire [2:0] q_next_cnt   = q_after_cons + (fifo_rd_v ? 3'd2 : 3'd0);

    // Pop from FIFO whenever queue after current arrival will still have room for 2 more symbols
    assign fifo_rd_en = rst_n && !flush && !fifo_empty && (q_next_cnt <= 3'd4);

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
            fifo_rd_v     <= 1'b0;
            q0            <= 4'd0;
            q1            <= 4'd0;
            q2            <= 4'd0;
            q3            <= 4'd0;
            q4            <= 4'd0;
            q5            <= 4'd0;
            q_cnt         <= 3'd0;
            skip_rem      <= (fec_code != 3'd0) ? punc_phase : 3'd0;
            step          <= 3'd0;
            out_valid     <= 1'b0;
            out_ux        <= 4'd0;
            out_uy        <= 4'd0;
            out_ex        <= 1'b0;
            out_ey        <= 1'b0;
        end else begin
            fifo_rd_v <= fifo_rd_en;

            q0 <= nq0; q1 <= nq1; q2 <= nq2;
            q3 <= nq3; q4 <= nq4; q5 <= nq5;
            q_cnt <= q_next_cnt;

            if (dec_skip) skip_rem <= skip_rem - 3'd1;
            if (emit_en)  step     <= (step >= step_last) ? 3'd0 : step + 3'd1;

            out_valid <= emit_en;
            if (emit_en) begin
                out_ux <= emit_ux;
                out_uy <= emit_uy;
                out_ex <= emit_ex;
                out_ey <= emit_ey;
            end
        end
    end

endmodule
