`timescale 1ns/1ps
// ============================================================================
// ETSI EN 302 755 Hardware DVB-T2 BBFrame & MPEG-TS Packetizer
// ============================================================================
// Consumes raw 188-byte MPEG-TS packets (packed 32-bit little-endian words:
// byte 0 = [7:0], byte 1 = [15:8], byte 2 = [23:16], byte 3 = [31:24]) and
// emits exact ETSI Normal-Mode BBFrames (10-byte BBHeader + DFL_BYTES UP stream)
// into dvbt2_tx_fec.v, matching sw/dvbt2_tx.h bit-for-bit!
// ============================================================================
module dvbt2_tx_bbframer (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,

    // Active DVB-T2 PLP configuration
    input  wire [2:0]  cfg_rate,       // 1=1/2, 2=3/5, 3=2/3, 4=3/4, 5=4/5, 6=5/6
    input  wire [7:0]  cfg_n_fec,      // Short FECFRAME blocks per T2 frame (1..32)

    // Raw 188-byte MPEG-TS 32-bit word input stream
    input  wire [31:0] in_word,
    input  wire        in_valid,
    output wire        in_ready,

    // Handshake with TI bank controller (1 = room in TI write bank for next FEC block)
    input  wire        ti_bank_ready,

    // Output to dvbt2_tx_fec
    output reg         fec_start,
    output reg  [7:0]  fec_idx,
    output reg  [7:0]  fec_byte,
    output reg         fec_byte_valid,
    input  wire        fec_byte_ready,
    input  wire        fec_busy
);

function [10:0] rate_dfl_bytes(input [2:0] r);
    case (r)
        3'd1: rate_dfl_bytes = 11'd869;   // (7032  - 80) / 8
        3'd2: rate_dfl_bytes = 11'd1184;  // (9552  - 80) / 8
        3'd3: rate_dfl_bytes = 11'd1319;  // (10632 - 80) / 8
        3'd4: rate_dfl_bytes = 11'd1454;  // (11712 - 80) / 8
        3'd5: rate_dfl_bytes = 11'd1544;  // (12432 - 80) / 8
        default: rate_dfl_bytes = 11'd1634; // (13152 - 80) / 8
    endcase
endfunction

// Exact ETSI CRC-8 (poly 0xD5) over one byte
function [7:0] crc8_byte(input [7:0] c_in, input [7:0] b_in);
    reg [7:0] c;
    integer i;
    begin
        c = c_in ^ b_in;
        for (i = 0; i < 8; i = i + 1)
            c = c[7] ? ({c[6:0], 1'b0} ^ 8'hD5) : {c[6:0], 1'b0};
        crc8_byte = c;
    end
endfunction

// 32-bit word -> 8-bit byte unpacker
reg [31:0] word_buf;
reg [2:0]  word_bytes_rem; // 0..4
wire       byte_avail = (word_bytes_rem != 3'd0);
wire [7:0] cur_in_byte = word_buf[7:0];
reg        consume_in_byte;

assign in_ready = enable && (word_bytes_rem == 3'd0);

// MPEG-TS UP CRC-8 state
reg [7:0]  pkt_pos;        // 0..187 byte index within current 188-byte TS packet
reg [7:0]  prev_crc8;      // CRC-8 of previous TS packet's 187 payload bytes (replaces 0x47)
reg [7:0]  cur_pkt_crc8;   // Running CRC-8 over bytes 1..187 of current TS packet

// BBFrame FSM
localparam [1:0]
    ST_IDLE    = 2'd0,
    ST_HDR     = 2'd1,
    ST_PAYLOAD = 2'd2,
    ST_WAIT    = 2'd3;

reg [1:0]  state;
reg [10:0] r_dfl_bytes;
reg [13:0] r_dfl_bits;
reg [15:0] bb_syncd_bits;
reg [3:0]  hdr_idx;        // 0..9
reg [7:0]  hdr_crc8;
reg [10:0] pay_cnt;        // 0..r_dfl_bytes - 1
reg [7:0]  next_fec_idx;

// Next header byte combinational mux
reg [7:0] hdr_byte_val;
always @(*) begin
    case (hdr_idx)
        4'd0:    hdr_byte_val = 8'hF0;
        4'd1:    hdr_byte_val = 8'h00;
        4'd2:    hdr_byte_val = 8'h05;
        4'd3:    hdr_byte_val = 8'hE0;
        4'd4:    hdr_byte_val = {2'd0, r_dfl_bits[13:8]};
        4'd5:    hdr_byte_val = r_dfl_bits[7:0];
        4'd6:    hdr_byte_val = 8'h47;
        4'd7:    hdr_byte_val = bb_syncd_bits[15:8];
        4'd8:    hdr_byte_val = bb_syncd_bits[7:0];
        default: hdr_byte_val = hdr_crc8;
    endcase
end

// Next UP byte (byte 0 replaced by prev_crc8, bytes 1..187 verbatim)
wire [7:0] cur_up_byte = (pkt_pos == 8'd0) ? prev_crc8 : cur_in_byte;
wire [7:0] next_hdr_crc8 = crc8_byte(hdr_crc8, hdr_byte_val);
wire [7:0] next_pkt_crc8 = crc8_byte(cur_pkt_crc8, cur_in_byte);

always @(*) begin
    consume_in_byte = 1'b0;
    if (state == ST_PAYLOAD && byte_avail && (!fec_byte_valid || fec_byte_ready))
        consume_in_byte = 1'b1;
end

always @(posedge clk) begin
    if (!rst_n || !enable) begin
        word_buf       <= 32'd0;
        word_bytes_rem <= 3'd0;
        pkt_pos        <= 8'd0;
        prev_crc8      <= 8'd0;
        cur_pkt_crc8   <= 8'd0;
        state          <= ST_IDLE;
        r_dfl_bytes    <= 11'd1319;
        r_dfl_bits     <= 14'd10552;
        bb_syncd_bits  <= 16'd0;
        hdr_idx        <= 4'd0;
        hdr_crc8       <= 8'd0;
        pay_cnt        <= 11'd0;
        next_fec_idx   <= 8'd0;
        fec_start      <= 1'b0;
        fec_idx        <= 8'd0;
        fec_byte       <= 8'd0;
        fec_byte_valid <= 1'b0;
    end else begin
        fec_start <= 1'b0;

        // Word unpacker update
        if (word_bytes_rem == 3'd0) begin
            if (in_valid) begin
                word_buf       <= in_word;
                word_bytes_rem <= 3'd4;
            end
        end else if (consume_in_byte) begin
            word_buf       <= {8'd0, word_buf[31:8]};
            word_bytes_rem <= word_bytes_rem - 3'd1;
        end

        // Clear valid when downstream accepts
        if (fec_byte_valid && fec_byte_ready)
            fec_byte_valid <= 1'b0;

        case (state)
            ST_IDLE: begin
                if (!fec_busy && ti_bank_ready) begin
                    r_dfl_bytes <= rate_dfl_bytes(cfg_rate);
                    r_dfl_bits  <= {rate_dfl_bytes(cfg_rate), 3'd0};
                    fec_idx     <= next_fec_idx;
                    fec_start   <= 1'b1;
                    hdr_idx     <= 4'd0;
                    hdr_crc8    <= 8'd0;
                    pay_cnt     <= 11'd0;
                    state       <= ST_HDR;
                end
            end

            ST_HDR: begin
                if (!fec_byte_valid || fec_byte_ready) begin
                    fec_byte       <= hdr_byte_val;
                    fec_byte_valid <= 1'b1;
                    if (hdr_idx < 4'd9) begin
                        hdr_crc8 <= next_hdr_crc8;
                        hdr_idx  <= hdr_idx + 4'd1;
                    end else begin
                        state <= ST_PAYLOAD;
                    end
                end
            end

            ST_PAYLOAD: begin
                if (consume_in_byte) begin
                    fec_byte       <= cur_up_byte;
                    fec_byte_valid <= 1'b1;

                    // Advance MPEG-TS packet position & CRC-8
                    begin : blk_pkt_adv
                        reg [7:0] next_pos;
                        reg [7:0] next_crc;
                        if (pkt_pos == 8'd0) begin
                            next_crc = 8'd0;
                            next_pos = 8'd1;
                        end else begin
                            next_crc = next_pkt_crc8;
                            if (pkt_pos == 8'd187) begin
                                prev_crc8 <= next_crc;
                                next_pos  = 8'd0;
                                next_crc  = 8'd0;
                            end else begin
                                next_pos = pkt_pos + 8'd1;
                            end
                        end
                        cur_pkt_crc8 <= next_crc;
                        pkt_pos      <= next_pos;

                        if (pay_cnt + 11'd1 == r_dfl_bytes) begin
                            // SYNCD for next BBFrame = remaining bits of current UP
                            bb_syncd_bits <= (next_pos == 8'd0) ? 16'd0 : ({5'd0, (8'd188 - next_pos), 3'd0});
                            if (next_fec_idx + 8'd1 >= cfg_n_fec)
                                next_fec_idx <= 8'd0;
                            else
                                next_fec_idx <= next_fec_idx + 8'd1;
                            state <= ST_WAIT;
                        end else begin
                            pay_cnt <= pay_cnt + 11'd1;
                        end
                    end
                end
            end

            ST_WAIT: begin
                // Wait for last payload byte handshake & FEC completion before next block
                if (!fec_byte_valid && !fec_busy)
                    state <= ST_IDLE;
            end
        endcase
    end
end

endmodule
