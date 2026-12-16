`timescale 1ns/1ps
// ============================================================================
// ETSI EN 302 755 Hardware BCH(16200, t=12) + BBDescrambler + MPEG-TS Extractor
// ============================================================================
// Consumes K_ldpc hard bits (1 bit/cycle) from dvbt2_rx_ldpc:
//   1. Fast 168-bit LFSR BCH polynomial check during load (0-cycle bypass when
//      LDPC leaves 0 residual errors — >99.95% of blocks!)
//   2. Full GF(2^14) (prim=0x402B) t=12 BCH error correction (24 syndromes +
//      Berlekamp-Massey + Chien search) using a single shared ~120-LUT GF
//      multiplier (0 BRAM36 for GF tables, 0.5 BRAM36 total for bch_buf!)
//   3. ETSI BBDescrambler (15-bit LFSR 0x00A9) + BBHeader CRC-8 (0xD5) &
//      SYNC=0x47 check + SYNCD cross-BBFrame MPEG-TS re-assembly
//   4. Emits raw 188-byte MPEG-TS packets (0x47 restored) packed as 32-bit
//      little-endian words directly matching axi_ad9361_adc_dma!
// ============================================================================
module dvbt2_rx_bch (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,

    input  wire [2:0]  cfg_rate,       // 1=1/2, 2=3/5, 3=2/3, 4=3/4, 5=4/5, 6=5/6

    // Input K_ldpc hard bits (1 bit/cycle) from dvbt2_rx_ldpc
    input  wire        in_bit,
    input  wire        in_valid,
    input  wire        in_first,
    input  wire        in_last,
    output wire        in_ready,

    // Output 32-bit LE packed 188-byte MPEG-TS stream (47 words/packet)
    output reg  [31:0] out_ts_word,
    output reg         out_ts_valid,
    input  wire        out_ts_ready,

    // Telemetry
    output reg  [31:0] bch_ok,
    output reg  [31:0] bch_fail,
    output reg  [31:0] bch_fixed_bits,
    output reg  [31:0] bb_hdr_err,
    output reg  [31:0] ts_pkts_out
);

`include "dvbt2_tx_tables.vh"
`include "dvbt2_ldpc_rx_tables.vh"

function [13:0] get_k_bch(input [2:0] r);
    case (r)
        3'd1: get_k_bch = 14'd7032;
        3'd2: get_k_bch = 14'd9552;
        3'd3: get_k_bch = 14'd10632;
        3'd4: get_k_bch = 14'd11712;
        3'd5: get_k_bch = 14'd12432;
        default: get_k_bch = 14'd13152;
    endcase
endfunction

// ============================================================================
// Pure Combinational GF(2^14) Multiplier mod 0x402B (~120 LUTs, 0 BRAM36)
// ============================================================================
function [13:0] gf14_mul(input [13:0] a, input [13:0] b);
    integer i;
    reg [13:0] aa, res;
    begin
        aa  = a;
        res = 14'd0;
        for (i = 0; i < 14; i = i + 1) begin
            if (b[i]) res = res ^ aa;
            if (aa[13]) aa = {aa[12:0], 1'b0} ^ 14'h002B;
            else        aa = {aa[12:0], 1'b0};
        end
        gf14_mul = res;
    end
endfunction

// ============================================================================
// BBFrame Bit Buffer: 16384 x 1-bit -> 1 RAMB18E1 (0.5 BRAM36)
// ============================================================================
(* ram_style = "block" *) reg bch_buf [0:16383];
reg        buf_we;
reg [13:0] buf_waddr, buf_raddr;
reg        buf_wdata, buf_rdata;
reg [3:0]  state;
wire       ext_can_step = (!out_ts_valid || out_ts_ready);
always @(posedge clk) begin
    if (buf_we) bch_buf[buf_waddr] <= buf_wdata;
    if (state != 4'd9 || ext_can_step) buf_rdata <= bch_buf[buf_raddr];
end

// ============================================================================
// FSM States
// ============================================================================
localparam [3:0]
    ST_LOAD       = 4'd0,
    ST_SYN_ODD    = 4'd1,
    ST_SYN_EVEN   = 4'd2,
    ST_BM_DISC    = 4'd3,
    ST_BM_INV     = 4'd4,
    ST_BM_UPD     = 4'd5,
    ST_CHIEN_INIT = 4'd6,
    ST_CHIEN_RUN  = 4'd7,
    ST_FLIP       = 4'd8,
    ST_EXTRACT    = 4'd9;

reg [13:0]  cur_k_bch;
reg [13:0]  cur_n_bch;     // cur_k_bch + 168
reg [13:0]  bit_cnt;

// Fast 168-bit BCH polynomial remainder
reg [167:0] bch_rem;
reg         rem_bad;

// GF(2^14) BCH Decoder registers (active only on residual errors)
reg [13:0]  syn [1:24];
reg [4:0]   syn_j;
reg [13:0]  syn_acc;
reg [13:0]  syn_alpha;
reg         pipe_v;

reg [13:0]  bm_C [0:13];
reg [13:0]  bm_B [0:13];
reg [13:0]  bm_T [0:13];
reg [4:0]   bm_r;          // 1..24
reg [3:0]   bm_L;          // 0..13
reg [4:0]   bm_m;          // 1..24
(* max_fanout = 24 *) reg [3:0] bm_i;          // loop counter
reg [13:0]  bm_bprev;
reg [13:0]  bm_d;
reg [13:0]  bm_coeff;
// GF inversion (a^(2^14 - 2) via 13 squarings + multiplies)
reg [13:0]  inv_sq;
reg [13:0]  inv_acc;
reg [4:0]   inv_step;

// Chien search registers (scans p = 0..n-1 corresponding to bit_idx = n-1-p)
reg [13:0]  ch_term [1:12];
reg [13:0]  ch_p;
reg [3:0]   ch_j;
reg [13:0]  ch_sum;
reg [13:0]  err_pos [0:11];
reg [3:0]   err_found;
reg [3:0]   flip_idx;
reg [1:0]   flip_phase;

// BBDescrambler + BBHeader + MPEG-TS extractor registers
reg [14:0]  scram_lfsr;
reg [13:0]  ext_bit;
reg [2:0]   ext_bpos;      // 0..7 within current byte
reg [6:0]   ext_shift;
reg [10:0]  ext_byte_idx;
reg [10:0]  ext_dfl_bytes;
reg [10:0]  ext_syncd_bytes;
reg         ext_has_syncd;
reg [7:0]   ext_crc8;
/* verilator lint_off UNUSEDSIGNAL */
reg [7:0]   bb_hdr4, bb_hdr5, bb_hdr6, bb_hdr7, bb_hdr8;
/* verilator lint_on UNUSEDSIGNAL */
reg         ext_hdr_ok;
reg         ext_pipe_v;

// Persistent cross-BBFrame MPEG-TS sync & 32-bit word packer
reg         ts_synced;
reg [7:0]   ts_pos;        // 0..187
reg [1:0]   ts_wbyte;      // 0..3 within 32-bit LE word
reg [23:0]  ts_wbuf;

assign in_ready = enable && (state == ST_LOAD);

// CRC-8 (poly 0xD5) 1-byte combinational step
/* verilator lint_off BLKSEQ */
function [7:0] crc8_byte(input [7:0] c, input [7:0] d);
    integer k;
    reg [7:0] r;
    begin
        r = c ^ d;
        for (k = 0; k < 8; k = k + 1)
            r = r[7] ? ({r[6:0], 1'b0} ^ 8'hD5) : {r[6:0], 1'b0};
        crc8_byte = r;
    end
endfunction
/* verilator lint_on BLKSEQ */

// Combinational shared GF(2^14) multiplier inputs
reg [13:0] gfm_a, gfm_b;
wire [13:0] gfm_p = gf14_mul(gfm_a, gfm_b);
always @(*) begin
    gfm_a = 14'd0;
    gfm_b = 14'd0;
    case (state)
        ST_SYN_ODD:   begin gfm_a = syn_acc;           gfm_b = syn_alpha; end
        ST_SYN_EVEN:  begin gfm_a = syn[syn_j >> 1];   gfm_b = syn[syn_j >> 1]; end
        ST_BM_DISC:   begin gfm_a = bm_C[bm_i];        gfm_b = syn[bm_r - {1'b0, bm_i}]; end
        ST_BM_INV:    begin gfm_a = (inv_step[0] == 1'b0) ? inv_sq : inv_acc;
                            gfm_b = (inv_step[0] == 1'b0) ? inv_sq : inv_sq; end
        ST_BM_UPD:    begin gfm_a = (bm_i == 4'd13) ? bm_d : bm_coeff;
                            gfm_b = (bm_i == 4'd13) ? inv_acc : bm_B[bm_i]; end
        ST_CHIEN_RUN: begin gfm_a = ch_term[ch_j];     gfm_b = dvbt2_gf_alpha_neg(ch_j); end
        default: ;
    endcase
end

// Combinational bch_buf read/write muxes
always @(*) begin
    buf_we    = 1'b0;
    buf_waddr = 14'd0;
    buf_wdata = 1'b0;
    buf_raddr = 14'd0;
    case (state)
        ST_LOAD: begin
            if (in_valid && in_ready) begin
                buf_we    = 1'b1;
                buf_waddr = in_first ? 14'd0 : bit_cnt;
                buf_wdata = in_bit;
            end
        end
        ST_SYN_ODD: begin
            buf_raddr = bit_cnt;
        end
        ST_FLIP: begin
            buf_raddr = err_pos[flip_idx];
            if (flip_phase == 2'd2) begin
                buf_we    = 1'b1;
                buf_waddr = err_pos[flip_idx];
                buf_wdata = ~buf_rdata;
            end
        end
        ST_EXTRACT: begin
            buf_raddr = ext_bit;
        end
        default: ;
    endcase
end

// ============================================================================
// Main Sequential FSM
// ============================================================================
integer ii;
wire [13:0] load_kb = in_first ? get_k_bch(cfg_rate) : cur_k_bch;
wire [13:0] load_nb = load_kb + 14'd168;
wire [13:0] load_bc = in_first ? 14'd0 : bit_cnt;

always @(posedge clk) begin
    if (!rst_n || !enable) begin
        state           <= ST_LOAD;
        cur_k_bch       <= 14'd10632;
        cur_n_bch       <= 14'd10800;
        bit_cnt         <= 14'd0;
        bch_rem         <= 168'd0;
        rem_bad         <= 1'b0;
        syn_j           <= 5'd1;
        syn_acc         <= 14'd0;
        syn_alpha       <= 14'h0002;
        pipe_v          <= 1'b0;
        bm_r            <= 5'd1;
        bm_L            <= 4'd0;
        bm_m            <= 5'd1;
        bm_i            <= 4'd0;
        bm_bprev        <= 14'd1;
        bm_d            <= 14'd0;
        bm_coeff        <= 14'd0;
        inv_sq          <= 14'd1;
        inv_acc         <= 14'd1;
        inv_step        <= 5'd0;
        ch_p            <= 14'd0;
        ch_j            <= 4'd1;
        ch_sum          <= 14'd0;
        err_found       <= 4'd0;
        flip_idx        <= 4'd0;
        flip_phase      <= 2'd0;
        scram_lfsr      <= 15'h00A9;
        ext_bit         <= 14'd0;
        ext_bpos        <= 3'd0;
        ext_shift       <= 7'd0;
        ext_byte_idx    <= 11'd0;
        ext_dfl_bytes   <= 11'd0;
        ext_syncd_bytes <= 11'd0;
        ext_has_syncd   <= 1'b0;
        ext_crc8        <= 8'd0;
        bb_hdr4         <= 8'd0;
        bb_hdr5         <= 8'd0;
        bb_hdr6         <= 8'd0;
        bb_hdr7         <= 8'd0;
        bb_hdr8         <= 8'd0;
        ext_hdr_ok      <= 1'b0;
        ext_pipe_v      <= 1'b0;
        ts_synced       <= 1'b0;
        ts_pos          <= 8'd0;
        ts_wbyte        <= 2'd0;
        ts_wbuf         <= 24'd0;
        out_ts_word     <= 32'd0;
        out_ts_valid    <= 1'b0;
        bch_ok          <= 32'd0;
        bch_fail        <= 32'd0;
        bch_fixed_bits  <= 32'd0;
        bb_hdr_err      <= 32'd0;
        ts_pkts_out     <= 32'd0;
    end else begin
        if (out_ts_valid && out_ts_ready) out_ts_valid <= 1'b0;

        case (state)
            // ================================================================
            // Load K_ldpc bits & run 168-bit LFSR BCH zero-syndrome check
            // ================================================================
            ST_LOAD: begin
                if (in_valid) begin
                    if (in_first) begin
                        cur_k_bch <= load_kb;
                        cur_n_bch <= load_nb;
                    end
                    begin : blk_rem
                        reg [167:0] r_cur;
                        reg         rb_cur;
                        reg         fb;
                        r_cur  = in_first ? 168'd0 : bch_rem;
                        rb_cur = in_first ? 1'b0   : rem_bad;
                        if (load_bc < load_kb) begin
                            fb = r_cur[167] ^ in_bit;
                            bch_rem <= {r_cur[166:0], 1'b0} ^ (fb ? DVBT2_BCH_POLY : 168'd0);
                            rem_bad <= rb_cur;
                        end else begin
                            if (in_bit != r_cur[167]) rb_cur = 1'b1;
                            bch_rem <= {r_cur[166:0], 1'b0};
                            rem_bad <= rb_cur;
                        end
                        if (in_last) begin
                            if (!rb_cur) begin
                                // 0 residual errors -> instant bypass to BBDescrambler & TS!
                                bch_ok       <= bch_ok + 32'd1;
                                scram_lfsr   <= 15'h00A9;
                                ext_bit      <= 14'd0;
                                ext_bpos     <= 3'd0;
                                ext_shift    <= 7'd0;
                                ext_byte_idx <= 11'd0;
                                ext_crc8     <= 8'd0;
                                ext_hdr_ok   <= 1'b0;
                                ext_pipe_v   <= 1'b0;
                                state        <= ST_EXTRACT;
                            end else begin
                                // Residual errors -> run full GF(2^14) t=12 BCH decoder!
                                syn_j     <= 5'd1;
                                syn_alpha <= dvbt2_gf_alpha_pow(5'd1);
                                syn_acc   <= 14'd0;
                                bit_cnt   <= 14'd0;
                                pipe_v    <= 1'b0;
                                state     <= ST_SYN_ODD;
                            end
                        end else begin
                            bit_cnt <= load_bc + 14'd1;
                        end
                    end
                end
            end

            // ================================================================
            // Compute 12 odd syndromes S[1,3,5,...,23] via Horner's rule
            // ================================================================
            ST_SYN_ODD: begin
                if (pipe_v) begin
                    syn_acc <= gfm_p ^ {13'd0, buf_rdata};
                end
                if (bit_cnt < cur_n_bch) begin
                    pipe_v  <= 1'b1;
                    bit_cnt <= bit_cnt + 14'd1;
                end else begin
                    pipe_v <= 1'b0;
                    if (!pipe_v) begin
                        syn[syn_j] <= syn_acc;
                        if (syn_j < 5'd23) begin
                            syn_j     <= syn_j + 5'd2;
                            syn_alpha <= dvbt2_gf_alpha_pow(syn_j + 5'd2);
                            syn_acc   <= 14'd0;
                            bit_cnt   <= 14'd0;
                        end else begin
                            syn_j <= 5'd2;
                            state <= ST_SYN_EVEN;
                        end
                    end
                end
            end

            // Derive even syndromes S[2k] = S[k]^2 in GF(2^14)
            ST_SYN_EVEN: begin
                syn[syn_j] <= gfm_p;
                if (syn_j < 5'd24) begin
                    syn_j <= syn_j + 5'd2;
                end else begin
                    // Init Berlekamp-Massey
                    for (ii = 0; ii <= 13; ii = ii + 1) begin
                        bm_C[ii] <= (ii == 0) ? 14'd1 : 14'd0;
                        bm_B[ii] <= (ii == 0) ? 14'd1 : 14'd0;
                    end
                    bm_r     <= 5'd1;
                    bm_L     <= 4'd0;
                    bm_m     <= 5'd1;
                    bm_bprev <= 14'd1;
                    bm_d     <= syn[1];
                    bm_i     <= 4'd1;
                    state    <= ST_BM_DISC;
                end
            end

            // ================================================================
            // Berlekamp-Massey over GF(2^14) (r = 1..24)
            // ================================================================
            ST_BM_DISC: begin
                if (bm_i <= bm_L) begin
                    bm_d <= bm_d ^ gfm_p;
                    bm_i <= bm_i + 4'd1;
                end else begin
                    if (bm_d == 14'd0) begin
                        bm_m <= bm_m + 5'd1;
                        if (bm_r == 5'd24) begin
                            state <= ST_CHIEN_INIT;
                        end else begin
                            bm_r <= bm_r + 5'd1;
                            bm_d <= syn[bm_r + 5'd1];
                            bm_i <= 4'd1;
                        end
                    end else begin
                        // Save T <= C, compute inv(bm_bprev) = bprev^(2^14 - 2)
                        for (ii = 0; ii <= 13; ii = ii + 1) bm_T[ii] <= bm_C[ii];
                        inv_sq   <= bm_bprev;
                        inv_acc  <= 14'd1;
                        inv_step <= 5'd0; // 13 pairs of (sq, mul): total 26 half-steps (0..25)
                        state    <= ST_BM_INV;
                    end
                end
            end

            // Compute inv_acc = bm_bprev^(2^14 - 2) = bprev^(2 + 4 + ... + 2^13)
            ST_BM_INV: begin
                if (inv_step[0] == 1'b0)
                    inv_sq  <= gfm_p;
                else
                    inv_acc <= gfm_p;
                if (inv_step == 5'd25) begin
                    bm_i  <= 4'd13; // First cycle of ST_BM_UPD computes bm_coeff = bm_d * inv_acc
                    state <= ST_BM_UPD;
                end else begin
                    inv_step <= inv_step + 5'd1;
                end
            end

            ST_BM_UPD: begin
                if (bm_i == 4'd13) begin
                    bm_coeff <= gfm_p;
                    bm_i     <= 4'd0;
                end else begin
                    if (bm_B[bm_i] != 14'd0 && ({1'b0, bm_i} + bm_m) <= 5'd13) begin
                        bm_C[bm_i + bm_m[3:0]] <= bm_C[bm_i + bm_m[3:0]] ^ gfm_p;
                    end
                    if (bm_i < 4'd12) begin
                        bm_i <= bm_i + 4'd1;
                    end else begin
                        if ({bm_L, 1'b0} <= (bm_r - 5'd1)) begin
                            bm_L     <= bm_r[3:0] - bm_L;
                            for (ii = 0; ii <= 13; ii = ii + 1) bm_B[ii] <= bm_T[ii];
                            bm_bprev <= bm_d;
                            bm_m     <= 5'd1;
                        end else begin
                            bm_m <= bm_m + 5'd1;
                        end
                        if (bm_r == 5'd24) begin
                            state <= ST_CHIEN_INIT;
                        end else begin
                            bm_r  <= bm_r + 5'd1;
                            bm_d  <= syn[bm_r + 5'd1];
                            bm_i  <= 4'd1;
                            state <= ST_BM_DISC;
                        end
                    end
                end
            end

            // ================================================================
            // Chien Search (backwards p=0..n-1 -> bit_idx = n-1-p, zero exp!)
            // ================================================================
            ST_CHIEN_INIT: begin
                if (bm_L == 4'd0 || bm_L > 4'd12) begin
                    bch_fail <= bch_fail + 32'd1;
                    state    <= ST_LOAD;
                end else begin
                    for (ii = 1; ii <= 12; ii = ii + 1) ch_term[ii] <= bm_C[ii];
                    ch_p      <= 14'd0;
                    ch_j      <= 4'd1;
                    ch_sum    <= bm_C[0];
                    err_found <= 4'd0;
                    state     <= ST_CHIEN_RUN;
                end
            end

            ST_CHIEN_RUN: begin
                // Accumulate sum_{j=1..L} ch_term[j] & advance ch_term[j] *= alpha^(-j) for next p
                if (ch_j <= bm_L) begin
                    ch_sum        <= ch_sum ^ ch_term[ch_j];
                    ch_term[ch_j] <= gfm_p;
                    ch_j          <= ch_j + 4'd1;
                end else begin
                    if (ch_sum == 14'd0) begin
                        if (err_found < 4'd12) begin
                            err_pos[err_found] <= (cur_n_bch - 14'd1) - ch_p;
                            err_found          <= err_found + 4'd1;
                        end
                    end
                    if (ch_p + 14'd1 < cur_n_bch) begin
                        ch_p   <= ch_p + 14'd1;
                        ch_j   <= 4'd1;
                        ch_sum <= bm_C[0];
                    end else begin
                        // Check if exact L roots found (including current ch_p match!)
                        begin : blk_ch_done
                            reg [3:0] final_found;
                            final_found = (ch_sum == 14'd0 && err_found < 4'd12) ? (err_found + 4'd1) : err_found;
                            if (final_found == bm_L) begin
                                err_found  <= final_found;
                                flip_idx   <= 4'd0;
                                flip_phase <= 2'd0;
                                state      <= ST_FLIP;
                            end else begin
                                bch_fail <= bch_fail + 32'd1;
                                state    <= ST_LOAD;
                            end
                        end
                    end
                end
            end

            // Flip the err_found corrected bit positions in bch_buf
            ST_FLIP: begin
                if (flip_phase < 2'd2) begin
                    flip_phase <= flip_phase + 2'd1;
                end else begin
                    flip_phase <= 2'd0;
                    if (flip_idx + 4'd1 < err_found) begin
                        flip_idx <= flip_idx + 4'd1;
                    end else begin
                        bch_fixed_bits <= bch_fixed_bits + {28'd0, err_found};
                        bch_ok         <= bch_ok + 32'd1;
                        scram_lfsr     <= 15'h00A9;
                        ext_bit        <= 14'd0;
                        ext_bpos       <= 3'd0;
                        ext_shift      <= 7'd0;
                        ext_byte_idx   <= 11'd0;
                        ext_crc8       <= 8'd0;
                        ext_hdr_ok     <= 1'b0;
                        ext_pipe_v     <= 1'b0;
                        state          <= ST_EXTRACT;
                    end
                end
            end

            // ================================================================
            // BBDescrambler + BBHeader Check + 188B MPEG-TS Streamer (32-bit LE)
            // ================================================================
            ST_EXTRACT: begin
                if (ext_can_step) begin
                    if (ext_pipe_v) begin
                        begin : blk_ext
                            reg fb;
                            reg dbit;
                            reg [7:0] full_byte;
                            reg [10:0] data_idx;
                            reg [7:0] ts_b;
                            reg [7:0] cur_tp;
                            reg       cur_sync;
                            fb   = scram_lfsr[13] ^ scram_lfsr[14];
                            dbit = buf_rdata ^ fb;
                            scram_lfsr <= {scram_lfsr[13:0], fb};
                            full_byte  = {ext_shift, dbit};
                            ext_shift  <= full_byte[6:0];

                            if (ext_bpos < 3'd7) begin
                                ext_bpos <= ext_bpos + 3'd1;
                            end else begin
                                ext_bpos     <= 3'd0;
                                ext_byte_idx <= ext_byte_idx + 11'd1;

                                // Parse 10-byte ETSI BBHeader
                                if (ext_byte_idx < 11'd9) begin
                                    ext_crc8 <= crc8_byte(ext_crc8, full_byte);
                                    if (ext_byte_idx == 11'd4) bb_hdr4 <= full_byte;
                                    if (ext_byte_idx == 11'd5) bb_hdr5 <= full_byte;
                                    if (ext_byte_idx == 11'd6) bb_hdr6 <= full_byte;
                                    if (ext_byte_idx == 11'd7) bb_hdr7 <= full_byte;
                                    if (ext_byte_idx == 11'd8) bb_hdr8 <= full_byte;
                                end else if (ext_byte_idx == 11'd9) begin
                                    if (full_byte == ext_crc8 && bb_hdr6 == 8'h47 &&
                                        ({bb_hdr4[5:0], bb_hdr5[7:3]} <= (cur_k_bch[13:3] - 11'd10)) &&
                                        (bb_hdr4[7:6] == 2'd0)) begin
                                        ext_hdr_ok      <= 1'b1;
                                        ext_dfl_bytes   <= {bb_hdr4[5:0], bb_hdr5[7:3]};
                                        ext_has_syncd   <= ({bb_hdr7, bb_hdr8} != 16'hFFFF);
                                        ext_syncd_bytes <= {bb_hdr7[5:0], bb_hdr8[7:3]};
                                    end else begin
                                        ext_hdr_ok <= 1'b0;
                                        bb_hdr_err <= bb_hdr_err + 32'd1;
                                        state      <= ST_LOAD;
                                    end
                                end else if (ext_hdr_ok) begin
                                    data_idx = ext_byte_idx - 11'd10;
                                    if (data_idx < ext_dfl_bytes) begin
                                        cur_sync = ts_synced;
                                        cur_tp   = ts_pos;
                                        if (ext_has_syncd && data_idx == ext_syncd_bytes) begin
                                            cur_sync = 1'b1;
                                            cur_tp   = 8'd0;
                                        end
                                        if (cur_sync) begin
                                            ts_b = (cur_tp == 8'd0) ? 8'h47 : full_byte;
                                            if (cur_tp == 8'd0) begin
                                                ts_wbuf[7:0] <= 8'h47;
                                                ts_wbyte     <= 2'd1;
                                            end else case (ts_wbyte)
                                                2'd0: begin ts_wbuf[7:0]   <= ts_b; ts_wbyte <= 2'd1; end
                                                2'd1: begin ts_wbuf[15:8]  <= ts_b; ts_wbyte <= 2'd2; end
                                                2'd2: begin ts_wbuf[23:16] <= ts_b; ts_wbyte <= 2'd3; end
                                                default: begin
                                                    out_ts_word  <= {ts_b, ts_wbuf};
                                                    out_ts_valid <= 1'b1;
                                                    ts_wbyte     <= 2'd0;
                                                end
                                            endcase
                                            if (cur_tp == 8'd187) begin
                                                ts_pos      <= 8'd0;
                                                ts_pkts_out <= ts_pkts_out + 32'd1;
                                            end else begin
                                                ts_pos <= cur_tp + 8'd1;
                                            end
                                            ts_synced <= 1'b1;
                                        end
                                    end
                                end
                            end
                        end
                    end

                    if (ext_bit < cur_k_bch) begin
                        ext_pipe_v <= 1'b1;
                        ext_bit    <= ext_bit + 14'd1;
                    end else begin
                        ext_pipe_v <= 1'b0;
                        if (!ext_pipe_v) state <= ST_LOAD;
                    end
                end
            end

            default: state <= ST_LOAD;
        endcase
    end
end

endmodule
