`timescale 1ns / 1ps

// ============================================================================
// DVB-T 2K Hardware TX FEC + Interleaver Core (QPSK / 16-QAM / 64-QAM, 1/2..7/8)
// ============================================================================
// Bit-exact hardware implementation of sw/dvbt_tx_fec.h (ETSI EN 300 744):
//   1. Automatic 12-packet null TS pre-warm of Forney interleaver on reset
//      (matches sw/dvbt_tx_fec.h startup whitening & PAPR identically)
//   2. Raw 188-byte MPEG-TS stream ingest (47 x 32-bit words/pkt, auto 0x47 align)
//   3. Energy dispersal PRBS (1 + X^14 + X^15, init 0x00A9, 0xB8 superframe)
//   4. Systematic Reed-Solomon RS(204,188) encoder (GF(2^8), poly 0x11D, fcr=0)
//   5. Forney convolutional byte interleaver (I=12, M=17, 1x RAMB18E1 2048x8)
//   6. 8-bit/clk K=7 convolutional encoder (G1=0171=0x79, G2=0133=0x5B) +
//      ETSI Table 3 puncturer (1/2, 2/3, 3/4, 5/6, 7/8)
//   7. Bit demux + 6-branch bit interleaver (6x RAMB18E1 ping-pong) +
//      2K symbol interleaver (dvbt_2k_perm_init.vh) + 32-bit symbol word packer
//      (96 / 190 / 304 words/sym with 0xD7BF / 0xD7B7 header) -> dvbt_tx_core
//
// Sustains full line rate up to 6 MHz 64-QAM 7/8 GI 1/32 (31.67 Mbps) with
// ~900 LUTs, 0 DSP48 slices, and ~5 BRAM36 tiles equivalent.
// ============================================================================

module dvbt_tx_fec (
    input  wire        clk,
    input  wire        rst_n,

    // Control inputs (iq_clk domain)
    input  wire [2:0]  fec_code,   // 000=1/2, 001=2/3, 010=3/4, 011=5/6, 100=7/8
    input  wire [1:0]  mod_sel,    // 00=QPSK, 01=16-QAM, 10=64-QAM

    // Upstream 32-bit raw MPEG-TS stream from util_ad9361_dac_upack
    // Little-endian bytes: [B0, B1, B2, B3] = {upack_q_in[15:8], upack_q_in[7:0], upack_i_in[15:8], upack_i_in[7:0]}
    output wire        upack_rd_en,
    input  wire        upack_rd_valid,
    input  wire [15:0] upack_i_in,
    input  wire [15:0] upack_q_in,

    // Downstream packed 32-bit OFDM symbol words -> dvbt_tx_core in_fifo
    input  wire        out_ready,  // 1 when dvbt_tx_core in_fifo has headroom for a full symbol
    output reg         out_valid,
    output reg  [31:0] out_word
);

    // ------------------------------------------------------------------------
    // GF(2^8) Constant Multiply & RS(204,188) Generator Polynomial (poly 0x11D)
    // ------------------------------------------------------------------------
    function [7:0] gf_mul;
        input [7:0] a;
        input [7:0] b;
        integer k;
        reg [7:0] p;
        reg [7:0] aa;
        begin
            p  = 8'd0;
            aa = a;
            for (k = 0; k < 8; k = k + 1) begin
                if (b[k]) p = p ^ aa;
                if (aa[7]) aa = {aa[6:0], 1'b0} ^ 8'h1D;
                else       aa = {aa[6:0], 1'b0};
            end
            gf_mul = p;
        end
    endfunction

    // DVB-T PRBS LFSR (1 + X^14 + X^15) initial state at byte 0 of pkt sf=0..7
    function [14:0] prbs_sf_seed;
        input [2:0] sf;
        begin
            case (sf)
                3'd0: prbs_sf_seed = 15'h00a9;
                3'd1: prbs_sf_seed = 15'h45ba;
                3'd2: prbs_sf_seed = 15'h3d85;
                3'd3: prbs_sf_seed = 15'h540d;
                3'd4: prbs_sf_seed = 15'h5404;
                3'd5: prbs_sf_seed = 15'h5c5a;
                3'd6: prbs_sf_seed = 15'h7a98;
                default: prbs_sf_seed = 15'h008c;
            endcase
        end
    endfunction

    // 8-bit parallel DVB-T PRBS step: returns {new_state[14:0], mask_byte[7:0]}
    function [22:0] prbs_step8;
        input [14:0] st_in;
        integer b;
        reg [14:0] s;
        reg [7:0]  m;
        reg        fb;
        begin
            s = st_in;
            m = 8'd0;
            for (b = 0; b < 8; b = b + 1) begin
                fb = s[13] ^ s[14];
                s  = {s[13:0], fb};
                m  = {m[6:0], fb};
            end
            prbs_step8 = {s, m};
        end
    endfunction

    // 8-bit parallel K=7 convolutional encoder (G1=0x79, G2=0x5B)
    // Returns {next_st[5:0], y_byte[7:0], x_byte[7:0]} (MSB = first bit)
    function [21:0] conv_enc8;
        input [5:0] st_in;
        input [7:0] din;
        integer b;
        reg [5:0] s;
        reg [6:0] r7;
        reg [7:0] xb, yb;
        begin
            s  = st_in;
            xb = 8'd0;
            yb = 8'd0;
            for (b = 7; b >= 0; b = b - 1) begin
                r7 = {din[b], s};
                xb = {xb[6:0], ^(r7 & 7'h79)};
                yb = {yb[6:0], ^(r7 & 7'h5B)};
                s  = r7[6:1];
            end
            conv_enc8 = {s, yb, xb};
        end
    endfunction

    // ETSI EN 300 744 Table 3 puncturer over 8 (X,Y) pairs
    // Returns {next_pidx[2:0], nbits[4:0], pbits[15:0]} (pbits[0] = earliest coded bit)
    function [23:0] punc_byte;
        input [2:0] fc;
        input [2:0] pidx_in;
        input [7:0] xb;
        input [7:0] yb;
        integer b;
        reg [2:0] pi;
        reg [2:0] pp;
        reg [4:0] cnt;
        reg [15:0] bits;
        reg kx, ky;
        begin
            case (fc)
                3'd0: pp = 3'd1; // 1/2
                3'd1: pp = 3'd2; // 2/3
                3'd2: pp = 3'd3; // 3/4
                3'd3: pp = 3'd5; // 5/6
                default: pp = 3'd7; // 7/8
            endcase
            pi   = pidx_in;
            cnt  = 5'd0;
            bits = 16'd0;
            for (b = 7; b >= 0; b = b - 1) begin
                case (fc)
                    3'd0: begin kx = 1'b1; ky = 1'b1; end
                    3'd1: begin kx = (pi == 3'd0); ky = 1'b1; end
                    3'd2: begin kx = (pi == 3'd0 || pi == 3'd2); ky = (pi == 3'd0 || pi == 3'd1); end
                    3'd3: begin kx = (pi == 3'd0 || pi == 3'd2 || pi == 3'd4); ky = (pi == 3'd0 || pi == 3'd1 || pi == 3'd3); end
                    default: begin kx = (pi == 3'd0 || pi == 3'd4 || pi == 3'd6); ky = (pi == 3'd0 || pi == 3'd1 || pi == 3'd2 || pi == 3'd3 || pi == 3'd5); end
                endcase
                if (kx) begin
                    bits[cnt[3:0]] = xb[b];
                    cnt = cnt + 5'd1;
                end
                if (ky) begin
                    bits[cnt[3:0]] = yb[b];
                    cnt = cnt + 5'd1;
                end
                if (pi + 3'd1 >= pp) pi = 3'd0;
                else                 pi = pi + 3'd1;
            end
            punc_byte = {pi, cnt, bits};
        end
    endfunction

    // ------------------------------------------------------------------------
    // 1. Small 16 x 32-bit Input Skid FIFO (absorbs upack 1-2 cycle latency)
    // ------------------------------------------------------------------------
    reg [31:0] skid_mem [0:15];
    reg [3:0]  skid_wr, skid_rd;
    reg [4:0]  skid_cnt;

    wire       skid_push = rst_n && upack_rd_valid && (skid_cnt < 5'd16);
    reg        skid_pop;
    wire [31:0] skid_head = skid_mem[skid_rd];

    // Pull from upack only after 12-packet Forney prewarm completes and skid has room
    reg        prewarming;
    assign upack_rd_en = rst_n && !prewarming && (skid_cnt < 5'd8);

    // Byte unpacker from 32-bit skid word
    reg [31:0] cur_word;
    reg [2:0]  word_bytes_left; // 0..4
    wire       have_in_byte = (word_bytes_left != 3'd0) || (skid_cnt != 5'd0);
    wire [7:0] next_in_byte = (word_bytes_left != 3'd0) ? cur_word[7:0] : skid_head[7:0];

    // ------------------------------------------------------------------------
    // 2. PRBS + Systematic RS(204,188) Encoder + Forney Interleaver (I=12,M=17)
    // ------------------------------------------------------------------------
    reg [3:0]  prewarm_cnt; // 0..11 (12 null TS packets)
    reg        ts_aligned;
    reg [2:0]  sf_idx;      // 0..7
    reg [7:0]  pkt_pos;     // 0..203
    reg [14:0] prbs_st;
    reg [7:0]  rs_rem [0:15];

    // Forney Interleaver: branch j=0 bypass; branches j=1..11 length j*17 (total 1122 B in 1 RAMB18E1)
    // 1-clock Simple Dual-Port (SDP) BRAM: read branch b while writing delayed branch b-1
    // (strictly disjoint address ranges -> zero collision, sustained 1.0 clk/byte for 1x 64-QAM 7/8!)
    (* ram_style = "block" *) reg [7:0] forney_mem [0:2047];
    reg [7:0]  f_ptr [1:11];
    reg [3:0]  f_branch; // 0..11
    reg        f_wr_en;
    reg [10:0] f_wr_addr;
    reg [7:0]  f_wr_data;
    reg        f_out_v;
    reg        f_out_b0;
    reg [7:0]  f_out_b0_d;
    reg [7:0]  f_rd_q;

    function [10:0] f_branch_base;
        input [3:0] b;
        begin
            case (b)
                4'd1:  f_branch_base = 11'd0;
                4'd2:  f_branch_base = 11'd17;
                4'd3:  f_branch_base = 11'd51;
                4'd4:  f_branch_base = 11'd102;
                4'd5:  f_branch_base = 11'd170;
                4'd6:  f_branch_base = 11'd255;
                4'd7:  f_branch_base = 11'd357;
                4'd8:  f_branch_base = 11'd476;
                4'd9:  f_branch_base = 11'd612;
                4'd10: f_branch_base = 11'd765;
                default: f_branch_base = 11'd935;
            endcase
        end
    endfunction

    function [7:0] f_branch_last;
        input [3:0] b;
        begin
            case (b)
                4'd1:  f_branch_last = 8'd16;
                4'd2:  f_branch_last = 8'd33;
                4'd3:  f_branch_last = 8'd50;
                4'd4:  f_branch_last = 8'd67;
                4'd5:  f_branch_last = 8'd84;
                4'd6:  f_branch_last = 8'd101;
                4'd7:  f_branch_last = 8'd118;
                4'd8:  f_branch_last = 8'd135;
                4'd9:  f_branch_last = 8'd152;
                4'd10: f_branch_last = 8'd169;
                default: f_branch_last = 8'd186;
            endcase
        end
    endfunction

    wire [7:0]  cur_f_ptr  = (f_branch >= 4'd1 && f_branch <= 4'd11) ? f_ptr[f_branch] : 8'd0;
    wire [10:0] cur_f_addr = f_branch_base(f_branch) + {3'd0, cur_f_ptr};

    // Null TS packet byte for 12-packet Forney pre-warm
    wire [7:0] null_byte = (pkt_pos == 8'd0) ? 8'h47 :
                           (pkt_pos == 8'd1) ? 8'h1F :
                           (pkt_pos == 8'd2) ? 8'hFF :
                           (pkt_pos == 8'd3) ? 8'h10 : 8'hFF;

    wire [7:0]  raw_ts_byte = prewarming ? null_byte : next_in_byte;
    wire [22:0] prbs_res    = prbs_step8(prbs_st);
    /* verilator lint_off UNUSEDSIGNAL */
    wire [22:0] prbs_b0_res = prbs_step8(prbs_sf_seed(sf_idx));
    /* verilator lint_on UNUSEDSIGNAL */
    wire [7:0]  scram_byte  = (pkt_pos == 8'd0) ? ((sf_idx == 3'd0) ? 8'hB8 : 8'h47) :
                                                  (raw_ts_byte ^ prbs_res[7:0]);
    wire [7:0]  cw_byte     = (pkt_pos < 8'd188) ? scram_byte : rs_rem[15];

    // RS(204,188) LFSR combinational feedback (poly 0x11D, fcr=0)
    wire [7:0] rs_fb = scram_byte ^ rs_rem[15];
    wire [7:0] rs_n0  = gf_mul(rs_fb, 8'h3b);
    wire [7:0] rs_n1  = rs_rem[0]  ^ gf_mul(rs_fb, 8'h24);
    wire [7:0] rs_n2  = rs_rem[1]  ^ gf_mul(rs_fb, 8'h32);
    wire [7:0] rs_n3  = rs_rem[2]  ^ gf_mul(rs_fb, 8'h62);
    wire [7:0] rs_n4  = rs_rem[3]  ^ gf_mul(rs_fb, 8'he5);
    wire [7:0] rs_n5  = rs_rem[4]  ^ gf_mul(rs_fb, 8'h29);
    wire [7:0] rs_n6  = rs_rem[5]  ^ gf_mul(rs_fb, 8'h41);
    wire [7:0] rs_n7  = rs_rem[6]  ^ gf_mul(rs_fb, 8'ha3);
    wire [7:0] rs_n8  = rs_rem[7]  ^ gf_mul(rs_fb, 8'h08);
    wire [7:0] rs_n9  = rs_rem[8]  ^ gf_mul(rs_fb, 8'h1e);
    wire [7:0] rs_n10 = rs_rem[9]  ^ gf_mul(rs_fb, 8'hd1);
    wire [7:0] rs_n11 = rs_rem[10] ^ gf_mul(rs_fb, 8'h44);
    wire [7:0] rs_n12 = rs_rem[11] ^ gf_mul(rs_fb, 8'hbd);
    wire [7:0] rs_n13 = rs_rem[12] ^ gf_mul(rs_fb, 8'h68);
    wire [7:0] rs_n14 = rs_rem[13] ^ gf_mul(rs_fb, 8'h0d);
    wire [7:0] rs_n15 = rs_rem[14] ^ gf_mul(rs_fb, 8'h3b);

    // ------------------------------------------------------------------------
    // 3. Convolutional Encoder + Puncturer + 48-bit Coded Bit Queue
    // ------------------------------------------------------------------------
    wire       ibyte_v = f_out_v;
    wire [7:0] ibyte_d = f_out_b0 ? f_out_b0_d : f_rd_q;
    reg [5:0]  conv_st;
    reg [2:0]  punc_idx;

    reg [47:0] bit_q;
    reg [5:0]  bit_q_cnt; // 0..48

    wire [2:0] v_bits = (mod_sel == 2'b01) ? 3'd4 :
                        (mod_sel == 2'b10) ? 3'd6 : 3'd2;

    // ------------------------------------------------------------------------
    // 4. Ping-Pong 6-Branch Bit Interleaver (distributed LUTRAM, 384 LUTs, -3 BRAM36) + 2K Sym Interleaver
    // ------------------------------------------------------------------------
    (* ram_style = "distributed" *) reg bit_mem0 [0:4095];
    (* ram_style = "distributed" *) reg bit_mem1 [0:4095];
    (* ram_style = "distributed" *) reg bit_mem2 [0:4095];
    (* ram_style = "distributed" *) reg bit_mem3 [0:4095];
    (* ram_style = "distributed" *) reg bit_mem4 [0:4095];
    (* ram_style = "distributed" *) reg bit_mem5 [0:4095];

    (* rom_style = "block" *) reg [10:0] h_even_rom [0:2047];
    (* rom_style = "block" *) reg [10:0] h_odd_rom  [0:2047];
    `include "dvbt_2k_perm_init.vh"

    reg        wr_bank;
    reg [10:0] wr_q;       // 0..1511
    reg        rd_bank;
    reg [1:0]  banks_full; // 0, 1, or 2 complete symbols buffered in ping-pong

    wire       wr_can_push = (banks_full < 2'd2);
    wire       pop_carrier = wr_can_push && (bit_q_cnt >= {3'd0, v_bits});

    // Demux v_bits from bit_q[5:0] into the 6 bit-interleaver streams (matches sw/dvbt_tx_fec.h)
    reg b0_in, b1_in, b2_in, b3_in, b4_in, b5_in;
    always @(*) begin
        b0_in = bit_q[0];
        b1_in = 1'b0; b2_in = 1'b0; b3_in = 1'b0; b4_in = 1'b0; b5_in = 1'b0;
        case (mod_sel)
            2'b01: begin // 16-QAM: b0<-x0, b1<-x2, b2<-x1, b3<-x3
                b1_in = bit_q[2]; b2_in = bit_q[1]; b3_in = bit_q[3];
            end
            2'b10: begin // 64-QAM: b0<-x0, b1<-x3, b2<-x1, b3<-x4, b4<-x2, b5<-x5
                b1_in = bit_q[3]; b2_in = bit_q[1]; b3_in = bit_q[4];
                b4_in = bit_q[2]; b5_in = bit_q[5];
            end
            default: begin // QPSK: b0<-x0, b1<-x1
                b1_in = bit_q[1];
            end
        endcase
    end

    // Gate upstream byte step so 48-bit bit_q never overflows (up to +16 in-flight +16 next <= 48)
    wire       need_ts_byte = (pkt_pos < 8'd188);
    wire       src_ready    = prewarming || !need_ts_byte || have_in_byte;
    wire       dst_ready    = prewarming || (bit_q_cnt <= 6'd16);
    wire       byte_step    = src_ready && dst_ready;

    // Resync scan if misaligned on non-prewarm TS byte
    wire       need_resync  = !prewarming && need_ts_byte && have_in_byte && !ts_aligned && (next_in_byte != 8'h47);
    wire       real_step    = byte_step && !need_resync;

    wire       forney_do_rd = real_step && (f_branch != 4'd0);

    // Reset-free Forney Simple Dual-Port BRAM (concurrent write branch b-1, read branch b)
    always @(posedge clk) begin
        if (rst_n && f_wr_en) begin
            forney_mem[f_wr_addr] <= f_wr_data;
        end
        if (forney_do_rd) begin
            f_rd_q <= forney_mem[cur_f_addr];
        end
    end

    // Combinational Conv + Puncturer on ibyte_d
    wire [21:0] conv_out = conv_enc8(conv_st, ibyte_d);
    wire [23:0] punc_out = punc_byte(fec_code, punc_idx, conv_out[7:0], conv_out[15:8]);

    // ------------------------------------------------------------------------
    // 5. Symbol Readout Pipeline (Header -> Perm ROM -> Bit-Int BRAMs -> 32b Pack)
    // ------------------------------------------------------------------------
    localparam [1:0] RD_IDLE = 2'd0, RD_HDR = 2'd1, RD_RUN = 2'd2, RD_DRAIN = 2'd3;

    reg [1:0]  rd_st;
    reg [6:0]  sym_idx;   // 0..67
    reg [1:0]  frame_num; // 0..3
    reg [10:0] rd_p;      // 0..1511

    // Stage 1: Permutation ROM read (1 cycle)
    reg        s1_v;
    reg        s1_last;
    reg        s1_odd;
    reg [10:0] h_even_q, h_odd_q;

    wire [10:0] s1_a_idx = s1_odd ? h_even_q : h_odd_q;

    // Divider-free a_idx = base + w (base = floor(a_idx/126)*126, w = a_idx % 126)
    reg [10:0] s1_base;
    always @(*) begin
        if      (s1_a_idx < 11'd126)  s1_base = 11'd0;
        else if (s1_a_idx < 11'd252)  s1_base = 11'd126;
        else if (s1_a_idx < 11'd378)  s1_base = 11'd252;
        else if (s1_a_idx < 11'd504)  s1_base = 11'd378;
        else if (s1_a_idx < 11'd630)  s1_base = 11'd504;
        else if (s1_a_idx < 11'd756)  s1_base = 11'd630;
        else if (s1_a_idx < 11'd882)  s1_base = 11'd756;
        else if (s1_a_idx < 11'd1008) s1_base = 11'd882;
        else if (s1_a_idx < 11'd1134) s1_base = 11'd1008;
        else if (s1_a_idx < 11'd1260) s1_base = 11'd1134;
        else if (s1_a_idx < 11'd1386) s1_base = 11'd1260;
        else                          s1_base = 11'd1386;
    end
    /* verilator lint_off UNUSEDSIGNAL */
    wire [10:0] s1_w_full = s1_a_idx - s1_base;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [6:0]  s1_w = s1_w_full[6:0];

    // Cyclic bit-interleaver shifts: {0, 63, 105, 42, 21, 84} mod 126
    wire [6:0]  w_s0 = s1_w;
    wire [6:0]  w_s1 = (s1_w < 7'd63)  ? (s1_w + 7'd63)  : (s1_w - 7'd63);
    wire [6:0]  w_s2 = (s1_w < 7'd21)  ? (s1_w + 7'd105) : (s1_w - 7'd21);
    wire [6:0]  w_s3 = (s1_w < 7'd84)  ? (s1_w + 7'd42)  : (s1_w - 7'd84);
    wire [6:0]  w_s4 = (s1_w < 7'd105) ? (s1_w + 7'd21)  : (s1_w - 7'd105);
    wire [6:0]  w_s5 = (s1_w < 7'd42)  ? (s1_w + 7'd84)  : (s1_w - 7'd42);

    wire [10:0] rd_a0 = s1_base + {4'd0, w_s0};
    wire [10:0] rd_a1 = s1_base + {4'd0, w_s1};
    wire [10:0] rd_a2 = s1_base + {4'd0, w_s2};
    wire [10:0] rd_a3 = s1_base + {4'd0, w_s3};
    wire [10:0] rd_a4 = s1_base + {4'd0, w_s4};
    wire [10:0] rd_a5 = s1_base + {4'd0, w_s5};

    // Stage 2: 6-bit BRAM read (1 cycle)
    reg        s2_v;
    reg        s2_last;
    reg        q0, q1, q2, q3, q4, q5;

    // Reset-free Block ROM lookup
    always @(posedge clk) begin
        if (rd_st == RD_RUN) begin
            h_even_q <= h_even_rom[rd_p];
            h_odd_q  <= h_odd_rom[rd_p];
        end
    end

    // Reset-free 6-Branch Bit Interleaver SDP BRAMs (6 x RAMB18E1)
    always @(posedge clk) begin
        if (rst_n && pop_carrier) begin
            bit_mem0[{wr_bank, wr_q}] <= b0_in;
            bit_mem1[{wr_bank, wr_q}] <= b1_in;
            bit_mem2[{wr_bank, wr_q}] <= b2_in;
            bit_mem3[{wr_bank, wr_q}] <= b3_in;
            bit_mem4[{wr_bank, wr_q}] <= b4_in;
            bit_mem5[{wr_bank, wr_q}] <= b5_in;
        end
        if (s1_v) begin
            q0 <= bit_mem0[{rd_bank, rd_a0}];
            q1 <= bit_mem1[{rd_bank, rd_a1}];
            q2 <= bit_mem2[{rd_bank, rd_a2}];
            q3 <= bit_mem3[{rd_bank, rd_a3}];
            q4 <= bit_mem4[{rd_bank, rd_a4}];
            q5 <= bit_mem5[{rd_bank, rd_a5}];
        end
    end

    // Stage 3: 32-bit symbol word packer
    reg [31:0] pack_word;
    reg [4:0]  pack_bit_pos; // 0..30
    wire [5:0] pack_limit = (mod_sel == 2'b10) ? 6'd30 : 6'd32; // 64-QAM: 5x6=30b; QPSK/16-QAM: 32b

    // Combinational next 48-bit bit_q update
    wire [47:0] bit_q_shifted = pop_carrier ? (bit_q >> v_bits) : bit_q;
    wire [5:0]  bit_q_after   = bit_q_cnt - (pop_carrier ? {3'd0, v_bits} : 6'd0);
    wire [47:0] punc_shifted  = {32'd0, punc_out[15:0]} << bit_q_after;
    wire [47:0] bit_q_next    = ibyte_v ? (bit_q_shifted | punc_shifted) : bit_q_shifted;
    wire [5:0]  bit_q_cnt_nxt = bit_q_after + (ibyte_v ? {1'b0, punc_out[20:16]} : 6'd0);

    // Combinational byte-unpacker consume decision
    wire consume_in_byte = need_resync || (real_step && !prewarming && need_ts_byte);
    always @(*) begin
        skid_pop = consume_in_byte && (word_bytes_left == 3'd0) && (skid_cnt != 5'd0);
    end

    wire wr_sym_done = pop_carrier && (wr_q == 11'd1511);
    wire rd_sym_done = s2_v && s2_last;

    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            skid_wr         <= 4'd0;
            skid_rd         <= 4'd0;
            skid_cnt        <= 5'd0;
            cur_word        <= 32'd0;
            word_bytes_left <= 3'd0;

            prewarming      <= 1'b1;
            prewarm_cnt     <= 4'd0;
            ts_aligned      <= 1'b0;
            sf_idx          <= 3'd0;
            pkt_pos         <= 8'd0;
            prbs_st         <= 15'h00a9;
            for (i = 0; i < 16; i = i + 1) rs_rem[i] <= 8'd0;

            for (i = 1; i <= 11; i = i + 1) f_ptr[i] <= 8'd0;
            f_branch        <= 4'd0;
            f_wr_en         <= 1'b0;
            f_wr_addr       <= 11'd0;
            f_wr_data       <= 8'd0;
            f_out_v         <= 1'b0;
            f_out_b0        <= 1'b0;
            f_out_b0_d      <= 8'd0;

            conv_st         <= 6'd0;
            punc_idx        <= 3'd0;
            bit_q           <= 48'd0;
            bit_q_cnt       <= 6'd0;

            wr_bank         <= 1'b0;
            wr_q            <= 11'd0;
            rd_bank         <= 1'b0;
            banks_full      <= 2'd0;

            rd_st           <= RD_IDLE;
            sym_idx         <= 7'd0;
            frame_num       <= 2'd0;
            rd_p            <= 11'd0;
            s1_v            <= 1'b0;
            s1_last         <= 1'b0;
            s1_odd          <= 1'b0;
            s2_v            <= 1'b0;
            s2_last         <= 1'b0;
            pack_word       <= 32'd0;
            pack_bit_pos    <= 5'd0;
            out_valid       <= 1'b0;
            out_word        <= 32'd0;
        end else begin
            // 1. Skid FIFO + 32-bit -> 8-bit unpacker
            if (skid_push) begin
                skid_mem[skid_wr] <= {upack_q_in, upack_i_in};
                skid_wr <= skid_wr + 4'd1;
            end
            if (skid_pop) begin
                skid_rd <= skid_rd + 4'd1;
            end
            case ({skid_push, skid_pop})
                2'b10:   skid_cnt <= skid_cnt + 5'd1;
                2'b01:   skid_cnt <= skid_cnt - 5'd1;
                default: ;
            endcase

            if (consume_in_byte) begin
                if (word_bytes_left == 3'd0) begin
                    cur_word        <= {8'd0, skid_head[31:8]};
                    word_bytes_left <= 3'd3;
                end else begin
                    cur_word        <= {8'd0, cur_word[31:8]};
                    word_bytes_left <= word_bytes_left - 3'd1;
                end
            end

            // 2. PRBS + RS(204,188) + 1-Clock SDP Forney Interleaver
            f_wr_en <= 1'b0;
            f_out_v <= 1'b0;
            if (real_step) begin
                if (!prewarming && pkt_pos == 8'd0) begin
                    if (next_in_byte == 8'h47) ts_aligned <= 1'b1;
                end

                // PRBS + RS LFSR update
                if (pkt_pos == 8'd0) begin
                    if (sf_idx == 3'd0) begin
                        prbs_st <= 15'h00a9;
                    end else begin
                        prbs_st <= prbs_b0_res[22:8];
                    end
                    rs_rem[0]  <= rs_n0;  rs_rem[1]  <= rs_n1;  rs_rem[2]  <= rs_n2;  rs_rem[3]  <= rs_n3;
                    rs_rem[4]  <= rs_n4;  rs_rem[5]  <= rs_n5;  rs_rem[6]  <= rs_n6;  rs_rem[7]  <= rs_n7;
                    rs_rem[8]  <= rs_n8;  rs_rem[9]  <= rs_n9;  rs_rem[10] <= rs_n10; rs_rem[11] <= rs_n11;
                    rs_rem[12] <= rs_n12; rs_rem[13] <= rs_n13; rs_rem[14] <= rs_n14; rs_rem[15] <= rs_n15;
                    pkt_pos    <= 8'd1;
                end else if (pkt_pos < 8'd188) begin
                    prbs_st    <= prbs_res[22:8];
                    rs_rem[0]  <= rs_n0;  rs_rem[1]  <= rs_n1;  rs_rem[2]  <= rs_n2;  rs_rem[3]  <= rs_n3;
                    rs_rem[4]  <= rs_n4;  rs_rem[5]  <= rs_n5;  rs_rem[6]  <= rs_n6;  rs_rem[7]  <= rs_n7;
                    rs_rem[8]  <= rs_n8;  rs_rem[9]  <= rs_n9;  rs_rem[10] <= rs_n10; rs_rem[11] <= rs_n11;
                    rs_rem[12] <= rs_n12; rs_rem[13] <= rs_n13; rs_rem[14] <= rs_n14; rs_rem[15] <= rs_n15;
                    pkt_pos    <= pkt_pos + 8'd1;
                end else begin
                    // Shift out 16 RS parity bytes
                    for (i = 15; i >= 1; i = i - 1) rs_rem[i] <= rs_rem[i - 1];
                    rs_rem[0] <= 8'd0;
                    if (pkt_pos == 8'd203) begin
                        pkt_pos <= 8'd0;
                        if (prewarming) begin
                            if (prewarm_cnt == 4'd11) begin
                                prewarming  <= 1'b0;
                                prewarm_cnt <= 4'd0;
                                sf_idx      <= 3'd0;
                            end else begin
                                prewarm_cnt <= prewarm_cnt + 4'd1;
                                sf_idx      <= sf_idx + 3'd1;
                            end
                        end else begin
                            sf_idx <= sf_idx + 3'd1;
                        end
                    end else begin
                        pkt_pos <= pkt_pos + 8'd1;
                    end
                end

                // 1-clock pipelined SDP Forney step
                f_out_v <= !prewarming;
                if (f_branch == 4'd0) begin
                    f_out_b0   <= 1'b1;
                    f_out_b0_d <= cw_byte;
                    f_branch   <= 4'd1;
                end else begin
                    f_out_b0  <= 1'b0;
                    f_wr_en   <= 1'b1;
                    f_wr_addr <= cur_f_addr;
                    f_wr_data <= cw_byte;
                    if (f_ptr[f_branch] == f_branch_last(f_branch))
                        f_ptr[f_branch] <= 8'd0;
                    else
                        f_ptr[f_branch] <= f_ptr[f_branch] + 8'd1;
                    f_branch <= (f_branch == 4'd11) ? 4'd0 : (f_branch + 4'd1);
                end
            end else if (!prewarming && real_step == 1'b0 && byte_step && need_resync) begin
                ts_aligned <= 1'b0;
            end

            // 3. Conv + Puncturer + Bit Queue + Ping-Pong Bit-Interleaver Write
            if (ibyte_v) begin
                conv_st  <= conv_out[21:16];
                punc_idx <= punc_out[23:21];
            end
            bit_q     <= bit_q_next;
            bit_q_cnt <= bit_q_cnt_nxt;

            if (pop_carrier) begin
                if (wr_q == 11'd1511) begin
                    wr_q    <= 11'd0;
                    wr_bank <= ~wr_bank;
                end else begin
                    wr_q <= wr_q + 11'd1;
                end
            end

            // Track full ping-pong banks
            case ({wr_sym_done, rd_sym_done})
                2'b10:   banks_full <= banks_full + 2'd1;
                2'b01:   banks_full <= banks_full - 2'd1;
                default: ;
            endcase

            // 4. Symbol Readout & 32-bit Word Packer -> dvbt_tx_core in_fifo
            out_valid <= 1'b0;
            s1_v      <= 1'b0;
            s2_v      <= s1_v;
            s2_last   <= s1_last;

            case (rd_st)
                RD_IDLE: begin
                    if (banks_full != 2'd0 && out_ready) begin
                        rd_st <= RD_HDR;
                    end
                end
                RD_HDR: begin
                    out_valid    <= 1'b1;
                    out_word     <= {(sym_idx == 7'd0) ? 16'hD7BF : 16'hD7B7, 7'd0, sym_idx, frame_num};
                    rd_p         <= 11'd0;
                    pack_word    <= 32'd0;
                    pack_bit_pos <= 5'd0;
                    rd_st        <= RD_RUN;
                end
                RD_RUN: begin
                    s1_v    <= 1'b1;
                    s1_odd  <= sym_idx[0];
                    s1_last <= (rd_p == 11'd1511);
                    if (rd_p == 11'd1511) begin
                        rd_st <= RD_DRAIN;
                    end else begin
                        rd_p <= rd_p + 11'd1;
                    end
                end
                RD_DRAIN: begin
                    if (s2_v && s2_last) begin
                        rd_bank <= ~rd_bank;
                        if (sym_idx == 7'd67) begin
                            sym_idx   <= 7'd0;
                            frame_num <= frame_num + 2'd1;
                        end else begin
                            sym_idx <= sym_idx + 7'd1;
                        end
                        rd_st <= RD_IDLE;
                    end
                end
            endcase

            // Pack arriving interleaved carrier bits (q0..q5) into 32-bit words
            if (s2_v) begin : blk_pack
                reg [31:0] w_next;
                reg [5:0]  next_pos;
                w_next = pack_word;
                case (mod_sel)
                    2'b01: begin // 16-QAM: 4 bits/carrier
                        w_next = w_next | ({28'd0, q3, q2, q1, q0} << pack_bit_pos);
                        next_pos = {1'b0, pack_bit_pos} + 6'd4;
                    end
                    2'b10: begin // 64-QAM: 6 bits/carrier
                        w_next = w_next | ({26'd0, q5, q4, q3, q2, q1, q0} << pack_bit_pos);
                        next_pos = {1'b0, pack_bit_pos} + 6'd6;
                    end
                    default: begin // QPSK: 2 bits/carrier
                        w_next = w_next | ({30'd0, q1, q0} << pack_bit_pos);
                        next_pos = {1'b0, pack_bit_pos} + 6'd2;
                    end
                endcase
                if (next_pos >= pack_limit || s2_last) begin
                    out_valid    <= 1'b1;
                    out_word     <= w_next;
                    pack_word    <= 32'd0;
                    pack_bit_pos <= 5'd0;
                end else begin
                    pack_word    <= w_next;
                    pack_bit_pos <= next_pos[4:0];
                end
            end
        end
    end

endmodule
