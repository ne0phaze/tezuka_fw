`timescale 1ns / 1ps

// ============================================================================
// DVB-T RX FEC Stage 4: Compact Serialized RS(204,188) + PRBS Descrambler
//                       + 32-bit MPEG-TS DMA Packer
// ============================================================================
// Shortened RS(204,188) over GF(2^8), primitive poly 0x11D, fcr=0 (roots
// alpha^0 .. alpha^15), t=8 max correctable byte errors.
//
// Architecture (0 DSPs, ~1,100 LUTs, 1 RAMB18E1):
//   - Ping-pong 2 x 256 x 8 BRAM stores incoming 204-byte codeword while the
//     previous codeword is decoded, verified, PRBS-descrambled, and packed.
//   - All 16 syndromes S[0..15] computed ON THE FLY as bytes arrive (zero
//     extra cycles; clean packets skip straight to emit in 1 clock!).
//   - Single shared GF(2^8) multiplier + 256x8 GF inverse LUT drives:
//       * Berlekamp-Massey (<= 416 clocks)
//       * Iterative Chien Search (8 init + 204 clocks)
//       * Omega & Forney Error Evaluator (<= 344 clocks)
//       * Post-correction 16-root Syndrome Verification (204 clocks)
//       * 8-seed parallel DVB-T PRBS Descrambler (1 + X^14 + X^15, 0x00A9)
//         + 4-byte little-endian 32-bit DMA packer (47 words / 188B TS pkt)
//   - Worst-case 8-error latency: <= 1,364 clocks (< 1,710 clocks/pkt even at
//     6 MHz Rate 2/3!).
// ============================================================================

module dvbt_rx_rs204 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,

    // From dvbt_rx_sync_forney.v
    input  wire        in_valid,
    input  wire [7:0]  in_byte,
    input  wire [7:0]  in_pos,       // 0..203
    input  wire [2:0]  in_sf_idx,    // 0..7

    // Unlock pulse back to dvbt_rx_sync_forney on >= 8 consecutive RS failures
    output reg         rs_lost_sync,

    // Finished 188-byte MPEG-TS packed as 47 x 32-bit words -> util_ad9361_adc_pack
    // DDR3 little-endian byte stream: [B0, B1, B2, B3] = {out_q[15:8], out_q[7:0], out_i[15:8], out_i[7:0]}
    output reg         out_valid,
    output reg  [15:0] out_i,        // {B1, B0}
    output reg  [15:0] out_q,        // {B3, B2}

    // Hardware FEC telemetry counters
    output reg  [31:0] ok_pkts,
    output reg  [31:0] bad_pkts,
    output reg  [31:0] rs_fixes
);

    // ------------------------------------------------------------------------
    // GF(2^8) Arithmetic Helpers (primitive polynomial x^8+x^4+x^3+x^2+1 = 0x11D)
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

    function [7:0] gf_inv_lut;
        input [7:0] x;
        begin
            case (x)
                8'h00: gf_inv_lut = 8'h00; 8'h01: gf_inv_lut = 8'h01; 8'h02: gf_inv_lut = 8'h8e; 8'h03: gf_inv_lut = 8'hf4;
                8'h04: gf_inv_lut = 8'h47; 8'h05: gf_inv_lut = 8'ha7; 8'h06: gf_inv_lut = 8'h7a; 8'h07: gf_inv_lut = 8'hba;
                8'h08: gf_inv_lut = 8'had; 8'h09: gf_inv_lut = 8'h9d; 8'h0a: gf_inv_lut = 8'hdd; 8'h0b: gf_inv_lut = 8'h98;
                8'h0c: gf_inv_lut = 8'h3d; 8'h0d: gf_inv_lut = 8'haa; 8'h0e: gf_inv_lut = 8'h5d; 8'h0f: gf_inv_lut = 8'h96;
                8'h10: gf_inv_lut = 8'hd8; 8'h11: gf_inv_lut = 8'h72; 8'h12: gf_inv_lut = 8'hc0; 8'h13: gf_inv_lut = 8'h58;
                8'h14: gf_inv_lut = 8'he0; 8'h15: gf_inv_lut = 8'h3e; 8'h16: gf_inv_lut = 8'h4c; 8'h17: gf_inv_lut = 8'h66;
                8'h18: gf_inv_lut = 8'h90; 8'h19: gf_inv_lut = 8'hde; 8'h1a: gf_inv_lut = 8'h55; 8'h1b: gf_inv_lut = 8'h80;
                8'h1c: gf_inv_lut = 8'ha0; 8'h1d: gf_inv_lut = 8'h83; 8'h1e: gf_inv_lut = 8'h4b; 8'h1f: gf_inv_lut = 8'h2a;
                8'h20: gf_inv_lut = 8'h6c; 8'h21: gf_inv_lut = 8'hed; 8'h22: gf_inv_lut = 8'h39; 8'h23: gf_inv_lut = 8'h51;
                8'h24: gf_inv_lut = 8'h60; 8'h25: gf_inv_lut = 8'h56; 8'h26: gf_inv_lut = 8'h2c; 8'h27: gf_inv_lut = 8'h8a;
                8'h28: gf_inv_lut = 8'h70; 8'h29: gf_inv_lut = 8'hd0; 8'h2a: gf_inv_lut = 8'h1f; 8'h2b: gf_inv_lut = 8'h4a;
                8'h2c: gf_inv_lut = 8'h26; 8'h2d: gf_inv_lut = 8'h8b; 8'h2e: gf_inv_lut = 8'h33; 8'h2f: gf_inv_lut = 8'h6e;
                8'h30: gf_inv_lut = 8'h48; 8'h31: gf_inv_lut = 8'h89; 8'h32: gf_inv_lut = 8'h6f; 8'h33: gf_inv_lut = 8'h2e;
                8'h34: gf_inv_lut = 8'ha4; 8'h35: gf_inv_lut = 8'hc3; 8'h36: gf_inv_lut = 8'h40; 8'h37: gf_inv_lut = 8'h5e;
                8'h38: gf_inv_lut = 8'h50; 8'h39: gf_inv_lut = 8'h22; 8'h3a: gf_inv_lut = 8'hcf; 8'h3b: gf_inv_lut = 8'ha9;
                8'h3c: gf_inv_lut = 8'hab; 8'h3d: gf_inv_lut = 8'h0c; 8'h3e: gf_inv_lut = 8'h15; 8'h3f: gf_inv_lut = 8'he1;
                8'h40: gf_inv_lut = 8'h36; 8'h41: gf_inv_lut = 8'h5f; 8'h42: gf_inv_lut = 8'hf8; 8'h43: gf_inv_lut = 8'hd5;
                8'h44: gf_inv_lut = 8'h92; 8'h45: gf_inv_lut = 8'h4e; 8'h46: gf_inv_lut = 8'ha6; 8'h47: gf_inv_lut = 8'h04;
                8'h48: gf_inv_lut = 8'h30; 8'h49: gf_inv_lut = 8'h88; 8'h4a: gf_inv_lut = 8'h2b; 8'h4b: gf_inv_lut = 8'h1e;
                8'h4c: gf_inv_lut = 8'h16; 8'h4d: gf_inv_lut = 8'h67; 8'h4e: gf_inv_lut = 8'h45; 8'h4f: gf_inv_lut = 8'h93;
                8'h50: gf_inv_lut = 8'h38; 8'h51: gf_inv_lut = 8'h23; 8'h52: gf_inv_lut = 8'h68; 8'h53: gf_inv_lut = 8'h8c;
                8'h54: gf_inv_lut = 8'h81; 8'h55: gf_inv_lut = 8'h1a; 8'h56: gf_inv_lut = 8'h25; 8'h57: gf_inv_lut = 8'h61;
                8'h58: gf_inv_lut = 8'h13; 8'h59: gf_inv_lut = 8'hc1; 8'h5a: gf_inv_lut = 8'hcb; 8'h5b: gf_inv_lut = 8'h63;
                8'h5c: gf_inv_lut = 8'h97; 8'h5d: gf_inv_lut = 8'h0e; 8'h5e: gf_inv_lut = 8'h37; 8'h5f: gf_inv_lut = 8'h41;
                8'h60: gf_inv_lut = 8'h24; 8'h61: gf_inv_lut = 8'h57; 8'h62: gf_inv_lut = 8'hca; 8'h63: gf_inv_lut = 8'h5b;
                8'h64: gf_inv_lut = 8'hb9; 8'h65: gf_inv_lut = 8'hc4; 8'h66: gf_inv_lut = 8'h17; 8'h67: gf_inv_lut = 8'h4d;
                8'h68: gf_inv_lut = 8'h52; 8'h69: gf_inv_lut = 8'h8d; 8'h6a: gf_inv_lut = 8'hef; 8'h6b: gf_inv_lut = 8'hb3;
                8'h6c: gf_inv_lut = 8'h20; 8'h6d: gf_inv_lut = 8'hec; 8'h6e: gf_inv_lut = 8'h2f; 8'h6f: gf_inv_lut = 8'h32;
                8'h70: gf_inv_lut = 8'h28; 8'h71: gf_inv_lut = 8'hd1; 8'h72: gf_inv_lut = 8'h11; 8'h73: gf_inv_lut = 8'hd9;
                8'h74: gf_inv_lut = 8'he9; 8'h75: gf_inv_lut = 8'hfb; 8'h76: gf_inv_lut = 8'hda; 8'h77: gf_inv_lut = 8'h79;
                8'h78: gf_inv_lut = 8'hdb; 8'h79: gf_inv_lut = 8'h77; 8'h7a: gf_inv_lut = 8'h06; 8'h7b: gf_inv_lut = 8'hbb;
                8'h7c: gf_inv_lut = 8'h84; 8'h7d: gf_inv_lut = 8'hcd; 8'h7e: gf_inv_lut = 8'hfe; 8'h7f: gf_inv_lut = 8'hfc;
                8'h80: gf_inv_lut = 8'h1b; 8'h81: gf_inv_lut = 8'h54; 8'h82: gf_inv_lut = 8'ha1; 8'h83: gf_inv_lut = 8'h1d;
                8'h84: gf_inv_lut = 8'h7c; 8'h85: gf_inv_lut = 8'hcc; 8'h86: gf_inv_lut = 8'he4; 8'h87: gf_inv_lut = 8'hb0;
                8'h88: gf_inv_lut = 8'h49; 8'h89: gf_inv_lut = 8'h31; 8'h8a: gf_inv_lut = 8'h27; 8'h8b: gf_inv_lut = 8'h2d;
                8'h8c: gf_inv_lut = 8'h53; 8'h8d: gf_inv_lut = 8'h69; 8'h8e: gf_inv_lut = 8'h02; 8'h8f: gf_inv_lut = 8'hf5;
                8'h90: gf_inv_lut = 8'h18; 8'h91: gf_inv_lut = 8'hdf; 8'h92: gf_inv_lut = 8'h44; 8'h93: gf_inv_lut = 8'h4f;
                8'h94: gf_inv_lut = 8'h9b; 8'h95: gf_inv_lut = 8'hbc; 8'h96: gf_inv_lut = 8'h0f; 8'h97: gf_inv_lut = 8'h5c;
                8'h98: gf_inv_lut = 8'h0b; 8'h99: gf_inv_lut = 8'hdc; 8'h9a: gf_inv_lut = 8'hbd; 8'h9b: gf_inv_lut = 8'h94;
                8'h9c: gf_inv_lut = 8'hac; 8'h9d: gf_inv_lut = 8'h09; 8'h9e: gf_inv_lut = 8'hc7; 8'h9f: gf_inv_lut = 8'ha2;
                8'ha0: gf_inv_lut = 8'h1c; 8'ha1: gf_inv_lut = 8'h82; 8'ha2: gf_inv_lut = 8'h9f; 8'ha3: gf_inv_lut = 8'hc6;
                8'ha4: gf_inv_lut = 8'h34; 8'ha5: gf_inv_lut = 8'hc2; 8'ha6: gf_inv_lut = 8'h46; 8'ha7: gf_inv_lut = 8'h05;
                8'ha8: gf_inv_lut = 8'hce; 8'ha9: gf_inv_lut = 8'h3b; 8'haa: gf_inv_lut = 8'h0d; 8'hab: gf_inv_lut = 8'h3c;
                8'hac: gf_inv_lut = 8'h9c; 8'had: gf_inv_lut = 8'h08; 8'hae: gf_inv_lut = 8'hbe; 8'haf: gf_inv_lut = 8'hb7;
                8'hb0: gf_inv_lut = 8'h87; 8'hb1: gf_inv_lut = 8'he5; 8'hb2: gf_inv_lut = 8'hee; 8'hb3: gf_inv_lut = 8'h6b;
                8'hb4: gf_inv_lut = 8'heb; 8'hb5: gf_inv_lut = 8'hf2; 8'hb6: gf_inv_lut = 8'hbf; 8'hb7: gf_inv_lut = 8'haf;
                8'hb8: gf_inv_lut = 8'hc5; 8'hb9: gf_inv_lut = 8'h64; 8'hba: gf_inv_lut = 8'h07; 8'hbb: gf_inv_lut = 8'h7b;
                8'hbc: gf_inv_lut = 8'h95; 8'hbd: gf_inv_lut = 8'h9a; 8'hbe: gf_inv_lut = 8'hae; 8'hbf: gf_inv_lut = 8'hb6;
                8'hc0: gf_inv_lut = 8'h12; 8'hc1: gf_inv_lut = 8'h59; 8'hc2: gf_inv_lut = 8'ha5; 8'hc3: gf_inv_lut = 8'h35;
                8'hc4: gf_inv_lut = 8'h65; 8'hc5: gf_inv_lut = 8'hb8; 8'hc6: gf_inv_lut = 8'ha3; 8'hc7: gf_inv_lut = 8'h9e;
                8'hc8: gf_inv_lut = 8'hd2; 8'hc9: gf_inv_lut = 8'hf7; 8'hca: gf_inv_lut = 8'h62; 8'hcb: gf_inv_lut = 8'h5a;
                8'hcc: gf_inv_lut = 8'h85; 8'hcd: gf_inv_lut = 8'h7d; 8'hce: gf_inv_lut = 8'ha8; 8'hcf: gf_inv_lut = 8'h3a;
                8'hd0: gf_inv_lut = 8'h29; 8'hd1: gf_inv_lut = 8'h71; 8'hd2: gf_inv_lut = 8'hc8; 8'hd3: gf_inv_lut = 8'hf6;
                8'hd4: gf_inv_lut = 8'hf9; 8'hd5: gf_inv_lut = 8'h43; 8'hd6: gf_inv_lut = 8'hd7; 8'hd7: gf_inv_lut = 8'hd6;
                8'hd8: gf_inv_lut = 8'h10; 8'hd9: gf_inv_lut = 8'h73; 8'hda: gf_inv_lut = 8'h76; 8'hdb: gf_inv_lut = 8'h78;
                8'hdc: gf_inv_lut = 8'h99; 8'hdd: gf_inv_lut = 8'h0a; 8'hde: gf_inv_lut = 8'h19; 8'hdf: gf_inv_lut = 8'h91;
                8'he0: gf_inv_lut = 8'h14; 8'he1: gf_inv_lut = 8'h3f; 8'he2: gf_inv_lut = 8'he6; 8'he3: gf_inv_lut = 8'hf0;
                8'he4: gf_inv_lut = 8'h86; 8'he5: gf_inv_lut = 8'hb1; 8'he6: gf_inv_lut = 8'he2; 8'he7: gf_inv_lut = 8'hf1;
                8'he8: gf_inv_lut = 8'hfa; 8'he9: gf_inv_lut = 8'h74; 8'hea: gf_inv_lut = 8'hf3; 8'heb: gf_inv_lut = 8'hb4;
                8'hec: gf_inv_lut = 8'h6d; 8'hed: gf_inv_lut = 8'h21; 8'hee: gf_inv_lut = 8'hb2; 8'hef: gf_inv_lut = 8'h6a;
                8'hf0: gf_inv_lut = 8'he3; 8'hf1: gf_inv_lut = 8'he7; 8'hf2: gf_inv_lut = 8'hb5; 8'hf3: gf_inv_lut = 8'hea;
                8'hf4: gf_inv_lut = 8'h03; 8'hf5: gf_inv_lut = 8'h8f; 8'hf6: gf_inv_lut = 8'hd3; 8'hf7: gf_inv_lut = 8'hc9;
                8'hf8: gf_inv_lut = 8'h42; 8'hf9: gf_inv_lut = 8'hd4; 8'hfa: gf_inv_lut = 8'he8; 8'hfb: gf_inv_lut = 8'h75;
                8'hfc: gf_inv_lut = 8'h7f; 8'hfd: gf_inv_lut = 8'hff; 8'hfe: gf_inv_lut = 8'h7e; 8'hff: gf_inv_lut = 8'hfd;
            endcase
        end
    endfunction

    // Alpha^j constants for j=0..15
    function [7:0] alpha_pow;
        input [3:0] j;
        begin
            case (j)
                4'd0:  alpha_pow = 8'h01; 4'd1:  alpha_pow = 8'h02;
                4'd2:  alpha_pow = 8'h04; 4'd3:  alpha_pow = 8'h08;
                4'd4:  alpha_pow = 8'h10; 4'd5:  alpha_pow = 8'h20;
                4'd6:  alpha_pow = 8'h40; 4'd7:  alpha_pow = 8'h80;
                4'd8:  alpha_pow = 8'h1d; 4'd9:  alpha_pow = 8'h3a;
                4'd10: alpha_pow = 8'h74; 4'd11: alpha_pow = 8'he8;
                4'd12: alpha_pow = 8'hcd; 4'd13: alpha_pow = 8'h87;
                4'd14: alpha_pow = 8'h13; default: alpha_pow = 8'h26;
            endcase
        end
    endfunction

    // Alpha^(52*i mod 255) for Chien search start at pos=0 (deg=203 -> xinv=alpha^52)
    function [7:0] alpha52_pow;
        input [3:0] i;
        begin
            case (i)
                4'd1: alpha52_pow = 8'h14; 4'd2: alpha52_pow = 8'h0d;
                4'd3: alpha52_pow = 8'he4; 4'd4: alpha52_pow = 8'h51;
                4'd5: alpha52_pow = 8'h20; 4'd6: alpha52_pow = 8'hba;
                4'd7: alpha52_pow = 8'hbd; default: alpha52_pow = 8'hd1;
            endcase
        end
    endfunction

    // DVB-T PRBS LFSR (1 + X^14 + X^15) initial 15-bit state at byte 0 of pkt sf=0..7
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

    // ------------------------------------------------------------------------
    // Ping-Pong 2 x 256 x 8 Codeword Memory (1 RAMB18E1 / Distributed RAM)
    // Port A: incoming codeword write; Port B: decoder read/modify/emit
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [7:0] cw_mem [0:511];

    reg        wr_bank;
    reg [7:0]  in_syn [0:15];

    // Latch completed codeword into decoder
    reg        dec_bank;
    reg [2:0]  dec_sf_idx;
    reg [7:0]  S [0:15];
    reg        job_pending;

    // Decoder FSM states
    localparam [3:0]
        ST_IDLE        = 4'd0,
        ST_BM_DISC     = 4'd1,
        ST_BM_INV      = 4'd2,
        ST_BM_UPD      = 4'd3,
        ST_CHIEN_INIT  = 4'd4,
        ST_CHIEN_SCAN  = 4'd5,
        ST_OMEGA       = 4'd6,
        ST_FORNEY_NUM  = 4'd7,
        ST_FORNEY_DEN  = 4'd8,
        ST_FORNEY_VAL  = 4'd9,
        ST_FORNEY_WR   = 4'd10,
        ST_VERIFY_RD   = 4'd11,
        ST_EMIT_RD     = 4'd12,
        ST_BAD_PKT     = 4'd13;

    reg [3:0]  st;
    reg [7:0]  C [0:16];
    reg [7:0]  B [0:16];
    reg [7:0]  T [0:16];
    reg [4:0]  bm_n;
    reg [4:0]  bm_i;
    reg [4:0]  bm_L;
    reg [4:0]  bm_m;
    reg [7:0]  bm_b;
    reg [7:0]  bm_d;
    reg [7:0]  bm_coef;

    // Chien search
    reg [7:0]  cterm [1:8];
    reg [7:0]  chien_pos;
    reg [7:0]  chien_xinv;
    reg [3:0]  n_err;
    reg [7:0]  err_pos  [0:7];
    reg [7:0]  err_xinv [0:7];

    // Omega + Forney
    reg [7:0]  Omega [0:15];
    reg [4:0]  om_i;
    reg [4:0]  om_j;
    reg [7:0]  om_acc;
    reg [3:0]  fk;
    reg [4:0]  fi;
    reg [7:0]  f_num;
    reg [7:0]  f_den;
    reg [7:0]  f_xp;
    reg [7:0]  f_xinv2;
    reg [7:0]  f_err_val;
    reg [1:0]  f_sub;
    reg [7:0]  f_mul_tmp;

    // Verification & Emit
    reg [7:0]  ver_syn [0:15];
    reg [7:0]  idx;
    reg        rd_pipe_v;
    reg [7:0]  rd_pipe_idx;
    reg [14:0] prbs_st;
    reg [7:0]  pack_b0, pack_b1, pack_b2;
    reg [4:0]  bad_streak;

    // Port B memory control (decoder reads/writes cw_mem[{dec_bank, b_addr}])
    reg        b_we;
    reg [7:0]  b_addr;
    reg [7:0]  b_wdata;
    reg [7:0]  b_rdata;

    // Single shared GF(2^8) inverse LUT (1 copy instead of 4!)
    reg [7:0]  inv_in;
    wire [7:0] inv_out = gf_inv_lut(inv_in);

    // Single shared variable GF(2^8) multiplier for BM / Chien init / Omega / Forney
    reg [7:0]  mul_a, mul_b;
    wire [7:0] mul_p = gf_mul(mul_a, mul_b);

    // Combinational mux for shared multiplier & inverse LUT operands
    wire [3:0] bm_s_idx   = bm_n[3:0] - bm_i[3:0];
    wire [3:0] om_s_idx   = om_i[3:0] - om_j[3:0];
    wire [3:0] bm_n_plus1 = bm_n[3:0] + 4'd1;

    always @(*) begin
        inv_in = 8'd1;
        mul_a  = 8'd0;
        mul_b  = 8'd0;
        case (st)
            ST_BM_DISC: begin
                mul_a = C[bm_i];
                mul_b = S[bm_s_idx];
            end
            ST_BM_INV: begin
                inv_in = bm_b;
                mul_a  = bm_d;
                mul_b  = inv_out;
            end
            ST_BM_UPD: begin
                mul_a = bm_coef;
                mul_b = B[bm_i - bm_m];
            end
            ST_CHIEN_INIT: begin
                mul_a = C[bm_i];
                mul_b = alpha52_pow(bm_i[3:0]);
            end
            ST_OMEGA: begin
                mul_a = C[om_j];
                mul_b = S[om_s_idx];
            end
            ST_FORNEY_NUM: begin
                if (f_sub == 2'd0) begin
                    mul_a = Omega[fi[3:0]];
                    mul_b = f_xp;
                end else begin
                    mul_a = f_xp;
                    mul_b = err_xinv[fk[2:0]];
                end
            end
            ST_FORNEY_DEN: begin
                if (f_sub == 2'd0) begin
                    // Compute xinv^2
                    mul_a = err_xinv[fk[2:0]];
                    mul_b = err_xinv[fk[2:0]];
                end else if (f_sub == 2'd1) begin
                    mul_a = C[fi];
                    mul_b = f_xp;
                end else begin
                    mul_a = f_xp;
                    mul_b = f_xinv2;
                end
            end
            ST_FORNEY_VAL: begin
                if (f_sub == 2'd0) begin
                    inv_in = f_den;
                    mul_a  = f_num;
                    mul_b  = inv_out;
                end else begin
                    inv_in = err_xinv[fk[2:0]];
                    mul_a  = inv_out;
                    mul_b  = f_mul_tmp;
                end
            end
            default: ;
        endcase
    end

    // Combinational Port B BRAM address/write control
    // Note: in ST_FORNEY_WR, defer write 1 cycle if in_valid == 1 so cw_mem needs
    // ONLY 1 write port + 1 read port (clean Simple Dual-Port RAMB18E1 inference!)
    always @(*) begin
        b_we    = 1'b0;
        b_addr  = 8'd0;
        b_wdata = 8'd0;
        case (st)
            ST_FORNEY_VAL: begin
                // Pre-read cw_mem[err_pos[fk]] when f_sub == 1
                b_addr = err_pos[fk[2:0]];
            end
            ST_FORNEY_WR: begin
                b_we    = !in_valid;
                b_addr  = err_pos[fk[2:0]];
                b_wdata = b_rdata ^ f_err_val;
            end
            ST_VERIFY_RD: begin
                b_addr = idx;
            end
            ST_EMIT_RD: begin
                b_addr = idx;
            end
            default: ;
        endcase
    end

    wire       cw_wr_en   = rst_n && !flush && (in_valid || b_we);
    wire [8:0] cw_wr_addr = in_valid ? {wr_bank, in_pos} : {dec_bank, b_addr};
    wire [7:0] cw_wr_data = in_valid ? in_byte : b_wdata;
    wire       cw_rd_en   = (st == ST_FORNEY_VAL) || (st == ST_VERIFY_RD) || (st == ST_EMIT_RD);

    // Reset-free Simple Dual-Port BRAM (1 write port + 1 read port -> 1x RAMB18E1)
    always @(posedge clk) begin
        if (cw_wr_en) begin
            cw_mem[cw_wr_addr] <= cw_wr_data;
        end
        if (cw_rd_en) begin
            b_rdata <= cw_mem[{dec_bank, b_addr}];
        end
    end

    // On-the-fly incoming syndrome helper (16 constant GF muls -> ~90 LUTs)
    wire [7:0] in_syn_next [0:15];
    genvar gs;
    generate
        for (gs = 0; gs < 16; gs = gs + 1) begin : gen_insyn
            wire [7:0] prev_s = (in_pos == 8'd0) ? 8'd0 : in_syn[gs];
            assign in_syn_next[gs] = gf_mul(prev_s, alpha_pow(gs[3:0])) ^ in_byte;
        end
    endgenerate

    // Post-correction verification syndrome helper
    wire [7:0] ver_syn_next [0:15];
    generate
        for (gs = 0; gs < 16; gs = gs + 1) begin : gen_versyn
            wire [7:0] prev_v = (rd_pipe_idx == 8'd0) ? 8'd0 : ver_syn[gs];
            assign ver_syn_next[gs] = gf_mul(prev_v, alpha_pow(gs[3:0])) ^ b_rdata;
        end
    endgenerate

    wire [7:0] syn_or_in = in_syn_next[0]  | in_syn_next[1]  | in_syn_next[2]  | in_syn_next[3]  |
                           in_syn_next[4]  | in_syn_next[5]  | in_syn_next[6]  | in_syn_next[7]  |
                           in_syn_next[8]  | in_syn_next[9]  | in_syn_next[10] | in_syn_next[11] |
                           in_syn_next[12] | in_syn_next[13] | in_syn_next[14] | in_syn_next[15];

    wire [7:0] ver_syn_or = ver_syn_next[0]  | ver_syn_next[1]  | ver_syn_next[2]  | ver_syn_next[3]  |
                            ver_syn_next[4]  | ver_syn_next[5]  | ver_syn_next[6]  | ver_syn_next[7]  |
                            ver_syn_next[8]  | ver_syn_next[9]  | ver_syn_next[10] | ver_syn_next[11] |
                            ver_syn_next[12] | ver_syn_next[13] | ver_syn_next[14] | ver_syn_next[15];

    wire [7:0] chien_sum = C[0] ^ cterm[1] ^ cterm[2] ^ cterm[3] ^ cterm[4] ^
                           cterm[5] ^ cterm[6] ^ cterm[7] ^ cterm[8];

    // Combinational Chien next-step constant GF multiplies (avoids BLKSEQ in seq block)
    wire [7:0] cterm_next1     = gf_mul(cterm[1], 8'h02);
    wire [7:0] cterm_next2     = gf_mul(cterm[2], 8'h04);
    wire [7:0] cterm_next3     = gf_mul(cterm[3], 8'h08);
    wire [7:0] cterm_next4     = gf_mul(cterm[4], 8'h10);
    wire [7:0] cterm_next5     = gf_mul(cterm[5], 8'h20);
    wire [7:0] cterm_next6     = gf_mul(cterm[6], 8'h40);
    wire [7:0] cterm_next7     = gf_mul(cterm[7], 8'h80);
    wire [7:0] cterm_next8     = gf_mul(cterm[8], 8'h1d);
    wire [7:0] chien_xinv_next = gf_mul(chien_xinv, 8'h02);

    // PRBS combinational step for current emitted byte
    wire [22:0] prbs_res = prbs_step8(prbs_st);
    wire [7:0]  raw_emit_byte = (rd_pipe_idx == 8'd0 && dec_sf_idx == 3'd0) ? 8'h47 : b_rdata;
    wire [7:0]  prbs_mask     = (rd_pipe_idx == 8'd0) ? 8'h00 : prbs_res[7:0];
    wire [7:0]  ts_byte       = raw_emit_byte ^ prbs_mask;

    // Pending codeword handoff latches (in case a new codeword completes just before IDLE)
    reg        pend_syn_nz;
    reg        pend_bank;
    reg [2:0]  pend_sf_idx;
    reg [7:0]  pend_S [0:15];

    integer k;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            wr_bank     <= 1'b0;
            for (k = 0; k < 16; k = k + 1) begin
                in_syn[k]  <= 8'd0;
                S[k]       <= 8'd0;
                pend_S[k]  <= 8'd0;
                Omega[k]   <= 8'd0;
                ver_syn[k] <= 8'd0;
            end
            for (k = 0; k <= 16; k = k + 1) begin
                C[k] <= 8'd0;
                B[k] <= 8'd0;
                T[k] <= 8'd0;
            end
            for (k = 1; k <= 8; k = k + 1) cterm[k] <= 8'd0;
            for (k = 0; k < 8; k = k + 1) begin
                err_pos[k]  <= 8'd0;
                err_xinv[k] <= 8'd0;
            end
            dec_bank     <= 1'b0;
            dec_sf_idx   <= 3'd0;
            job_pending  <= 1'b0;
            pend_syn_nz  <= 1'b0;
            pend_bank    <= 1'b0;
            pend_sf_idx  <= 3'd0;
            st           <= ST_IDLE;
            bm_n         <= 5'd0;
            bm_i         <= 5'd0;
            bm_L         <= 5'd0;
            bm_m         <= 5'd1;
            bm_b         <= 8'd1;
            bm_d         <= 8'd0;
            bm_coef      <= 8'd0;
            chien_pos    <= 8'd0;
            chien_xinv   <= 8'h14;
            n_err        <= 4'd0;
            om_i         <= 5'd0;
            om_j         <= 5'd0;
            om_acc       <= 8'd0;
            fk           <= 4'd0;
            fi           <= 5'd0;
            f_num        <= 8'd0;
            f_den        <= 8'd0;
            f_xp         <= 8'd0;
            f_xinv2      <= 8'd0;
            f_err_val    <= 8'd0;
            f_sub        <= 2'd0;
            f_mul_tmp    <= 8'd0;
            idx          <= 8'd0;
            rd_pipe_v    <= 1'b0;
            rd_pipe_idx  <= 8'd0;
            prbs_st      <= 15'h00a9;
            pack_b0      <= 8'd0;
            pack_b1      <= 8'd0;
            pack_b2      <= 8'd0;
            bad_streak   <= 5'd0;
            rs_lost_sync <= 1'b0;
            out_valid    <= 1'b0;
            out_i        <= 16'd0;
            out_q        <= 16'd0;
            if (!rst_n) begin
                ok_pkts  <= 32'd0;
                bad_pkts <= 32'd0;
                rs_fixes <= 32'd0;
            end
        end else begin
            rs_lost_sync <= 1'b0;
            out_valid    <= 1'b0;

            // ----------------------------------------------------------------
            // Incoming Codeword Capture & On-the-Fly 16-Root Syndrome Engine
            // ----------------------------------------------------------------
            if (in_valid) begin
                for (k = 0; k < 16; k = k + 1) begin
                    in_syn[k] <= in_syn_next[k];
                end
                if (in_pos == 8'd203) begin
                    wr_bank     <= ~wr_bank;
                    job_pending <= 1'b1;
                    pend_bank   <= wr_bank;
                    pend_sf_idx <= in_sf_idx;
                    pend_syn_nz <= (syn_or_in != 8'd0);
                    for (k = 0; k < 16; k = k + 1) begin
                        pend_S[k] <= in_syn_next[k];
                    end
                end
            end

            // ----------------------------------------------------------------
            // Serialized RS(204,188) + PRBS + 32-bit TS Packer FSM
            // ----------------------------------------------------------------
            case (st)
                ST_IDLE: begin
                    rd_pipe_v <= 1'b0;
                    if (job_pending) begin
                        job_pending <= 1'b0;
                        dec_bank    <= pend_bank;
                        dec_sf_idx  <= pend_sf_idx;
                        for (k = 0; k < 16; k = k + 1) S[k] <= pend_S[k];

                        if (!pend_syn_nz) begin
                            // 0-error fast path: skip straight to PRBS + 32-bit emit!
                            n_err     <= 4'd0;
                            idx       <= 8'd0;
                            rd_pipe_v <= 1'b0;
                            prbs_st   <= prbs_sf_seed(pend_sf_idx);
                            st        <= ST_EMIT_RD;
                        end else begin
                            // Initialize Berlekamp-Massey
                            C[0] <= 8'd1; B[0] <= 8'd1;
                            for (k = 1; k <= 16; k = k + 1) begin
                                C[k] <= 8'd0;
                                B[k] <= 8'd0;
                            end
                            bm_n <= 5'd0;
                            bm_L <= 5'd0;
                            bm_m <= 5'd1;
                            bm_b <= 8'd1;
                            bm_d <= pend_S[0];
                            bm_i <= 5'd1;
                            st   <= ST_BM_DISC;
                        end
                    end
                end

                // BM Step 1: Compute discrepancy d = S[n] ^ sum_{i=1..L} C[i]*S[n-i]
                ST_BM_DISC: begin
                    if (bm_i <= bm_L) begin
                        bm_d <= bm_d ^ mul_p;
                        bm_i <= bm_i + 5'd1;
                    end else begin
                        if (bm_d == 8'd0) begin
                            bm_m <= bm_m + 5'd1;
                            if (bm_n == 5'd15) begin
                                if (bm_L > 5'd8 || bm_L == 5'd0) begin
                                    st <= ST_BAD_PKT;
                                end else begin
                                    bm_i <= 5'd1;
                                    st   <= ST_CHIEN_INIT;
                                end
                            end else begin
                                bm_n <= bm_n + 5'd1;
                                bm_d <= S[bm_n_plus1];
                                bm_i <= 5'd1;
                            end
                        end else begin
                            for (k = 0; k <= 16; k = k + 1) T[k] <= C[k];
                            st <= ST_BM_INV;
                        end
                    end
                end

                // BM Step 2: Compute coef = d * inv(b)
                ST_BM_INV: begin
                    bm_coef  <= mul_p;
                    bm_i     <= bm_m;
                    st       <= ST_BM_UPD;
                end

                // BM Step 3: C[i] ^= coef * B[i - m] for i = m..16
                ST_BM_UPD: begin
                    C[bm_i] <= C[bm_i] ^ mul_p;
                    if (bm_i == 5'd16) begin
                        // Decide whether to update L, B, b, m
                        if ({bm_L, 1'b0} <= {1'b0, bm_n}) begin
                            bm_L <= bm_n + 5'd1 - bm_L;
                            for (k = 0; k <= 16; k = k + 1) B[k] <= T[k];
                            bm_b <= bm_d;
                            bm_m <= 5'd1;
                        end else begin
                            bm_m <= bm_m + 5'd1;
                        end

                        if (bm_n == 5'd15) begin
                            // Check final L (compute next L inline)
                            if (({bm_L, 1'b0} <= {1'b0, bm_n}) ? ((bm_n + 5'd1 - bm_L) > 5'd8) : (bm_L > 5'd8)) begin
                                st <= ST_BAD_PKT;
                            end else begin
                                bm_i <= 5'd1;
                                st   <= ST_CHIEN_INIT;
                            end
                        end else begin
                            bm_n <= bm_n + 5'd1;
                            bm_d <= S[bm_n_plus1];
                            bm_i <= 5'd1;
                            st   <= ST_BM_DISC;
                        end
                    end else begin
                        bm_i <= bm_i + 5'd1;
                    end
                end

                // Chien Init: cterm[i] = C[i] * alpha^(52*i mod 255) for i = 1..8 (8 clocks)
                ST_CHIEN_INIT: begin
                    cterm[bm_i[3:0]] <= (bm_i <= bm_L) ? mul_p : 8'd0;
                    if (bm_i == 5'd8) begin
                        chien_pos  <= 8'd0;
                        chien_xinv <= 8'h14; // alpha^52 (deg = 203 -> 255 - 203 = 52)
                        n_err      <= 4'd0;
                        st         <= ST_CHIEN_SCAN;
                    end else begin
                        bm_i <= bm_i + 5'd1;
                    end
                end

                // Chien Scan: 1 codeword position per clock (204 clocks total)
                ST_CHIEN_SCAN: begin
                    if (chien_sum == 8'd0) begin
                        if (n_err < 4'd8) begin
                            err_pos[n_err[2:0]]  <= chien_pos;
                            err_xinv[n_err[2:0]] <= chien_xinv;
                            n_err                <= n_err + 4'd1;
                        end else begin
                            n_err <= 4'd9; // Overflow marker
                        end
                    end

                    // Advance cterm[i] *= alpha^i and chien_xinv *= alpha^1
                    cterm[1]   <= cterm_next1;
                    cterm[2]   <= cterm_next2;
                    cterm[3]   <= cterm_next3;
                    cterm[4]   <= cterm_next4;
                    cterm[5]   <= cterm_next5;
                    cterm[6]   <= cterm_next6;
                    cterm[7]   <= cterm_next7;
                    cterm[8]   <= cterm_next8;
                    chien_xinv <= chien_xinv_next;

                    if (chien_pos == 8'd203) begin
                        // Check root count == L (including any hit on pos 203)
                        if (((chien_sum == 8'd0) ? (n_err + 4'd1) : n_err) != bm_L[3:0]) begin
                            st <= ST_BAD_PKT;
                        end else begin
                            om_i   <= 5'd0;
                            om_j   <= 5'd0;
                            om_acc <= 8'd0;
                            st     <= ST_OMEGA;
                        end
                    end else begin
                        chien_pos <= chien_pos + 8'd1;
                    end
                end

                // Omega[i] = sum_{j=0..min(i,L)} C[j] * S[i - j] for i = 0..15
                ST_OMEGA: begin
                    if (om_j == om_i || om_j == bm_L) begin
                        Omega[om_i[3:0]] <= om_acc ^ mul_p;
                        if (om_i == 5'd15) begin
                            fk    <= 4'd0;
                            fi    <= 5'd0;
                            f_num <= 8'd0;
                            f_xp  <= 8'd1;
                            f_sub <= 2'd0;
                            st    <= ST_FORNEY_NUM;
                        end else begin
                            om_i   <= om_i + 5'd1;
                            om_j   <= 5'd0;
                            om_acc <= 8'd0;
                        end
                    end else begin
                        om_acc <= om_acc ^ mul_p;
                        om_j   <= om_j + 5'd1;
                    end
                end

                // Forney Numerator: num = sum_{i=0..15} Omega[i] * xinv^i
                ST_FORNEY_NUM: begin
                    if (f_sub == 2'd0) begin
                        f_num <= f_num ^ mul_p;
                        f_sub <= 2'd1;
                    end else begin
                        f_xp  <= mul_p;
                        f_sub <= 2'd0;
                        if (fi == 5'd15) begin
                            f_den <= 8'd0;
                            f_xp  <= 8'd1;
                            fi    <= 5'd1;
                            st    <= ST_FORNEY_DEN;
                        end else begin
                            fi <= fi + 5'd1;
                        end
                    end
                end

                // Forney Denominator: den = sum_{i=1,3,5,7 <= L} C[i] * (xinv^2)^((i-1)/2)
                ST_FORNEY_DEN: begin
                    if (f_sub == 2'd0) begin
                        f_xinv2 <= mul_p;
                        f_sub   <= 2'd1;
                    end else if (f_sub == 2'd1) begin
                        if (fi <= bm_L) begin
                            f_den <= f_den ^ mul_p;
                            f_sub <= 2'd2;
                        end else begin
                            if (f_den == 8'd0) begin
                                st <= ST_BAD_PKT;
                            end else begin
                                f_sub <= 2'd0;
                                st    <= ST_FORNEY_VAL;
                            end
                        end
                    end else begin
                        f_xp <= mul_p;
                        if (fi + 5'd2 > bm_L) begin
                            if (f_den == 8'd0) begin
                                st <= ST_BAD_PKT;
                            end else begin
                                f_sub <= 2'd0;
                                st    <= ST_FORNEY_VAL;
                            end
                        end else begin
                            fi    <= fi + 5'd2;
                            f_sub <= 2'd1;
                        end
                    end
                end

                // Forney Error Value: err_val = inv(xinv) * (num * inv(den))
                // On f_sub == 1, Port B also reads cw_mem[err_pos[fk]] for XOR in ST_FORNEY_WR
                ST_FORNEY_VAL: begin
                    if (f_sub == 2'd0) begin
                        f_mul_tmp <= mul_p;
                        f_sub     <= 2'd1;
                    end else begin
                        f_err_val <= mul_p;
                        st        <= ST_FORNEY_WR;
                    end
                end

                // Apply XOR error correction to cw_mem[{dec_bank, err_pos[fk]}]
                // Wait 1 cycle if in_valid == 1 (incoming byte has write-port priority)
                ST_FORNEY_WR: begin
                    if (!in_valid) begin
                        if (fk + 4'd1 >= n_err) begin
                            idx       <= 8'd0;
                            rd_pipe_v <= 1'b0;
                            st        <= ST_VERIFY_RD;
                        end else begin
                            fk    <= fk + 4'd1;
                            fi    <= 5'd0;
                            f_num <= 8'd0;
                            f_xp  <= 8'd1;
                            f_sub <= 2'd0;
                            st    <= ST_FORNEY_NUM;
                        end
                    end
                end

                // Post-Correction 16-Root Syndrome Verification (204 clocks)
                ST_VERIFY_RD: begin
                    if (idx < 8'd204) begin
                        rd_pipe_v   <= 1'b1;
                        rd_pipe_idx <= idx;
                        idx         <= idx + 8'd1;
                    end else begin
                        rd_pipe_v <= 1'b0;
                    end

                    if (rd_pipe_v) begin
                        for (k = 0; k < 16; k = k + 1) begin
                            ver_syn[k] <= ver_syn_next[k];
                        end
                        if (rd_pipe_idx == 8'd203) begin
                            if (ver_syn_or != 8'd0) begin
                                st <= ST_BAD_PKT;
                            end else begin
                                idx       <= 8'd0;
                                rd_pipe_v <= 1'b0;
                                prbs_st   <= prbs_sf_seed(dec_sf_idx);
                                st        <= ST_EMIT_RD;
                            end
                        end
                    end
                end

                // PRBS Descramble & Pack 188 Bytes -> 47 x 32-bit DMA Words
                ST_EMIT_RD: begin
                    if (idx < 8'd188) begin
                        rd_pipe_v   <= 1'b1;
                        rd_pipe_idx <= idx;
                        idx         <= idx + 8'd1;
                    end else begin
                        rd_pipe_v <= 1'b0;
                    end

                    if (rd_pipe_v) begin
                        // Advance PRBS LFSR on every byte EXCEPT (sf_idx==0 && byte==0)
                        if (!(dec_sf_idx == 3'd0 && rd_pipe_idx == 8'd0)) begin
                            prbs_st <= prbs_res[22:8];
                        end

                        case (rd_pipe_idx[1:0])
                            2'd0: pack_b0 <= ts_byte;
                            2'd1: pack_b1 <= ts_byte;
                            2'd2: pack_b2 <= ts_byte;
                            2'd3: begin
                                out_valid <= 1'b1;
                                out_i     <= {pack_b1, pack_b0};
                                out_q     <= {ts_byte, pack_b2};
                            end
                        endcase

                        if (rd_pipe_idx == 8'd187) begin
                            ok_pkts    <= ok_pkts + 32'd1;
                            rs_fixes   <= rs_fixes + {28'd0, n_err};
                            bad_streak <= 5'd0;
                            st         <= ST_IDLE;
                        end
                    end
                end

                ST_BAD_PKT: begin
                    bad_pkts <= bad_pkts + 32'd1;
                    if (bad_streak >= 5'd15) begin
                        bad_streak   <= 5'd0;
                        rs_lost_sync <= 1'b1;
                    end else begin
                        bad_streak <= bad_streak + 5'd1;
                    end
                    st <= ST_IDLE;
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
