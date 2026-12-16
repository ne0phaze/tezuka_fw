`timescale 1ns/1ps
// ============================================================================
// ETSI EN 302 755 Hardware DVB-T2 2K Frame Builder (TI + L1 + FI + Pilots + P1)
// ============================================================================
// Consumes 8-bit cell-interleaved QAM indices from dvbt2_tx_fec.v into a
// ping-pong 2 x 32,768 x 8-bit Time-Interleaver BRAM (16 BRAM36s total, holding
// up to 32,768 PLP cells/T2 frame = 4 QPSK / 8 16QAM / 12 64QAM / 16 256QAM
// Short FECFRAMEs at 99% cell fill!) and emits exact 0x5432-framed 32-bit
// packed Q12 IQ words directly into dvbt_tx_core.v (2K IFFT + GI + 3x FIR):
//   - 0x54320001 + 2048 exact 2K T2_SISO P1 preamble IQ words (from ROM)
//   - 0x54320002 | (gi_code << 4) + 1705 natural-order IQ carriers per symbol
//     (8 P2 symbols w/ AXI-loaded L1-pre+L1-post + L_data Data/FC symbols)
//
// Zero DSPs, ~19 BRAM36s, ~1.3k LUTs, bit-exact match to sw/dvbt2_tx.h!
// ============================================================================
module dvbt2_tx_frame #(
    parameter integer EMIT_P1_DATA = 1   // 1 = emit 0x5432_0001 + 2048 P1 words; 0 = emit 0x5432_0003 ROM trigger (-2 BRAM36)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,

    // Active DVB-T2 frame parameters (latched on enable)
    input  wire [1:0]  cfg_mod,       // 0=QPSK, 1=16QAM, 2=64QAM, 3=256QAM
    input  wire [2:0]  cfg_gi_code,   // 0=1/32, 1=1/16, 2=1/8, 3=1/4, 4=1/128, 5=19/256, 6=19/128
    input  wire [2:0]  cfg_pp,        // 1..7 (PP1..PP7)
    input  wire [7:0]  cfg_l_data,    // Data symbols per T2 frame (including FC if has_fc)
    input  wire [7:0]  cfg_n_fec,     // Short FECFRAME blocks per T2 frame (n_fec * n_cells <= 32768)

    // AXI-loaded compact L1-pre/post RAM (2 frames x 8 P2 syms x 324 cells = 5,184 x 2-bit)
    // Address = frame_idx (0 or 1) * 2592 + sym (0..7) * 324 + c (0..323):
    //   c = 0..229 : L1-pre BPSK bit in data[0] (0 -> +12000, 1 -> -12000)
    //   c = 230..323: L1-post QPSK 2-bit index in data[1:0]
    input  wire        l1_wr_en,
    input  wire [12:0] l1_wr_addr,
    input  wire [1:0]  l1_wr_data,

    // Input cell-interleaved 8-bit QAM indices from dvbt2_tx_fec
    input  wire [7:0]  fec_sym_bits,
    input  wire [12:0] fec_cell_idx,
    input  wire [7:0]  fec_idx,
    input  wire        fec_valid,
    input  wire        fec_last,
    output wire        fec_ready,
    output wire        ti_bank_ready,

    // Output 0x5432-framed 32-bit IQ stream -> async FIFO -> dvbt_tx_core
    output reg  [31:0] out_word,
    output reg         out_valid,
    input  wire        out_ready,

    output reg  [31:0] frames_emitted
);

/* verilator lint_off UNUSEDPARAM */
`include "dvbt2_tx_tables.vh"
/* verilator lint_on UNUSEDPARAM */
`include "dvbt2_frame_tables.vh"

// ============================================================================
// On-Chip BRAMs:
//   1. ti_ram     : 65536 x 8-bit ping-pong TI buffer (2 banks x 32,768 = 16 BRAM36)
//   2. p1_rom     : 2048  x 32-bit P1 preamble ROM    (2 BRAM36)
//   3. l1_ram     : 8192  x 2-bit  AXI-loaded L1 RAM  (0.5 BRAM36)
//   4. sym_ti_buf : 2048  x 9-bit  per-symbol pre-FI  (0.5 BRAM36)
//   5. sym_fi_buf : 2048  x 9-bit  per-symbol post-FI (0.5 BRAM36)
// ============================================================================
(* ram_style = "block" *) reg [7:0]  ti_ram     [0:65535];
(* ram_style = "block" *) reg [1:0]  l1_ram     [0:8191];
(* ram_style = "block" *) reg [8:0]  sym_ti_buf [0:2047];
(* ram_style = "block" *) reg [8:0]  sym_fi_buf [0:2047];

// Ping-pong bank management
reg        wr_bank;
reg        rd_bank;
reg [1:0]  bank_full;     // bank_full[b] = 1 when bank b holds a completed T2 frame

// Per-mod cell counts
reg [12:0] n_cells_fec;   // 8100, 4050, 2700, 2025
reg [10:0] nrows_ti;      // n_cells_fec / 5 = 1620, 810, 540, 405
always @(*) begin
    case (cfg_mod)
        2'd0:    begin n_cells_fec = 13'd8100; nrows_ti = 11'd1620; end
        2'd1:    begin n_cells_fec = 13'd4050; nrows_ti = 11'd810;  end
        2'd2:    begin n_cells_fec = 13'd2700; nrows_ti = 11'd540;  end
        default: begin n_cells_fec = 13'd2025; nrows_ti = 11'd405;  end
    endcase
end

// Pilot pattern info decode
reg [4:0]  pp_dx;
reg [2:0]  pp_dy;
reg [10:0] pp_c_data;
reg [10:0] pp_c_fc;
reg        pp_has_fc;
reg signed [15:0] amp_sp;
always @(*) begin
    case (cfg_pp)
        3'd1:    begin pp_dx = 5'd3;  pp_dy = 3'd4; pp_c_data = 11'd1522; pp_c_fc = 11'd1136; pp_has_fc = 1'b1; amp_sp = 16'sd16000; end
        3'd2:    begin pp_dx = 5'd6;  pp_dy = 3'd2; pp_c_data = 11'd1532; pp_c_fc = 11'd1420; pp_has_fc = 1'b1; amp_sp = 16'sd16000; end
        3'd3:    begin pp_dx = 5'd6;  pp_dy = 3'd4; pp_c_data = 11'd1596; pp_c_fc = 11'd1420; pp_has_fc = 1'b1; amp_sp = 16'sd21000; end
        3'd4:    begin pp_dx = 5'd12; pp_dy = 3'd2; pp_c_data = 11'd1602; pp_c_fc = 11'd1562; pp_has_fc = 1'b1; amp_sp = 16'sd21000; end
        3'd5:    begin pp_dx = 5'd12; pp_dy = 3'd4; pp_c_data = 11'd1632; pp_c_fc = 11'd1562; pp_has_fc = 1'b1; amp_sp = 16'sd21000; end
        3'd6:    begin pp_dx = 5'd24; pp_dy = 3'd2; pp_c_data = 11'd1668; pp_c_fc = 11'd1668; pp_has_fc = 1'b0; amp_sp = 16'sd28000; end
        default: begin pp_dx = 5'd24; pp_dy = 3'd4; pp_c_data = 11'd1646; pp_c_fc = 11'd1632; pp_has_fc = 1'b1; amp_sp = 16'sd28000; end
    endcase
end
localparam signed [15:0] AMP_P2 = 16'sd13363; // round(1.11355287 * 12000)
localparam signed [15:0] AMP_CP = 16'sd16000; // (4/3) * 12000
localparam signed [15:0] AMP_L1_BPSK = 16'sd12000;

// ============================================================================
// Write Side: dvbt2_tx_fec -> ti_ram[wr_bank]
// ============================================================================
assign ti_bank_ready = !bank_full[wr_bank];
assign fec_ready     = enable && !bank_full[wr_bank];

wire [15:0] fec_base_mul = ({8'd0, fec_idx} * {3'd0, n_cells_fec});
/* verilator lint_off UNUSEDSIGNAL */
wire [15:0] ti_wr_off    = fec_base_mul + {3'd0, fec_cell_idx};
/* verilator lint_on UNUSEDSIGNAL */
wire        ti_we        = enable && fec_valid && fec_ready;
wire [15:0] ti_waddr     = {wr_bank, ti_wr_off[14:0]};

// ============================================================================
// Read Side: ti_ram[rd_bank] -> sym_ti_buf -> H0/H1 FI -> sym_fi_buf -> 0x5432
// ============================================================================
localparam [2:0]
    RD_IDLE      = 3'd0,
    RD_P1_HDR    = 3'd1,
    RD_P1_DATA   = 3'd2,
    RD_SYM_FILL  = 3'd3,
    RD_SYM_FI    = 3'd4,
    RD_SYM_HDR   = 3'd5,
    RD_SYM_EMIT  = 3'd6;

reg [2:0]  rd_state;
reg        frame_idx;      // 0 or 1 (matches num_t2_frames = 2 in L1-pre)
reg [8:0]  sym_s;          // 0 .. 8 + cfg_l_data - 1
reg [8:0]  total_syms;     // 8 + cfg_l_data
reg  [10:0] p1_idx;
reg         p1_pipe_v;
wire [31:0] p1_rdata;
generate
    if (EMIT_P1_DATA != 0) begin : gen_tx_p1_rom
        (* rom_style = "block" *) reg [31:0] p1_rom [0:2047];
        `include "dvbt2_p1_rom_init.vh"
        reg [31:0] p1_rdata_r;
        always @(posedge clk) p1_rdata_r <= p1_rom[p1_idx];
        assign p1_rdata = p1_rdata_r;
    end else begin : gen_tx_no_p1_rom
        assign p1_rdata = 32'd0;
    end
endgenerate

// TI incremental cursor across rd_bank
reg [10:0] ti_r;           // 0 .. nrows_ti - 1
reg [7:0]  ti_f;           // 0 .. cfg_n_fec - 1
reg [2:0]  ti_c5;          // 0 .. 4
reg [15:0] plp_pos;        // 0 .. tot_ti
reg [15:0] tot_ti;         // cfg_n_fec * n_cells_fec

// Per-symbol fill state
reg [10:0] fill_idx;       // 0 .. c_act - 1
reg [10:0] c_act;
reg        fill_pipe_v;
reg [10:0] fill_pipe_idx;
reg [1:0]  fill_pipe_kind; // 0=PLP, 1=L1-pre, 2=L1-post, 3=ZERO
reg [12:0] l1_sym_base;    // frame_idx * 2592 + sym_s * 324

// FI state (2048-step H0/H1 LFSR)
reg [11:0] fi_i;           // 0 .. 2048
reg [9:0]  fi_r;
reg [10:0] fi_dp;          // 0 .. c_act - 1
reg        fi_pipe_v;
reg [10:0] fi_pipe_dp;

// Carrier emit state
reg [10:0] emit_k;         // 0 .. 1704
reg [10:0] emit_dp;
reg [10:0] sp_next_k;      // next scattered pilot carrier index (division-free!)
reg [6:0]  sp_stride;      // dx*dy for Data, dx for FC
reg [1:0]  p2_mod3;        // k % 3 incremental counter for P2
reg        emit_pipe_v;
reg [10:0] emit_pipe_k;
reg [2:0]  emit_pipe_role;

// BRAM read/write signals
reg  [15:0] ti_raddr;
reg  [7:0]  ti_rdata;
reg  [12:0] l1_raddr;
reg  [1:0]  l1_rdata;
reg         sti_we;
reg  [10:0] sti_waddr;
reg  [8:0]  sti_wdata;
reg  [10:0] sti_raddr;
reg  [8:0]  sti_rdata;
reg         sfi_we;
reg  [10:0] sfi_waddr;
reg  [8:0]  sfi_wdata;
reg  [10:0] sfi_raddr;
reg  [8:0]  sfi_rdata;

always @(posedge clk) begin
    if (ti_we) ti_ram[ti_waddr] <= fec_sym_bits;
    ti_rdata <= ti_ram[ti_raddr];
end

always @(posedge clk) begin
    if (l1_wr_en) l1_ram[l1_wr_addr] <= l1_wr_data;
    l1_rdata <= l1_ram[l1_raddr];
end

always @(posedge clk) begin
    if (sti_we) sym_ti_buf[sti_waddr] <= sti_wdata;
    sti_rdata <= sym_ti_buf[sti_raddr];
end

always @(posedge clk) begin
    if (sfi_we) sym_fi_buf[sfi_waddr] <= sfi_wdata;
    sfi_rdata <= sym_fi_buf[sfi_raddr];
end

// Zero-multiply TI read address accumulators: ti_f_base + ti_c5_base + ti_r
reg [14:0] ti_f_base;
reg [14:0] ti_c5_base;
wire [14:0] ti_rd_off = ti_f_base + ti_c5_base + {4'd0, ti_r};
always @(*) begin
    ti_raddr = {rd_bank, ti_rd_off};
    l1_raddr = l1_sym_base + {2'd0, fill_idx};
end

// 2K Frequency Interleaver combinational H0/H1 address
wire [10:0] fi_h0 = {fi_i[0], fi_r[7], fi_r[4], fi_r[1], fi_r[6], fi_r[2], fi_r[9], fi_r[8], fi_r[5], fi_r[3], fi_r[0]};
wire [10:0] fi_h1 = {fi_i[0], fi_r[8], fi_r[6], fi_r[2], fi_r[9], fi_r[5], fi_r[7], fi_r[0], fi_r[1], fi_r[4], fi_r[3]};
wire [10:0] fi_h  = sym_s[0] ? fi_h1 : fi_h0;
wire        fi_nb = fi_r[9] ^ fi_r[6];

always @(*) begin
    sti_raddr = fi_h;
    sfi_raddr = emit_dp;
end

// Current symbol flags
wire is_p2 = (sym_s < 9'd8);
wire is_fc = (!is_p2 && pp_has_fc && (sym_s + 9'd1 == total_syms));

// Combinational carrier role for emit_k (exact match to sw/dvbt2_tx.h dvbt2_2k_carrier_role!)
reg [2:0] cur_role;
always @(*) begin
    if (is_p2) begin
        if (p2_mod3 == 2'd0)            cur_role = 3'd1; // P2 pilot
        else if (dvbt2_is_p2_tr(emit_k)) cur_role = 3'd4; // P2 TR zero
        else                            cur_role = 3'd0; // Data / L1
    end else if (is_fc) begin
        if (emit_k == sp_next_k || (cfg_pp == 3'd7 && emit_k == 11'd1703))
            cur_role = 3'd2;
        else
            cur_role = 3'd0;
    end else begin
        if (emit_k == 11'd0 || emit_k == 11'd1704 || emit_k == sp_next_k)
            cur_role = 3'd2;
        else if (dvbt2_is_cp(cfg_pp, emit_k))
            cur_role = 3'd3;
        else
            cur_role = 3'd0;
    end
end

// Combinational QAM / L1 / Pilot IQ mapper for emit_pipe stage
reg [3:0] qam_ib, qam_qb;
always @(*) begin
    case (cfg_mod)
        2'd0: begin
            qam_ib = {3'd0, sfi_rdata[1]};
            qam_qb = {3'd0, sfi_rdata[0]};
        end
        2'd1: begin
            qam_ib = {2'd0, sfi_rdata[3], sfi_rdata[1]};
            qam_qb = {2'd0, sfi_rdata[2], sfi_rdata[0]};
        end
        2'd2: begin
            qam_ib = {1'd0, sfi_rdata[5], sfi_rdata[3], sfi_rdata[1]};
            qam_qb = {1'd0, sfi_rdata[4], sfi_rdata[2], sfi_rdata[0]};
        end
        default: begin
            qam_ib = {sfi_rdata[7], sfi_rdata[5], sfi_rdata[3], sfi_rdata[1]};
            qam_qb = {sfi_rdata[6], sfi_rdata[4], sfi_rdata[2], sfi_rdata[0]};
        end
    endcase
end

wire signed [15:0] qam_i = dvbt2_pam_lut(cfg_mod, qam_ib);
wire signed [15:0] qam_q = dvbt2_pam_lut(cfg_mod, qam_qb);

wire pil_neg = DVBT2_PILOT_WK_VEC[emit_pipe_k] ^ DVBT2_FRAME_RL_VEC[sym_s[7:0]];

reg [31:0] emit_iq_val;
always @(*) begin
    case (emit_pipe_role)
        3'd1: emit_iq_val = {16'd0, (pil_neg ? -AMP_P2 : AMP_P2)};
        3'd2: emit_iq_val = {16'd0, (pil_neg ? -amp_sp : amp_sp)};
        3'd3: emit_iq_val = {16'd0, (pil_neg ? -AMP_CP : AMP_CP)};
        3'd4: emit_iq_val = 32'd0;
        default: begin
            if (!sfi_rdata[8]) begin
                emit_iq_val = {qam_q, qam_i};
            end else if (!sfi_rdata[7]) begin
                // L1-pre BPSK
                emit_iq_val = {16'd0, (sfi_rdata[0] ? -AMP_L1_BPSK : AMP_L1_BPSK)};
            end else if (!sfi_rdata[6]) begin
                // L1-post QPSK (0=+8485+8485j, 1=+8485-8485j, 2=-8485+8485j, 3=-8485-8485j)
                emit_iq_val = {(sfi_rdata[0] ? -16'sd8485 : 16'sd8485),
                               (sfi_rdata[1] ? -16'sd8485 : 16'sd8485)};
            end else begin
                emit_iq_val = 32'd0;
            end
        end
    endcase
end

// Next scattered pilot start offset for Data symbol s: dx * (s % dy)
wire [1:0] s_mod_dy = (pp_dy == 3'd4) ? sym_s[1:0] : {1'b0, sym_s[0]};
wire [10:0] init_sp_k = is_fc ? 11'd0 : ({6'd0, pp_dx} * {9'd0, s_mod_dy});
wire [6:0]  init_sp_stride = is_fc ? {2'd0, pp_dx} : ({2'd0, pp_dx} * {4'd0, pp_dy});

always @(posedge clk) begin
    if (!rst_n || !enable) begin
        wr_bank        <= 1'b0;
        rd_bank        <= 1'b0;
        bank_full      <= 2'b00;
        rd_state       <= RD_IDLE;
        frame_idx      <= 1'b0;
        sym_s          <= 9'd0;
        total_syms     <= 9'd24;
        p1_idx         <= 11'd0;
        p1_pipe_v      <= 1'b0;
        ti_r           <= 11'd0;
        ti_f           <= 8'd0;
        ti_c5          <= 3'd0;
        plp_pos        <= 16'd0;
        tot_ti         <= 16'd0;
        fill_idx       <= 11'd0;
        c_act          <= 11'd1118;
        fill_pipe_v    <= 1'b0;
        fill_pipe_idx  <= 11'd0;
        fill_pipe_kind <= 2'd0;
        l1_sym_base    <= 13'd0;
        fi_i           <= 12'd0;
        fi_r           <= 10'd0;
        fi_dp          <= 11'd0;
        fi_pipe_v      <= 1'b0;
        fi_pipe_dp     <= 11'd0;
        emit_k         <= 11'd0;
        emit_dp        <= 11'd0;
        sp_next_k      <= 11'd0;
        sp_stride      <= 7'd24;
        p2_mod3        <= 2'd0;
        emit_pipe_v    <= 1'b0;
        emit_pipe_k    <= 11'd0;
        emit_pipe_role <= 3'd0;
        sti_we         <= 1'b0;
        sti_waddr      <= 11'd0;
        sti_wdata      <= 9'd0;
        sfi_we         <= 1'b0;
        sfi_waddr      <= 11'd0;
        sfi_wdata      <= 9'd0;
        out_word       <= 32'd0;
        out_valid      <= 1'b0;
        frames_emitted <= 32'd0;
    end else begin
        sti_we <= 1'b0;
        sfi_we <= 1'b0;

        // Track write-side bank completion
        if (ti_we && fec_last && (fec_idx + 8'd1 >= cfg_n_fec)) begin
            bank_full[wr_bank] <= 1'b1;
            wr_bank            <= ~wr_bank;
        end

        // Clear out_valid when accepted
        if (out_valid && out_ready)
            out_valid <= 1'b0;

        case (rd_state)
            RD_IDLE: begin
                if (bank_full[rd_bank]) begin
                    total_syms <= 9'd8 + {1'b0, cfg_l_data};
                    tot_ti     <= ({8'd0, cfg_n_fec} * {3'd0, n_cells_fec});
                    sym_s      <= 9'd0;
                    ti_r       <= 11'd0;
                    ti_f       <= 8'd0;
                    ti_c5      <= 3'd0;
                    ti_f_base  <= 15'd0;
                    ti_c5_base <= 15'd0;
                    plp_pos    <= 16'd0;
                    p1_idx     <= 11'd0;
                    p1_pipe_v  <= 1'b0;
                    rd_state   <= RD_P1_HDR;
                end
            end

            RD_P1_HDR: begin
                if (!out_valid || out_ready) begin
                    if (EMIT_P1_DATA != 0) begin
                        out_word  <= 32'h5432_0001;
                        out_valid <= 1'b1;
                        p1_idx    <= 11'd0;
                        p1_pipe_v <= 1'b0;
                        rd_state  <= RD_P1_DATA;
                    end else begin
                        // 1-word P1 ROM trigger (dvbt_tx_core holds the single shared p1_rom BRAM!)
                        out_word    <= 32'h5432_0003;
                        out_valid   <= 1'b1;
                        c_act       <= 11'd1118;
                        l1_sym_base <= frame_idx ? 13'd2592 : 13'd0;
                        fill_idx    <= 11'd0;
                        fill_pipe_v <= 1'b0;
                        rd_state    <= RD_SYM_FILL;
                    end
                end
            end

            RD_P1_DATA: begin
                if (!p1_pipe_v) begin
                    // p1_rdata for p1_idx=0 is sampled on this posedge
                    p1_pipe_v <= 1'b1;
                end else if (!out_valid || out_ready) begin
                    out_word  <= p1_rdata;
                    out_valid <= 1'b1;
                    if (p1_idx == 11'd2047) begin
                        // Start symbol 0 (P2[0])
                        c_act          <= 11'd1118;
                        l1_sym_base    <= frame_idx ? 13'd2592 : 13'd0;
                        fill_idx       <= 11'd0;
                        fill_pipe_v    <= 1'b0;
                        p1_pipe_v      <= 1'b0;
                        rd_state       <= RD_SYM_FILL;
                    end else begin
                        p1_idx <= p1_idx + 11'd1;
                        p1_pipe_v <= 1'b0;
                    end
                end
            end

            // Fill sym_ti_buf[0..c_act-1] with L1 (if P2) + sequential 5-column TI PLP cells
            RD_SYM_FILL: begin
                if (fill_pipe_v) begin
                    sti_we    <= 1'b1;
                    sti_waddr <= fill_pipe_idx;
                    case (fill_pipe_kind)
                        2'd0: sti_wdata <= {1'b0, ti_rdata};
                        2'd1: sti_wdata <= {2'b10, 6'd0, l1_rdata[0]};
                        2'd2: sti_wdata <= {3'b110, 4'd0, l1_rdata};
                        default: sti_wdata <= 9'h1FF;
                    endcase
                end

                if (fill_idx < c_act) begin
                    fill_pipe_v   <= 1'b1;
                    fill_pipe_idx <= fill_idx;
                    if (is_p2 && fill_idx < 11'd230) begin
                        fill_pipe_kind <= 2'd1; // L1-pre BPSK
                    end else if (is_p2 && fill_idx < 11'd324) begin
                        fill_pipe_kind <= 2'd2; // L1-post QPSK
                    end else if (plp_pos < tot_ti) begin
                        fill_pipe_kind <= 2'd0; // PLP cell from ti_ram
                        plp_pos        <= plp_pos + 16'd1;
                        if (ti_c5 == 3'd4) begin
                            ti_c5      <= 3'd0;
                            ti_c5_base <= 15'd0;
                            if (ti_f + 8'd1 >= cfg_n_fec) begin
                                ti_f      <= 8'd0;
                                ti_f_base <= 15'd0;
                                ti_r      <= ti_r + 11'd1;
                            end else begin
                                ti_f      <= ti_f + 8'd1;
                                ti_f_base <= ti_f_base + {2'd0, n_cells_fec};
                            end
                        end else begin
                            ti_c5      <= ti_c5 + 3'd1;
                            ti_c5_base <= ti_c5_base + {4'd0, nrows_ti};
                        end
                    end else begin
                        fill_pipe_kind <= 2'd3; // Zero pad
                    end
                    fill_idx <= fill_idx + 11'd1;
                end else begin
                    // Flush last write, start 2K Frequency Interleaver
                    fill_pipe_v <= 1'b0;
                    fi_i        <= 12'd0;
                    fi_r        <= 10'd0;
                    fi_dp       <= 11'd0;
                    fi_pipe_v   <= 1'b0;
                    rd_state    <= RD_SYM_FI;
                end
            end

            // 2K Frequency Interleaver: H0 (even s) / H1 (odd s), 2048 clocks
            RD_SYM_FI: begin
                if (fi_pipe_v) begin
                    sfi_we    <= 1'b1;
                    sfi_waddr <= fi_pipe_dp;
                    sfi_wdata <= sti_rdata;
                end

                if (fi_i < 12'd2048) begin
                    if (fi_h < c_act) begin
                        fi_pipe_v  <= 1'b1;
                        fi_pipe_dp <= fi_dp;
                        fi_dp      <= fi_dp + 11'd1;
                    end else begin
                        fi_pipe_v  <= 1'b0;
                    end
                    if (fi_i == 12'd0)      fi_r <= 10'd0;
                    else if (fi_i == 12'd1) fi_r <= 10'h200;
                    else                    fi_r <= {fi_r[8:0], fi_nb};
                    fi_i <= fi_i + 12'd1;
                end else begin
                    fi_pipe_v <= 1'b0;
                    rd_state  <= RD_SYM_HDR;
                end
            end

            RD_SYM_HDR: begin
                if (!out_valid || out_ready) begin
                    out_word    <= 32'h5432_0002 | {25'd0, cfg_gi_code, 4'd0};
                    out_valid   <= 1'b1;
                    emit_k      <= 11'd0;
                    emit_dp     <= 11'd0;
                    p2_mod3     <= 2'd0;
                    sp_next_k   <= init_sp_k;
                    sp_stride   <= init_sp_stride;
                    emit_pipe_v <= 1'b0;
                    rd_state    <= RD_SYM_EMIT;
                end
            end

            RD_SYM_EMIT: begin
                if (!emit_pipe_v) begin
                    // Issue read for emit_k (sfi_rdata valid on next cycle if role==0;
                    // keep emit_dp stable until accepted so out_ready==0 backpressure never skips a cell!)
                    emit_pipe_v    <= 1'b1;
                    emit_pipe_k    <= emit_k;
                    emit_pipe_role <= cur_role;
                end else if (!out_valid || out_ready) begin
                    out_word    <= emit_iq_val;
                    out_valid   <= 1'b1;
                    emit_pipe_v <= 1'b0;
                    if (emit_pipe_role == 3'd0) emit_dp <= emit_dp + 11'd1;

                    if (emit_k == 11'd1704) begin
                        if (sym_s + 9'd1 == total_syms) begin
                            // T2 frame complete! Free rd_bank & flip frame_idx
                            bank_full[rd_bank] <= 1'b0;
                            rd_bank            <= ~rd_bank;
                            frame_idx          <= ~frame_idx;
                            frames_emitted     <= frames_emitted + 32'd1;
                            rd_state           <= RD_IDLE;
                        end else begin
                            sym_s <= sym_s + 9'd1;
                            // Wait 1 cycle? No: compute next symbol's c_act & l1_sym_base cleanly
                            rd_state <= RD_SYM_FILL;
                            fill_idx <= 11'd0;
                            fill_pipe_v <= 1'b0;
                            // Advance sym_s+1 parameters inline
                            if (sym_s + 9'd1 < 9'd8) begin
                                c_act       <= 11'd1118;
                                l1_sym_base <= (frame_idx ? 13'd2592 : 13'd0) + ({10'd0, (sym_s[2:0] + 3'd1)} * 13'd324);
                            end else if (pp_has_fc && (sym_s + 9'd2 == total_syms)) begin
                                c_act <= pp_c_fc;
                            end else begin
                                c_act <= pp_c_data;
                            end
                        end
                    end else begin
                        emit_k  <= emit_k + 11'd1;
                        p2_mod3 <= (p2_mod3 == 2'd2) ? 2'd0 : (p2_mod3 + 2'd1);
                        if (emit_k == sp_next_k)
                            sp_next_k <= sp_next_k + {4'd0, sp_stride};
                    end
                end
            end

            default: rd_state <= RD_IDLE;
        endcase
    end
end

endmodule
