`timescale 1ns / 1ps

// ============================================================================
// DVB-T RX Complete Hardware FEC Wrapper (FPGA v9: 4-bit Soft, 5-Rate, QAM)
// ============================================================================
// Chains:
//   sym_deinterleaver (groups of v = 2/4/6 8-bit coded-bit LLRs, iq_clk)
//     -> 4-bit quantizer + 1024x24 dual-clock FIFO        (iq_clk -> fec_clk)
//     -> serializer: v/2 soft pairs per group, one per read (fec_clk)
//     -> dvbt_rx_depunc      (4-bit depuncturing 1/2 .. 7/8)
//     -> dvbt_rx_viterbi     (K=7 64-state 4-bit soft Viterbi, TB=128, 2xRAMB36)
//     -> dvbt_rx_sync_forney (0x47/0xB8 sync + Forney I=12,M=17 + 0xB8 SF sync)
//     -> dvbt_rx_rs204       (RS(204,188) + DVB-T PRBS + 32-bit 47-word TS pack)
//     -> 128x32 dual-clock FIFO                            (fec_clk -> iq_clk)
// ============================================================================

module dvbt_rx_fec (
    input  wire              clk,             // iq_clk (sample clock)
    input  wire              rst_n,           // iq_clk domain

    input  wire              fec_clk,         // decoder clock (50 MHz in HW)
    input  wire              fec_clk_ok,      // fec_clk is running (MMCM locked); async

    // Control inputs (iq_clk domain)
    input  wire [2:0]        fec_code_cfg,    // 0..4 = 1/2, 2/3, 3/4, 5/6, 7/8
    input  wire              fec_auto,        // 1 = auto-search all code rates while unlocked
    input  wire [1:0]        constel,         // 0 = QPSK, 1 = 16-QAM, 2 = 64-QAM (3 = QPSK)

    // Coded-bit groups from sym_deinterleaver.v (iq_clk): {x5, .., x0}, 8-bit signed
    // each, v = 2 / 4 / 6 of them used (QPSK / 16-QAM / 64-QAM)
    input  wire              in_valid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [47:0]       in_grp,
    /* verilator lint_on UNUSEDSIGNAL */

    // Finished 188-byte MPEG-TS packed as 47 x 32-bit words -> util_ad9361_adc_pack (iq_clk)
    output reg               out_valid,
    output wire [15:0]       out_i,
    output wire [15:0]       out_q,

    // Hardware FEC status & telemetry (iq_clk domain)
    output wire              ts_locked,
    output wire [2:0]        active_fec_code,
    output wire [2:0]        active_punc_phase,
    output wire              fifo_overflow,   // a FIFO overran since reset (decoder too slow)
    output wire [31:0]       ts_ok_pkts,
    output wire [31:0]       ts_bad_pkts,
    output wire [31:0]       ts_rs_fixes
);

    // Search timeout in input soft pairs (~6.7 ms @ 6 MHz, ~20 ms @ 2 MHz)
    localparam [15:0] SEARCH_PAIRS_MAX = 16'd32768;

    // ------------------------------------------------------------------------
    // Resets. The FEC side is released after the iq side's reset (through a
    // synchronizer), and the iq side of the FIFOs waits for the FEC side.
    // ------------------------------------------------------------------------
    reg rst_q;
    always @(posedge clk) rst_q <= rst_n;

    wire fec_arst_n = rst_q & fec_clk_ok;
    (* ASYNC_REG = "TRUE" *) reg [1:0] fec_rst_sync;
    always @(posedge fec_clk or negedge fec_arst_n) begin
        if (!fec_arst_n) fec_rst_sync <= 2'b00;
        else             fec_rst_sync <= {fec_rst_sync[0], 1'b1};
    end
    wire fec_rst_n = fec_rst_sync[1];

    (* ASYNC_REG = "TRUE" *) reg [1:0] fec_ready_iq;
    always @(posedge clk) fec_ready_iq <= {fec_ready_iq[0], fec_rst_n};
    wire iq_rst_n = rst_n & fec_ready_iq[1];

    // ------------------------------------------------------------------------
    // iq_clk -> fec_clk: control and soft pairs
    // ------------------------------------------------------------------------
    wire [5:0] ctl_fec;
    dvbt_cdc_bus #(.W(6)) u_cdc_ctl (
        .src_clk   (clk),
        .src_rst_n (rst_n),
        .src_data  ({constel, fec_auto, fec_code_cfg}),
        .dst_clk   (fec_clk),
        .dst_rst_n (fec_rst_n),
        .dst_data  (ctl_fec)
    );
    wire       auto_fec = ctl_fec[3];
    wire [2:0] cfg_code = (ctl_fec[2:0] > 3'd4) ? 3'd0 : ctl_fec[2:0];
    // soft pairs per group: 1 (QPSK), 2 (16-QAM), 3 (64-QAM)
    wire [1:0] cfg_npairs = (ctl_fec[5:4] == 2'd1) ? 2'd2 : ((ctl_fec[5:4] == 2'd2) ? 2'd3 : 2'd1);

    // 4-bit unsigned soft quantization: (uint8_t)(s ^ 0x80) >> 4 == {~s[7], s[6:4]}
    /* verilator lint_off UNUSEDSIGNAL */
    function [3:0] q4;
        input [7:0] s;
        q4 = {~s[7], s[6:4]};
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    wire [23:0] in_q24 = {q4(in_grp[47:40]), q4(in_grp[39:32]), q4(in_grp[31:24]),
                          q4(in_grp[23:16]), q4(in_grp[15:8]),  q4(in_grp[7:0])};

    wire        gf_full, gf_empty, gf_rd_en;
    wire [23:0] gf_rd_data;
    reg         sp_overflow;      // iq_clk
    always @(posedge clk) begin
        if (!iq_rst_n)                 sp_overflow <= 1'b0;
        else if (in_valid && gf_full)  sp_overflow <= 1'b1;
    end

    // One word per group: 1512 per symbol whatever the constellation (1024x24 = 1x RAMB36E1)
    dvbt_async_fifo #(.W(24), .AW(10), .BLOCK_RAM(1)) u_grp_fifo (
        .wclk    (clk),
        .wrst_n  (iq_rst_n),
        .w_en    (in_valid),
        .w_data  (in_q24),
        .w_full  (gf_full),
        .rclk    (fec_clk),
        .rrst_n  (fec_rst_n),
        .r_en    (gf_rd_en),
        .r_data  (gf_rd_data),
        .r_empty (gf_empty)
    );

    // ------------------------------------------------------------------------
    // Serializer (fec_clk): groups -> 4-bit soft pairs {uy[3:0], ux[3:0]}
    // ------------------------------------------------------------------------
    wire        sp_empty, sp_rd_en;
    reg  [7:0]  sp_rd_data;
    reg  [23:0] ser_cur, ser_q0, ser_q1;
    reg  [1:0]  ser_cur_n;
    reg  [1:0]  ser_qcnt;
    reg         ser_pend;

    assign sp_empty = (ser_cur_n == 2'd0);
    wire       ser_take = sp_rd_en && !sp_empty;
    wire [1:0] ser_left = ser_cur_n - (ser_take ? 2'd1 : 2'd0);
    wire       ser_pop  = (ser_left == 2'd0) && (ser_qcnt != 2'd0);
    wire [2:0] ser_room = {1'b0, ser_qcnt} + {2'b00, ser_pend} - {2'b00, ser_pop};
    assign gf_rd_en = !gf_empty && (ser_room < 3'd2);

    always @(posedge fec_clk) begin
        if (!fec_rst_n) begin
            sp_rd_data <= 8'd0;
            ser_cur    <= 24'd0;
            ser_q0     <= 24'd0;
            ser_q1     <= 24'd0;
            ser_cur_n  <= 2'd0;
            ser_qcnt   <= 2'd0;
            ser_pend   <= 1'b0;
        end else begin
            ser_pend <= gf_rd_en;
            if (ser_take) sp_rd_data <= ser_cur[7:0];
            if (ser_pop) begin
                ser_cur   <= ser_q0;
                ser_cur_n <= cfg_npairs;
            end else begin
                ser_cur_n <= ser_left;
                if (ser_take) ser_cur <= {8'd0, ser_cur[23:8]};
            end
            case ({ser_pend, ser_pop})
                2'b10: begin
                    if (ser_qcnt == 2'd0) ser_q0 <= gf_rd_data;
                    else                  ser_q1 <= gf_rd_data;
                    ser_qcnt <= ser_qcnt + 2'd1;
                end
                2'b01: begin
                    ser_q0   <= ser_q1;
                    ser_qcnt <= ser_qcnt - 2'd1;
                end
                2'b11: begin
                    if (ser_qcnt == 2'd1) ser_q0 <= gf_rd_data;
                    else begin
                        ser_q0 <= ser_q1;
                        ser_q1 <= gf_rd_data;
                    end
                end
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // fec_clk domain: rate / puncture-phase search and the decoder chain
    // ------------------------------------------------------------------------
    reg        fec_flush;
    reg [2:0]  prev_code_cfg;
    reg [1:0]  prev_npairs;
    reg [15:0] search_pair_cnt;
    reg [2:0]  act_code;
    reg [2:0]  act_phase;

    // Last puncture phase searched for a code rate
    function [2:0] phase_last;
        input [2:0] code;
        begin
            case (code)
                3'd1:    phase_last = 3'd2;
                3'd2:    phase_last = 3'd2;
                3'd3:    phase_last = 3'd4;
                3'd4:    phase_last = 3'd6;
                default: phase_last = 3'd0;
            endcase
        end
    endfunction
    wire [2:0] phase_step = (act_code == 3'd1) ? 3'd1 : 3'd2;

    wire       dep_valid;
    wire [3:0] dep_ux, dep_uy;
    wire       dep_ex, dep_ey;

    wire       vit_valid;
    wire       vit_bit;

    wire       rs_in_valid;
    wire [7:0] rs_in_byte;
    wire [7:0] rs_in_pos;
    wire [2:0] rs_in_sf_idx;
    wire       byte_locked;
    wire       sf_locked;
    wire       rs_lost_sync;

    always @(posedge fec_clk) begin
        if (!fec_rst_n) begin
            act_code        <= cfg_code;
            act_phase       <= 3'd0;
            prev_code_cfg   <= cfg_code;
            prev_npairs     <= cfg_npairs;
            fec_flush       <= 1'b1;
            search_pair_cnt <= 16'd0;
        end else begin
            fec_flush     <= 1'b0;
            prev_code_cfg <= cfg_code;
            prev_npairs   <= cfg_npairs;

            // Immediate switch when host changes configured rate or constellation (even in auto mode!)
            if (cfg_code != prev_code_cfg || cfg_npairs != prev_npairs) begin
                act_code        <= cfg_code;
                act_phase       <= 3'd0;
                fec_flush       <= 1'b1;
                search_pair_cnt <= 16'd0;
            end else if (byte_locked) begin
                search_pair_cnt <= 16'd0;
            end else if (sp_rd_en) begin
                if (search_pair_cnt >= SEARCH_PAIRS_MAX) begin
                    search_pair_cnt <= 16'd0;
                    if (act_phase < phase_last(act_code)) begin
                        act_phase <= act_phase + phase_step;
                        fec_flush <= 1'b1;
                    end else begin
                        act_phase <= 3'd0;
                        if (auto_fec)
                            act_code <= (act_code >= 3'd4) ? 3'd0 : act_code + 3'd1;
                        // a single-phase rate (1/2) in manual mode has nothing to retry
                        if (auto_fec || act_code != 3'd0) fec_flush <= 1'b1;
                    end
                end else begin
                    search_pair_cnt <= search_pair_cnt + 16'd1;
                end
            end
        end
    end

    dvbt_rx_depunc u_depunc (
        .clk          (fec_clk),
        .rst_n        (fec_rst_n),
        .flush        (fec_flush),
        .fec_code     (act_code),
        .punc_phase   (act_phase),
        .fifo_empty   (sp_empty),
        .fifo_rd_en   (sp_rd_en),
        .fifo_rd_data (sp_rd_data),
        .out_valid    (dep_valid),
        .out_ux       (dep_ux),
        .out_uy       (dep_uy),
        .out_ex       (dep_ex),
        .out_ey       (dep_ey)
    );

    dvbt_rx_viterbi u_viterbi (
        .clk       (fec_clk),
        .rst_n     (fec_rst_n),
        .flush     (fec_flush),
        .in_valid  (dep_valid),
        .in_ux     (dep_ux),
        .in_uy     (dep_uy),
        .in_ex     (dep_ex),
        .in_ey     (dep_ey),
        .out_valid (vit_valid),
        .out_bit   (vit_bit)
    );

    dvbt_rx_sync_forney u_sync_forney (
        .clk          (fec_clk),
        .rst_n        (fec_rst_n),
        .flush        (fec_flush),
        .rs_lost_sync (rs_lost_sync),
        .in_valid     (vit_valid),
        .in_bit       (vit_bit),
        .out_valid    (rs_in_valid),
        .out_byte     (rs_in_byte),
        .out_pos      (rs_in_pos),
        .out_sf_idx   (rs_in_sf_idx),
        .byte_locked  (byte_locked),
        .sf_locked    (sf_locked)
    );

    wire        rs_out_valid;
    wire [15:0] rs_out_i, rs_out_q;
    wire [31:0] f_ok_pkts, f_bad_pkts, f_rs_fixes;

    dvbt_rx_rs204 u_rs204 (
        .clk          (fec_clk),
        .rst_n        (fec_rst_n),
        .flush        (fec_flush),
        .in_valid     (rs_in_valid),
        .in_byte      (rs_in_byte),
        .in_pos       (rs_in_pos),
        .in_sf_idx    (rs_in_sf_idx),
        .rs_lost_sync (rs_lost_sync),
        .out_valid    (rs_out_valid),
        .out_i        (rs_out_i),
        .out_q        (rs_out_q),
        .ok_pkts      (f_ok_pkts),
        .bad_pkts     (f_bad_pkts),
        .rs_fixes     (f_rs_fixes)
    );

    // ------------------------------------------------------------------------
    // fec_clk -> iq_clk: TS words and status
    // ------------------------------------------------------------------------
    wire        ts_full, ts_empty;
    wire [31:0] ts_rd_data;
    reg         ts_overflow;     // fec_clk
    always @(posedge fec_clk) begin
        if (!fec_rst_n)                    ts_overflow <= 1'b0;
        else if (rs_out_valid && ts_full)  ts_overflow <= 1'b1;
    end

    wire ts_rd_en = iq_rst_n && !ts_empty;
    dvbt_async_fifo #(.W(32), .AW(7), .BLOCK_RAM(0)) u_ts_fifo (
        .wclk    (fec_clk),
        .wrst_n  (fec_rst_n),
        .w_en    (rs_out_valid),
        .w_data  ({rs_out_q, rs_out_i}),
        .w_full  (ts_full),
        .rclk    (clk),
        .rrst_n  (iq_rst_n),
        .r_en    (ts_rd_en),
        .r_data  (ts_rd_data),
        .r_empty (ts_empty)
    );
    always @(posedge clk) begin
        if (!iq_rst_n) out_valid <= 1'b0;
        else           out_valid <= ts_rd_en;
    end
    assign out_i = ts_rd_data[15:0];
    assign out_q = ts_rd_data[31:16];

    localparam integer STW = 1 + 1 + 3 + 3 + 32 * 3;
    wire [STW-1:0] st_iq;
    dvbt_cdc_bus #(.W(STW)) u_cdc_status (
        .src_clk   (fec_clk),
        .src_rst_n (fec_rst_n),
        .src_data  ({ts_overflow, sf_locked, act_code, act_phase, f_ok_pkts, f_bad_pkts, f_rs_fixes}),
        .dst_clk   (clk),
        .dst_rst_n (iq_rst_n),
        .dst_data  (st_iq)
    );
    assign fifo_overflow     = st_iq[STW-1] | sp_overflow;
    assign ts_locked         = st_iq[STW-2];
    assign active_fec_code   = st_iq[STW-3 -: 3];
    assign active_punc_phase = st_iq[STW-6 -: 3];
    assign ts_ok_pkts        = st_iq[95:64];
    assign ts_bad_pkts       = st_iq[63:32];
    assign ts_rs_fixes       = st_iq[31:0];

endmodule
