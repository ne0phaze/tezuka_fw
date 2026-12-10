`timescale 1ns / 1ps

// ============================================================================
// DVB-T RX Complete Hardware FEC Wrapper (Phase 2 FPGA PL Core)
// ============================================================================
// Chains:
//   sym_deinterleaver (8-bit QPSK soft pairs)
//     -> dvbt_rx_depunc      (3-bit quant + 1024x6 FIFO + Rate 1/2 & 2/3 depunc)
//     -> dvbt_rx_viterbi     (K=7 64-state 3-bit soft Viterbi, TB=64, 2xRAMB36)
//     -> dvbt_rx_sync_forney (0x47/0xB8 sync + Forney I=12,M=17 + 0xB8 SF sync)
//     -> dvbt_rx_rs204       (RS(204,188) + DVB-T PRBS + 32-bit 47-word TS pack)
//
// Autonomous Rate & Puncture-Phase Acquisition:
//   - If unlocked after 32,768 soft pairs (~6.7 ms @ 6 MHz, ~20 ms @ 2 MHz):
//       * In Rate 2/3: advances punc_phase 0 -> 1 -> 2, flushing depunc+viterbi+sync.
//       * If fec_auto == 1: alternates between Rate 1/2 and Rate 2/3 until TS locks.
//   - If fec_rate_23_cfg changes while fec_auto == 0: immediately switches & flushes.
// ============================================================================

module dvbt_rx_fec (
    input  wire              clk,
    input  wire              rst_n,

    // Control inputs from AXI register (iq_clk domain)
    input  wire              fec_rate_23_cfg, // 0 = Rate 1/2, 1 = Rate 2/3
    input  wire              fec_auto,        // 1 = auto-search Rate 1/2 <-> 2/3

    // Signed 8-bit QPSK soft pairs from sym_deinterleaver.v
    input  wire              in_valid,
    input  wire signed [7:0] in_x,
    input  wire signed [7:0] in_y,

    // Finished 188-byte MPEG-TS packed as 47 x 32-bit words -> util_ad9361_adc_pack
    output wire              out_valid,
    output wire [15:0]       out_i,
    output wire [15:0]       out_q,

    // Hardware FEC status & telemetry
    output wire              ts_locked,
    output reg               active_fec_23,
    output reg  [1:0]        active_punc_phase,
    output wire [31:0]       ts_ok_pkts,
    output wire [31:0]       ts_bad_pkts,
    output wire [31:0]       ts_rs_fixes
);

    // Search timeout in input soft pairs (~6.7 ms @ 6 MHz, ~20 ms @ 2 MHz)
    localparam [15:0] SEARCH_PAIRS_MAX = 16'd32768;

    reg        fec_flush;
    reg        prev_rate_cfg;
    reg [15:0] search_pair_cnt;

    wire       dep_valid;
    wire [3:0] dep_ux, dep_uy;
    wire       dep_ex;

    wire       vit_valid;
    wire       vit_bit;

    wire       rs_in_valid;
    wire [7:0] rs_in_byte;
    wire [7:0] rs_in_pos;
    wire [2:0] rs_in_sf_idx;
    wire       byte_locked;
    wire       sf_locked;
    wire       rs_lost_sync;

    assign ts_locked = sf_locked;

    // Autonomous Rate / Puncture-Phase Search FSM
    always @(posedge clk) begin
        if (!rst_n) begin
            active_fec_23     <= fec_rate_23_cfg;
            active_punc_phase <= 2'd0;
            prev_rate_cfg     <= fec_rate_23_cfg;
            fec_flush         <= 1'b1;
            search_pair_cnt   <= 16'd0;
        end else begin
            fec_flush     <= 1'b0;
            prev_rate_cfg <= fec_rate_23_cfg;

            // Immediate switch when host changes configured rate (even in auto mode!)
            if (fec_rate_23_cfg != prev_rate_cfg) begin
                active_fec_23     <= fec_rate_23_cfg;
                active_punc_phase <= 2'd0;
                fec_flush         <= 1'b1;
                search_pair_cnt   <= 16'd0;
            end else if (byte_locked) begin
                search_pair_cnt <= 16'd0;
            end else if (in_valid) begin
                if (search_pair_cnt >= SEARCH_PAIRS_MAX) begin
                    search_pair_cnt <= 16'd0;
                    if (active_fec_23) begin
                        if (active_punc_phase < 2'd2) begin
                            active_punc_phase <= active_punc_phase + 2'd1;
                            fec_flush         <= 1'b1;
                        end else begin
                            active_punc_phase <= 2'd0;
                            if (fec_auto) active_fec_23 <= 1'b0;
                            fec_flush         <= 1'b1;
                        end
                    end else if (fec_auto) begin
                        active_fec_23     <= 1'b1;
                        active_punc_phase <= 2'd0;
                        fec_flush         <= 1'b1;
                    end
                end else begin
                    search_pair_cnt <= search_pair_cnt + 16'd1;
                end
            end
        end
    end

    dvbt_rx_depunc u_depunc (
        .clk         (clk),
        .rst_n       (rst_n),
        .flush       (fec_flush),
        .fec_rate_23 (active_fec_23),
        .punc_phase  (active_punc_phase),
        .in_valid    (in_valid),
        .in_x        (in_x),
        .in_y        (in_y),
        .out_valid   (dep_valid),
        .out_ux      (dep_ux),
        .out_uy      (dep_uy),
        .out_ex      (dep_ex)
    );

    dvbt_rx_viterbi u_viterbi (
        .clk       (clk),
        .rst_n     (rst_n),
        .flush     (fec_flush),
        .in_valid  (dep_valid),
        .in_ux     (dep_ux),
        .in_uy     (dep_uy),
        .in_ex     (dep_ex),
        .out_valid (vit_valid),
        .out_bit   (vit_bit)
    );

    dvbt_rx_sync_forney u_sync_forney (
        .clk          (clk),
        .rst_n        (rst_n),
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

    dvbt_rx_rs204 u_rs204 (
        .clk          (clk),
        .rst_n        (rst_n),
        .flush        (fec_flush),
        .in_valid     (rs_in_valid),
        .in_byte      (rs_in_byte),
        .in_pos       (rs_in_pos),
        .in_sf_idx    (rs_in_sf_idx),
        .rs_lost_sync (rs_lost_sync),
        .out_valid    (out_valid),
        .out_i        (out_i),
        .out_q        (out_q),
        .ok_pkts      (ts_ok_pkts),
        .bad_pkts     (ts_bad_pkts),
        .rs_fixes     (ts_rs_fixes)
    );

endmodule
