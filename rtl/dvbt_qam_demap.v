`timescale 1ns / 1ps

// ============================================================================
// DVB-T per-axis max-log soft demapper (QPSK / 16-QAM / 64-QAM, non-hierarchical)
// ============================================================================
// Combinational. Inputs are the matched-filter output Z = Y conj(H) of one data
// carrier and hh = |H|^2 in the same scale, H being the raw scattered-pilot
// estimate (4/3 boost left in, as pilot_eq.v makes it). The constellation's unit
// step in Z is then u = (3/4) hh / sqrt(10) (16-QAM) or / sqrt(42) (64-QAM), and
// T = 2u is formed from hh with shifts and adds (no multiplier):
//   16-QAM  T = hh/2 - hh/32 + hh/256   (0.47266 hh, exact 0.47434 hh)
//   64-QAM  T = hh/4 - hh/64 - hh/256   (0.23047 hh, exact 0.23146 hh)
// LLRs, positive = bit 0 (ETSI EN 300 744 Figure 9 labels y0..y5):
//   QPSK    y0 = Zr, y1 = Zi
//   16-QAM  y0 = Zr, y1 = Zi, y2 = |Zr| - T,  y3 = |Zi| - T
//   64-QAM  y0 = Zr, y1 = Zi, y2 = |Zr| - 2T, y3 = |Zi| - 2T,
//           y4 = ||Zr| - 2T| - T,  y5 = ||Zi| - 2T| - T
// Unused outputs are 0. Every carrier is weighted by |H|^2 through Z and T (CSI).
// The golden model is fpga/dvbt/sim/dvbt_qam_softbits_ref.py (demap_int).
// ============================================================================

module dvbt_qam_demap #(
    parameter integer W = 14          // input width (zr, zi signed; hh unsigned)
) (
    input  wire [1:0]          constel,   // 0 = QPSK, 1 = 16-QAM, 2 = 64-QAM (3 = QPSK)
    input  wire signed [W-1:0] zr,
    input  wire signed [W-1:0] zi,
    input  wire        [W-1:0] hh,
    output wire signed [W+1:0] y0,
    output wire signed [W+1:0] y1,
    output wire signed [W+1:0] y2,
    output wire signed [W+1:0] y3,
    output wire signed [W+1:0] y4,
    output wire signed [W+1:0] y5
);

    wire signed [W+1:0] zr_x = {{2{zr[W-1]}}, zr};
    wire signed [W+1:0] zi_x = {{2{zi[W-1]}}, zi};
    wire signed [W+1:0] hh_x = {2'b00, hh};

    wire signed [W+1:0] t16 = (hh_x >>> 1) - (hh_x >>> 5) + (hh_x >>> 8);
    wire signed [W+1:0] t64 = (hh_x >>> 2) - (hh_x >>> 6) - (hh_x >>> 8);

    wire signed [W+1:0] ar = zr_x[W+1] ? -zr_x : zr_x;
    wire signed [W+1:0] ai = zi_x[W+1] ? -zi_x : zi_x;

    wire signed [W+1:0] dr16 = ar - t16;
    wire signed [W+1:0] di16 = ai - t16;
    wire signed [W+1:0] dr64 = ar - (t64 <<< 1);
    wire signed [W+1:0] di64 = ai - (t64 <<< 1);
    wire signed [W+1:0] er64 = (dr64[W+1] ? -dr64 : dr64) - t64;
    wire signed [W+1:0] ei64 = (di64[W+1] ? -di64 : di64) - t64;

    wire is16 = (constel == 2'd1);
    wire is64 = (constel == 2'd2);

    assign y0 = zr_x;
    assign y1 = zi_x;
    assign y2 = is16 ? dr16 : (is64 ? dr64 : {(W+2){1'b0}});
    assign y3 = is16 ? di16 : (is64 ? di64 : {(W+2){1'b0}});
    assign y4 = is64 ? er64 : {(W+2){1'b0}};
    assign y5 = is64 ? ei64 : {(W+2){1'b0}};

endmodule
