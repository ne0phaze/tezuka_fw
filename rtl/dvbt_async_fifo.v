`timescale 1ns / 1ps

// ============================================================================
// Dual-clock FIFO (Gray-coded pointers, 2-FF synchronizers)
// ============================================================================
// 2^AW entries of W bits. The read data is registered: r_data holds the word
// the cycle after a read (r_en && !r_empty). Full / empty are conservative
// (they see the other side's pointer 2-3 cycles late), never wrong.
// BLOCK_RAM = 1 infers a block RAM, 0 a distributed (LUT) RAM.
// Each side has its own synchronous reset; reset both together (the read side
// is reset from the write side's reset through a synchronizer in dvbt_rx_fec).
// The gray pointers cross with set_max_delay -datapath_only (vivado/dvbt_cdc.xdc).
// ============================================================================

module dvbt_async_fifo #(
    parameter integer W         = 8,
    parameter integer AW        = 4,
    parameter integer BLOCK_RAM = 1
) (
    input  wire         wclk,
    input  wire         wrst_n,
    input  wire         w_en,
    input  wire [W-1:0] w_data,
    output wire         w_full,

    input  wire         rclk,
    input  wire         rrst_n,
    input  wire         r_en,
    output reg  [W-1:0] r_data,
    output wire         r_empty
);

    reg  [AW:0] wbin, wgray;
    reg  [AW:0] rbin, rgray;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] fifo_rgray_w1;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] fifo_rgray_w2;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] fifo_wgray_r1;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] fifo_wgray_r2;

    assign w_full  = (wgray == {~fifo_rgray_w2[AW:AW-1], fifo_rgray_w2[AW-2:0]});
    assign r_empty = (rgray == fifo_wgray_r2);

    wire        w_do   = w_en && !w_full;
    wire        r_do   = r_en && !r_empty;
    wire [AW:0] wbin_n = wbin + {{AW{1'b0}}, 1'b1};
    wire [AW:0] rbin_n = rbin + {{AW{1'b0}}, 1'b1};

    // Write side
    always @(posedge wclk) begin
        if (!wrst_n) begin
            wbin          <= {(AW+1){1'b0}};
            wgray         <= {(AW+1){1'b0}};
            fifo_rgray_w1 <= {(AW+1){1'b0}};
            fifo_rgray_w2 <= {(AW+1){1'b0}};
        end else begin
            fifo_rgray_w1 <= rgray;
            fifo_rgray_w2 <= fifo_rgray_w1;
            if (w_do) begin
                wbin  <= wbin_n;
                wgray <= (wbin_n >> 1) ^ wbin_n;
            end
        end
    end

    // Read side
    always @(posedge rclk) begin
        if (!rrst_n) begin
            rbin          <= {(AW+1){1'b0}};
            rgray         <= {(AW+1){1'b0}};
            fifo_wgray_r1 <= {(AW+1){1'b0}};
            fifo_wgray_r2 <= {(AW+1){1'b0}};
        end else begin
            fifo_wgray_r1 <= wgray;
            fifo_wgray_r2 <= fifo_wgray_r1;
            if (r_do) begin
                rbin  <= rbin_n;
                rgray <= (rbin_n >> 1) ^ rbin_n;
            end
        end
    end

    // Storage (reset-free so it maps onto a RAM)
    generate
        if (BLOCK_RAM != 0) begin : gen_bram
            (* ram_style = "block" *) reg [W-1:0] mem [0:(1<<AW)-1];
            always @(posedge wclk) if (w_do) mem[wbin[AW-1:0]] <= w_data;
            always @(posedge rclk) if (r_do) r_data <= mem[rbin[AW-1:0]];
        end else begin : gen_lutram
            (* ram_style = "distributed" *) reg [W-1:0] mem [0:(1<<AW)-1];
            always @(posedge wclk) if (w_do) mem[wbin[AW-1:0]] <= w_data;
            always @(posedge rclk) if (r_do) r_data <= mem[rbin[AW-1:0]];
        end
    endgenerate

endmodule
