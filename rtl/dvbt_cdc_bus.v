`timescale 1ns / 1ps

// ============================================================================
// Multi-bit clock-domain crossing for slow-changing values (req/ack toggle)
// ============================================================================
// The source side copies src_data into a hold register and toggles req; the
// destination sees the toggle through 2 FFs (the hold register has been stable
// since before it), copies the hold register and toggles ack back. Then the
// next value goes. dst_data is always a coherent copy of src_data from a few
// cycles earlier. The two resets are independent and the handshake recovers
// from either side being reset alone.
// The crossings are bounded with set_max_delay -datapath_only (vivado/dvbt_cdc.xdc).
// ============================================================================

module dvbt_cdc_bus #(
    parameter integer W = 8
) (
    input  wire         src_clk,
    input  wire         src_rst_n,
    input  wire [W-1:0] src_data,

    input  wire         dst_clk,
    input  wire         dst_rst_n,
    output reg  [W-1:0] dst_data
);

    reg [W-1:0] cdcbus_hold;
    reg         cdcbus_req;
    reg         cdcbus_ack;
    (* ASYNC_REG = "TRUE" *) reg cdcbus_ack_s1;
    (* ASYNC_REG = "TRUE" *) reg cdcbus_ack_s2;
    (* ASYNC_REG = "TRUE" *) reg cdcbus_req_s1;
    (* ASYNC_REG = "TRUE" *) reg cdcbus_req_s2;

    always @(posedge src_clk) begin
        if (!src_rst_n) begin
            cdcbus_hold   <= {W{1'b0}};
            cdcbus_req    <= 1'b0;
            cdcbus_ack_s1 <= 1'b0;
            cdcbus_ack_s2 <= 1'b0;
        end else begin
            cdcbus_ack_s1 <= cdcbus_ack;
            cdcbus_ack_s2 <= cdcbus_ack_s1;
            if (cdcbus_ack_s2 == cdcbus_req) begin
                cdcbus_hold <= src_data;
                cdcbus_req  <= ~cdcbus_req;
            end
        end
    end

    always @(posedge dst_clk) begin
        if (!dst_rst_n) begin
            dst_data      <= {W{1'b0}};
            cdcbus_ack    <= 1'b0;
            cdcbus_req_s1 <= 1'b0;
            cdcbus_req_s2 <= 1'b0;
        end else begin
            cdcbus_req_s1 <= cdcbus_req;
            cdcbus_req_s2 <= cdcbus_req_s1;
            if (cdcbus_req_s2 != cdcbus_ack) begin
                dst_data   <= cdcbus_hold;
                cdcbus_ack <= cdcbus_req_s2;
            end
        end
    end

endmodule
