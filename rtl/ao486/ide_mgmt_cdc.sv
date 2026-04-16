// ============================================================================
// ide_mgmt_cdc.sv
//
// Toggle-based CDC bridge for the ao486 management interface.
// Transfers mgmt_write/mgmt_read transactions from the HPS bridge clock
// domain (sys_clk) to the ao486 core clock domain (ao486_clk).
//
// Protocol: HPS flips wr_toggle or rd_toggle with stable addr/wdata.
// This module detects the edge in ao486_clk, issues a 1-cycle mgmt pulse,
// then flips the ack toggle back. The bridge polls pending flags to know
// when the transaction is done.
//
// This is address-agnostic: system.v routes the transaction to IDE, FDD,
// RTC, or other management targets based on mgmt_address.
// ============================================================================

module ide_mgmt_cdc (
    input  logic        ao486_clk,
    input  logic        ao486_rst,

    // ---- From HPS bridge (sys_clk domain, directly connected) ----
    input  logic        mgmt_wr_toggle,
    input  logic        mgmt_rd_toggle,
    input  logic [15:0] mgmt_addr_in,       // stable before toggle flips
    input  logic [15:0] mgmt_wdata_in,      // stable before toggle flips

    // ---- Back to HPS bridge (directly connected, synced in bridge) ----
    output logic        mgmt_done_toggle,    // flips on write completion
    output logic        mgmt_rd_done_toggle, // flips on read completion
    output logic [15:0] mgmt_rdata_out,      // read result (stable after rd_done)

    // ---- To/from system.v management bus (ao486_clk domain) ----
    output logic [15:0] mgmt_address,
    output logic        mgmt_write,
    output logic [15:0] mgmt_writedata,
    output logic        mgmt_read,
    input  logic [15:0] mgmt_readdata
);

    // ================================================================
    // Toggle synchronizers (sys_clk → ao486_clk, 3-stage)
    // ================================================================
    reg [2:0] wr_sync = 3'b0;
    reg [2:0] rd_sync = 3'b0;

    wire wr_edge = (wr_sync[2] != wr_sync[1]);
    wire rd_edge = (rd_sync[2] != rd_sync[1]);

    // Synchronizers run continuously — NOT reset.
    // Resetting them would create phantom edges when the CDC exits reset
    // and re-samples HPS-side toggles that were not zeroed.
    always_ff @(posedge ao486_clk) begin
        wr_sync <= {wr_sync[1:0], mgmt_wr_toggle};
        rd_sync <= {rd_sync[1:0], mgmt_rd_toggle};
    end

    // ================================================================
    // FSM
    // ================================================================
    localparam S_IDLE       = 3'd0;
    localparam S_WR_PULSE   = 3'd1;  // assert mgmt_write for 1 cycle
    localparam S_WR_DONE    = 3'd2;  // deassert, toggle ack
    localparam S_RD_PULSE   = 3'd3;  // assert mgmt_read for 1 cycle
    localparam S_RD_WAIT    = 3'd4;  // mgmt_readdata settling (registered in ide.v)
    localparam S_RD_DONE    = 3'd5;  // capture readdata, deassert, toggle ack

    reg [2:0]  state = S_IDLE;
    reg [15:0] addr_lat;
    reg [15:0] wdata_lat;

    // Default outputs
    initial begin
        mgmt_done_toggle    = 1'b0;
        mgmt_rd_done_toggle = 1'b0;
        mgmt_rdata_out      = 16'd0;
        mgmt_address        = 16'd0;
        mgmt_write          = 1'b0;
        mgmt_writedata      = 16'd0;
        mgmt_read           = 1'b0;
    end

    always_ff @(posedge ao486_clk) begin
        if (ao486_rst) begin
            state               <= S_IDLE;
            mgmt_write          <= 1'b0;
            mgmt_read           <= 1'b0;
            // Ack in-flight transactions OR absorb new toggle edges that
            // arrive during reset.  Without the wr_edge/rd_edge terms a
            // write toggled by HPS while ao486_rst is high gets consumed
            // by the synchronizer but never acked, leaving wr_pending
            // stuck permanently.
            if (state == S_WR_PULSE || state == S_WR_DONE || wr_edge)
                mgmt_done_toggle <= ~mgmt_done_toggle;
            if (state == S_RD_PULSE || state == S_RD_WAIT || state == S_RD_DONE || rd_edge)
                mgmt_rd_done_toggle <= ~mgmt_rd_done_toggle;
        end else begin
            case (state)
                S_IDLE: begin
                    mgmt_write <= 1'b0;
                    mgmt_read  <= 1'b0;

                    if (wr_edge) begin
                        // Latch address and data (stable in sys_clk domain)
                        addr_lat  <= mgmt_addr_in;
                        wdata_lat <= mgmt_wdata_in;
                        // Drive mgmt bus
                        mgmt_address   <= mgmt_addr_in;
                        mgmt_writedata <= mgmt_wdata_in;
                        mgmt_write     <= 1'b1;
                        state          <= S_WR_PULSE;
                    end else if (rd_edge) begin
                        addr_lat       <= mgmt_addr_in;
                        mgmt_address   <= mgmt_addr_in;
                        mgmt_read      <= 1'b1;
                        state          <= S_RD_PULSE;
                    end
                end

                S_WR_PULSE: begin
                    // mgmt_write was high for 1 cycle; deassert now
                    // Falling edge triggers mgmt_cnt++ in ide.v
                    mgmt_write <= 1'b0;
                    state      <= S_WR_DONE;
                end

                S_WR_DONE: begin
                    // Toggle ack back to bridge
                    mgmt_done_toggle <= ~mgmt_done_toggle;
                    state            <= S_IDLE;
                end

                S_RD_PULSE: begin
                    // mgmt_read was high for 1 cycle
                    // mgmt_readdata in ide.v is registered: valid next cycle
                    mgmt_read <= 1'b0;
                    state     <= S_RD_WAIT;
                end

                S_RD_WAIT: begin
                    // mgmt_readdata is now valid (registered output from ide.v)
                    mgmt_rdata_out <= mgmt_readdata;
                    state          <= S_RD_DONE;
                end

                S_RD_DONE: begin
                    // Toggle ack back to bridge
                    mgmt_rd_done_toggle <= ~mgmt_rd_done_toggle;
                    state               <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
