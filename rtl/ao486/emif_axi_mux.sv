// ============================================================================
// emif_axi_mux.sv
// ============================================================================
// 2:1 AXI4 multiplexer for the FPGA LPDDR4B EMIF slave port.
//
// sel=0 (boot): Port A — lpddr4b_loader (HPS writes BIOS into EMIF)
// sel=1 (run):  Port B — ddram_axi_bridge (ao486 runtime memory access)
//
// Write channel: hard mux — Port A during boot, Port B during runtime.
// Read channel:  arbitrated — Port B has priority, but Port A can read
//                when B's read channel is idle (for HPS diagnostic reads).
// ============================================================================

module emif_axi_mux (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        sel,    // 0=loader (port A), 1=ao486 (port B)

    // ---- Port A: loader (256-bit AXI4 master) ----
    input  logic [29:0] a_awaddr,
    input  logic [1:0]  a_awburst,
    input  logic [6:0]  a_awid,
    input  logic [7:0]  a_awlen,
    input  logic [2:0]  a_awsize,
    input  logic        a_awvalid,
    output logic        a_awready,
    input  logic [255:0] a_wdata,
    input  logic [31:0] a_wstrb,
    input  logic        a_wlast,
    input  logic        a_wvalid,
    output logic        a_wready,
    output logic [6:0]  a_bid,
    output logic [1:0]  a_bresp,
    output logic        a_bvalid,
    input  logic        a_bready,
    input  logic [29:0] a_araddr,
    input  logic [1:0]  a_arburst,
    input  logic [6:0]  a_arid,
    input  logic [7:0]  a_arlen,
    input  logic [2:0]  a_arsize,
    input  logic        a_arvalid,
    output logic        a_arready,
    output logic [6:0]  a_rid,
    output logic [255:0] a_rdata,
    output logic [1:0]  a_rresp,
    output logic        a_rlast,
    output logic        a_rvalid,
    input  logic        a_rready,

    // ---- Port B: ao486 ddram_axi_bridge (256-bit AXI4 master) ----
    input  logic [29:0] b_awaddr,
    input  logic [1:0]  b_awburst,
    input  logic [6:0]  b_awid,
    input  logic [7:0]  b_awlen,
    input  logic [2:0]  b_awsize,
    input  logic        b_awvalid,
    output logic        b_awready,
    input  logic [255:0] b_wdata,
    input  logic [31:0] b_wstrb,
    input  logic        b_wlast,
    input  logic        b_wvalid,
    output logic        b_wready,
    output logic [6:0]  b_bid,
    output logic [1:0]  b_bresp,
    output logic        b_bvalid,
    input  logic        b_bready,
    input  logic [29:0] b_araddr,
    input  logic [1:0]  b_arburst,
    input  logic [6:0]  b_arid,
    input  logic [7:0]  b_arlen,
    input  logic [2:0]  b_arsize,
    input  logic        b_arvalid,
    output logic        b_arready,
    output logic [6:0]  b_rid,
    output logic [255:0] b_rdata,
    output logic [1:0]  b_rresp,
    output logic        b_rlast,
    output logic        b_rvalid,
    input  logic        b_rready,

    // ---- EMIF slave port ----
    output logic [29:0] m_awaddr,
    output logic [1:0]  m_awburst,
    output logic [6:0]  m_awid,
    output logic [7:0]  m_awlen,
    output logic [2:0]  m_awsize,
    output logic        m_awvalid,
    input  logic        m_awready,
    output logic [255:0] m_wdata,
    output logic [31:0] m_wstrb,
    output logic        m_wlast,
    output logic        m_wvalid,
    input  logic        m_wready,
    input  logic [6:0]  m_bid,
    input  logic [1:0]  m_bresp,
    input  logic        m_bvalid,
    output logic        m_bready,
    output logic [29:0] m_araddr,
    output logic [1:0]  m_arburst,
    output logic [6:0]  m_arid,
    output logic [7:0]  m_arlen,
    output logic [2:0]  m_arsize,
    output logic        m_arvalid,
    input  logic        m_arready,
    input  logic [6:0]  m_rid,
    input  logic [255:0] m_rdata,
    input  logic [1:0]  m_rresp,
    input  logic        m_rlast,
    input  logic        m_rvalid,
    output logic        m_rready
);

    // ================================================================
    // Write channels — hard mux, unchanged from original
    // ================================================================

    // Write address channel
    assign m_awaddr  = sel ? b_awaddr  : a_awaddr;
    assign m_awburst = sel ? b_awburst : a_awburst;
    assign m_awid    = sel ? b_awid    : a_awid;
    assign m_awlen   = sel ? b_awlen   : a_awlen;
    assign m_awsize  = sel ? b_awsize  : a_awsize;
    assign m_awvalid = sel ? b_awvalid : a_awvalid;
    assign a_awready = sel ? 1'b0 : m_awready;
    assign b_awready = sel ? m_awready : 1'b0;

    // Write data channel
    assign m_wdata  = sel ? b_wdata  : a_wdata;
    assign m_wstrb  = sel ? b_wstrb  : a_wstrb;
    assign m_wlast  = sel ? b_wlast  : a_wlast;
    assign m_wvalid = sel ? b_wvalid : a_wvalid;
    assign a_wready = sel ? 1'b0 : m_wready;
    assign b_wready = sel ? m_wready : 1'b0;

    // Write response channel
    assign a_bid    = m_bid;
    assign b_bid    = m_bid;
    assign a_bresp  = m_bresp;
    assign b_bresp  = m_bresp;
    assign a_bvalid = sel ? 1'b0 : m_bvalid;
    assign b_bvalid = sel ? m_bvalid : 1'b0;
    assign m_bready = sel ? b_bready : a_bready;

    // ================================================================
    // Read channels — arbitrated when sel=1
    // ================================================================
    // Port B has priority.  Port A can read only when B's read channel
    // is completely idle (no arvalid, no in-flight read).
    // During boot (sel=0): Port A owns everything (original behavior).

    localparam [1:0] RD_IDLE   = 2'd0,
                     RD_PORT_A = 2'd1,
                     RD_PORT_B = 2'd2;

    reg [1:0] rd_state   = RD_IDLE;
    reg       rd_ar_done = 1'b0;   // address phase accepted, data pending

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_state   <= RD_IDLE;
            rd_ar_done <= 1'b0;
        end else begin
            case (rd_state)
                RD_IDLE: begin
                    if (sel) begin
                        // B has priority
                        if (b_arvalid) begin
                            rd_state   <= RD_PORT_B;
                            rd_ar_done <= m_arready;  // might accept immediately
                        end else if (a_arvalid) begin
                            rd_state   <= RD_PORT_A;
                            rd_ar_done <= m_arready;
                        end
                    end
                    // sel=0: stay in IDLE, hard-mux handles Port A
                end

                RD_PORT_A: begin
                    // Track address acceptance
                    if (!rd_ar_done && a_arvalid && m_arready)
                        rd_ar_done <= 1'b1;
                    // A dropped request before acceptance — release channel
                    if (!rd_ar_done && !a_arvalid) begin
                        rd_state   <= RD_IDLE;
                        rd_ar_done <= 1'b0;
                    end
                    // Read data complete — return to idle
                    if (rd_ar_done && m_rvalid && m_rlast && a_rready) begin
                        rd_state   <= RD_IDLE;
                        rd_ar_done <= 1'b0;
                    end
                end

                RD_PORT_B: begin
                    if (!rd_ar_done && b_arvalid && m_arready)
                        rd_ar_done <= 1'b1;
                    if (!rd_ar_done && !b_arvalid) begin
                        rd_state   <= RD_IDLE;
                        rd_ar_done <= 1'b0;
                    end
                    if (rd_ar_done && m_rvalid && m_rlast && b_rready) begin
                        rd_state   <= RD_IDLE;
                        rd_ar_done <= 1'b0;
                    end
                end

                default: begin
                    rd_state   <= RD_IDLE;
                    rd_ar_done <= 1'b0;
                end
            endcase
        end
    end

    // Combinational routing select for read channel
    // route_a_rd = 1 when Port A should be connected to EMIF read channel
    wire route_a_rd = !sel ||
                      (rd_state == RD_PORT_A) ||
                      (rd_state == RD_IDLE && sel && !b_arvalid && a_arvalid);

    // Read address channel
    assign m_araddr  = route_a_rd ? a_araddr  : b_araddr;
    assign m_arburst = route_a_rd ? a_arburst : b_arburst;
    assign m_arid    = route_a_rd ? a_arid    : b_arid;
    assign m_arlen   = route_a_rd ? a_arlen   : b_arlen;
    assign m_arsize  = route_a_rd ? a_arsize  : b_arsize;

    // Block new AR requests once address is accepted (data phase pending)
    assign m_arvalid = (sel && rd_ar_done) ? 1'b0 :
                       route_a_rd ? a_arvalid : b_arvalid;
    assign a_arready = (sel && rd_ar_done) ? 1'b0 :
                       route_a_rd ? m_arready : 1'b0;
    assign b_arready = (sel && rd_ar_done) ? 1'b0 :
                       route_a_rd ? 1'b0 : m_arready;

    // Read data channel — broadcast data, route valid/ready
    assign a_rid    = m_rid;
    assign b_rid    = m_rid;
    assign a_rdata  = m_rdata;
    assign b_rdata  = m_rdata;
    assign a_rresp  = m_rresp;
    assign b_rresp  = m_rresp;
    assign a_rlast  = m_rlast;
    assign b_rlast  = m_rlast;
    assign a_rvalid = route_a_rd ? m_rvalid : 1'b0;
    assign b_rvalid = route_a_rd ? 1'b0 : m_rvalid;
    assign m_rready = route_a_rd ? a_rready : b_rready;

endmodule
