// ============================================================================
// axi_fb_arbiter.sv
//
// Simple 2:1 AXI4 arbiter for sharing the EMIF port between the ao486 CPU
// (ddram_axi_bridge) and the VGA framebuffer (vga_fb_ddr) during runtime.
//
// Arbitration: CPU has priority. Read and write channels are independently
// arbitrated. Both masters use single-beat AXI4 transfers (ARLEN=0, AWLEN=0).
//
// core_rst: synchronous reset driven by ao486 core reset (synced to emif_clk).
//           Forces grant release when the CPU bridge resets mid-transaction,
//           preventing permanent grant lock-up on reboot.
//
// Watchdog: if a grant is held for >1024 cycles (~3.3 µs @ 310 MHz) without
//           the expected response, force-release it. This catches any EMIF
//           stall, timing glitch, or protocol mismatch that would otherwise
//           permanently hang the arbiter.
//
// All ports operate in the same clock domain (emif_clk).
// ============================================================================

module axi_fb_arbiter (
    input  logic        clk,
    input  logic        rst,        // EMIF reset (power-on / calibration)
    input  logic        core_rst,   // ao486 core reset (synced to emif_clk)

    // ---- Port 0: CPU (ddram_axi_bridge) — higher priority ----
    input  logic [29:0] s0_awaddr,
    input  logic [1:0]  s0_awburst,
    input  logic [6:0]  s0_awid,
    input  logic [7:0]  s0_awlen,
    input  logic [2:0]  s0_awsize,
    input  logic        s0_awvalid,
    output logic        s0_awready,
    input  logic [255:0] s0_wdata,
    input  logic [31:0] s0_wstrb,
    input  logic        s0_wlast,
    input  logic        s0_wvalid,
    output logic        s0_wready,
    output logic [6:0]  s0_bid,
    output logic [1:0]  s0_bresp,
    output logic        s0_bvalid,
    input  logic        s0_bready,
    input  logic [29:0] s0_araddr,
    input  logic [1:0]  s0_arburst,
    input  logic [6:0]  s0_arid,
    input  logic [7:0]  s0_arlen,
    input  logic [2:0]  s0_arsize,
    input  logic        s0_arvalid,
    output logic        s0_arready,
    output logic [6:0]  s0_rid,
    output logic [255:0] s0_rdata,
    output logic [1:0]  s0_rresp,
    output logic        s0_rlast,
    output logic        s0_rvalid,
    input  logic        s0_rready,

    // ---- Port 1: VGA framebuffer — lower priority ----
    input  logic [29:0] s1_awaddr,
    input  logic [1:0]  s1_awburst,
    input  logic [6:0]  s1_awid,
    input  logic [7:0]  s1_awlen,
    input  logic [2:0]  s1_awsize,
    input  logic        s1_awvalid,
    output logic        s1_awready,
    input  logic [255:0] s1_wdata,
    input  logic [31:0] s1_wstrb,
    input  logic        s1_wlast,
    input  logic        s1_wvalid,
    output logic        s1_wready,
    output logic [6:0]  s1_bid,
    output logic [1:0]  s1_bresp,
    output logic        s1_bvalid,
    input  logic        s1_bready,
    input  logic [29:0] s1_araddr,
    input  logic [1:0]  s1_arburst,
    input  logic [6:0]  s1_arid,
    input  logic [7:0]  s1_arlen,
    input  logic [2:0]  s1_arsize,
    input  logic        s1_arvalid,
    output logic        s1_arready,
    output logic [6:0]  s1_rid,
    output logic [255:0] s1_rdata,
    output logic [1:0]  s1_rresp,
    output logic        s1_rlast,
    output logic        s1_rvalid,
    input  logic        s1_rready,

    // ---- Output to EMIF (via emif_axi_mux port B) ----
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
    output logic        m_rready,

    // ---- Debug outputs ----
    output logic [1:0]  dbg_wr_grant,
    output logic [1:0]  dbg_rd_grant
);

    wire any_rst = rst || core_rst;

    // ================================================================
    // Write channel arbitration
    // ================================================================
    // wr_grant: 0 = idle, 1 = port 0 (CPU), 2 = port 1 (VGA FB)
    reg [1:0] wr_grant = 2'd0;

    // Watchdog: force-release grant if held too long without B response
    reg [10:0] wr_watchdog = 11'd0;
    wire wr_watchdog_expired = wr_watchdog[10]; // 1024 cycles ~ 3.3 µs @ 310 MHz

    always_ff @(posedge clk) begin
        if (any_rst) begin
            wr_grant    <= 2'd0;
            wr_watchdog <= 11'd0;
        end else begin
            case (wr_grant)
                2'd0: begin
                    wr_watchdog <= 11'd0;
                    // Idle — grant to whoever is requesting (CPU priority)
                    if (s0_awvalid)
                        wr_grant <= 2'd1;
                    else if (s1_awvalid)
                        wr_grant <= 2'd2;
                end
                2'd1: begin
                    // CPU owns write channel — release after B handshake or watchdog
                    if ((m_bvalid && s0_bready) || wr_watchdog_expired)  begin
                        wr_grant    <= 2'd0;
                        wr_watchdog <= 11'd0;
                    end else begin
                        wr_watchdog <= wr_watchdog + 11'd1;
                    end
                end
                2'd2: begin
                    // VGA FB owns write channel — release after B handshake or watchdog
                    if ((m_bvalid && s1_bready) || wr_watchdog_expired) begin
                        wr_grant    <= 2'd0;
                        wr_watchdog <= 11'd0;
                    end else begin
                        wr_watchdog <= wr_watchdog + 11'd1;
                    end
                end
                default: begin
                    wr_grant    <= 2'd0;
                    wr_watchdog <= 11'd0;
                end
            endcase
        end
    end

    // AW channel mux
    assign m_awaddr  = (wr_grant == 2'd2) ? s1_awaddr  : s0_awaddr;
    assign m_awburst = (wr_grant == 2'd2) ? s1_awburst : s0_awburst;
    assign m_awid    = (wr_grant == 2'd2) ? s1_awid    : s0_awid;
    assign m_awlen   = (wr_grant == 2'd2) ? s1_awlen   : s0_awlen;
    assign m_awsize  = (wr_grant == 2'd2) ? s1_awsize  : s0_awsize;
    assign m_awvalid = (wr_grant == 2'd1) ? s0_awvalid :
                       (wr_grant == 2'd2) ? s1_awvalid : 1'b0;
    assign s0_awready = (wr_grant == 2'd1) ? m_awready : 1'b0;
    assign s1_awready = (wr_grant == 2'd2) ? m_awready : 1'b0;

    // W channel mux (follows AW grant)
    assign m_wdata  = (wr_grant == 2'd2) ? s1_wdata  : s0_wdata;
    assign m_wstrb  = (wr_grant == 2'd2) ? s1_wstrb  : s0_wstrb;
    assign m_wlast  = (wr_grant == 2'd2) ? s1_wlast  : s0_wlast;
    assign m_wvalid = (wr_grant == 2'd1) ? s0_wvalid :
                      (wr_grant == 2'd2) ? s1_wvalid : 1'b0;
    assign s0_wready = (wr_grant == 2'd1) ? m_wready : 1'b0;
    assign s1_wready = (wr_grant == 2'd2) ? m_wready : 1'b0;

    // B channel demux
    // When grant is idle (0) or expired, tie bready high to drain any
    // stale EMIF response that arrived after the grant was force-released.
    assign s0_bid    = m_bid;
    assign s1_bid    = m_bid;
    assign s0_bresp  = m_bresp;
    assign s1_bresp  = m_bresp;
    assign s0_bvalid = (wr_grant == 2'd1) ? m_bvalid : 1'b0;
    assign s1_bvalid = (wr_grant == 2'd2) ? m_bvalid : 1'b0;
    assign m_bready  = (wr_grant == 2'd1) ? s0_bready :
                       (wr_grant == 2'd2) ? s1_bready : 1'b1;
                       // ^^^ idle: bready=1 drains any stale/late EMIF bvalid

    // ================================================================
    // Read channel arbitration
    // ================================================================
    reg [1:0] rd_grant = 2'd0;

    reg [10:0] rd_watchdog = 11'd0;
    wire rd_watchdog_expired = rd_watchdog[10];

    always_ff @(posedge clk) begin
        if (any_rst) begin
            rd_grant    <= 2'd0;
            rd_watchdog <= 11'd0;
        end else begin
            case (rd_grant)
                2'd0: begin
                    rd_watchdog <= 11'd0;
                    if (s0_arvalid)
                        rd_grant <= 2'd1;
                    else if (s1_arvalid)
                        rd_grant <= 2'd2;
                end
                2'd1: begin
                    if ((m_rvalid && m_rlast && s0_rready) || rd_watchdog_expired) begin
                        rd_grant    <= 2'd0;
                        rd_watchdog <= 11'd0;
                    end else begin
                        rd_watchdog <= rd_watchdog + 11'd1;
                    end
                end
                2'd2: begin
                    if ((m_rvalid && m_rlast && s1_rready) || rd_watchdog_expired) begin
                        rd_grant    <= 2'd0;
                        rd_watchdog <= 11'd0;
                    end else begin
                        rd_watchdog <= rd_watchdog + 11'd1;
                    end
                end
                default: begin
                    rd_grant    <= 2'd0;
                    rd_watchdog <= 11'd0;
                end
            endcase
        end
    end

    // AR channel mux
    assign m_araddr  = (rd_grant == 2'd2) ? s1_araddr  : s0_araddr;
    assign m_arburst = (rd_grant == 2'd2) ? s1_arburst : s0_arburst;
    assign m_arid    = (rd_grant == 2'd2) ? s1_arid    : s0_arid;
    assign m_arlen   = (rd_grant == 2'd2) ? s1_arlen   : s0_arlen;
    assign m_arsize  = (rd_grant == 2'd2) ? s1_arsize  : s0_arsize;
    assign m_arvalid = (rd_grant == 2'd1) ? s0_arvalid :
                       (rd_grant == 2'd2) ? s1_arvalid : 1'b0;
    assign s0_arready = (rd_grant == 2'd1) ? m_arready : 1'b0;
    assign s1_arready = (rd_grant == 2'd2) ? m_arready : 1'b0;

    // R channel demux
    // When grant is idle (0), tie rready high to drain stale responses.
    assign s0_rid    = m_rid;
    assign s1_rid    = m_rid;
    assign s0_rdata  = m_rdata;
    assign s1_rdata  = m_rdata;
    assign s0_rresp  = m_rresp;
    assign s1_rresp  = m_rresp;
    assign s0_rlast  = m_rlast;
    assign s1_rlast  = m_rlast;
    assign s0_rvalid = (rd_grant == 2'd1) ? m_rvalid : 1'b0;
    assign s1_rvalid = (rd_grant == 2'd2) ? m_rvalid : 1'b0;
    assign m_rready  = (rd_grant == 2'd1) ? s0_rready :
                       (rd_grant == 2'd2) ? s1_rready : 1'b1;
                       // ^^^ idle: rready=1 drains any stale/late EMIF rvalid

    // Debug
    assign dbg_wr_grant = wr_grant;
    assign dbg_rd_grant = rd_grant;

endmodule
