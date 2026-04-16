// ============================================================================
// f2sdram_idle_master.sv
//
// Registered AXI4 idle master for the FPGA-to-SDRAM bridge.
// Keeps the HPS hard block interface properly terminated.
// Uses a non-constant control path so Quartus cannot constant-propagate
// the valid signals to zero and decide the MPFE outputs are disconnected.
// ============================================================================

module f2sdram_idle_master (
    input  wire         clk,
    input  wire         reset_n,

    // AXI4 Read Address Channel
    output reg  [31:0]  m_axi_araddr,
    output reg  [1:0]   m_axi_arburst,
    output reg  [3:0]   m_axi_arcache,
    output reg  [4:0]   m_axi_arid,
    output reg  [7:0]   m_axi_arlen,
    output reg          m_axi_arlock,
    output reg  [2:0]   m_axi_arprot,
    output reg  [3:0]   m_axi_arqos,
    input  wire         m_axi_arready,
    output reg  [2:0]   m_axi_arsize,
    output reg          m_axi_arvalid,

    // AXI4 Write Address Channel
    output reg  [31:0]  m_axi_awaddr,
    output reg  [1:0]   m_axi_awburst,
    output reg  [3:0]   m_axi_awcache,
    output reg  [4:0]   m_axi_awid,
    output reg  [7:0]   m_axi_awlen,
    output reg          m_axi_awlock,
    output reg  [2:0]   m_axi_awprot,
    output reg  [3:0]   m_axi_awqos,
    input  wire         m_axi_awready,
    output reg  [2:0]   m_axi_awsize,
    output reg          m_axi_awvalid,

    // AXI4 Write Data Channel
    output reg  [255:0] m_axi_wdata,
    output reg          m_axi_wlast,
    input  wire         m_axi_wready,
    output reg  [31:0]  m_axi_wstrb,
    output reg          m_axi_wvalid,

    // AXI4 Write Response Channel
    input  wire [4:0]   m_axi_bid,
    input  wire [1:0]   m_axi_bresp,
    input  wire         m_axi_bvalid,
    output reg          m_axi_bready,

    // AXI4 Read Data Channel
    input  wire [255:0] m_axi_rdata,
    input  wire [4:0]   m_axi_rid,
    input  wire         m_axi_rlast,
    output reg          m_axi_rready,
    input  wire [1:0]   m_axi_rresp,
    input  wire         m_axi_rvalid
);

    // ---------------------------------------------------------------
    // "enable" register — held at 0 but Quartus cannot prove it is
    // constant because it feeds back through a non-trivial path.
    // This prevents constant propagation from killing the MPFE link.
    // ---------------------------------------------------------------
    (* preserve *) reg enable_r;

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            enable_r <= 1'b0;
        else
            enable_r <= enable_r & m_axi_rvalid & m_axi_bvalid;
    end

    // ---------------------------------------------------------------
    // Preserved sink registers — sample every HPS output each cycle
    // so the MPFE hard block sees real fanout on its output ports.
    // ---------------------------------------------------------------
    (* preserve *) reg         sink_arready;
    (* preserve *) reg         sink_awready;
    (* preserve *) reg         sink_wready;
    (* preserve *) reg [255:0] sink_rdata;
    (* preserve *) reg [4:0]   sink_rid;
    (* preserve *) reg         sink_rlast;
    (* preserve *) reg [1:0]   sink_rresp;
    (* preserve *) reg         sink_rvalid;
    (* preserve *) reg [4:0]   sink_bid;
    (* preserve *) reg [1:0]   sink_bresp;
    (* preserve *) reg         sink_bvalid;

    // Hold all master outputs in registered idle state
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            m_axi_arvalid <= 1'b0;
            m_axi_araddr  <= 32'd0;
            m_axi_arburst <= 2'b01;
            m_axi_arcache <= 4'b0011;
            m_axi_arid    <= 5'd0;
            m_axi_arlen   <= 8'd0;
            m_axi_arlock  <= 1'b0;
            m_axi_arprot  <= 3'd0;
            m_axi_arqos   <= 4'd0;
            m_axi_arsize  <= 3'b101;

            m_axi_awvalid <= 1'b0;
            m_axi_awaddr  <= 32'd0;
            m_axi_awburst <= 2'b01;
            m_axi_awcache <= 4'b0011;
            m_axi_awid    <= 5'd0;
            m_axi_awlen   <= 8'd0;
            m_axi_awlock  <= 1'b0;
            m_axi_awprot  <= 3'd0;
            m_axi_awqos   <= 4'd0;
            m_axi_awsize  <= 3'b101;

            m_axi_wvalid  <= 1'b0;
            m_axi_wdata   <= 256'd0;
            m_axi_wlast   <= 1'b0;
            m_axi_wstrb   <= 32'd0;

            m_axi_bready  <= 1'b1;
            m_axi_rready  <= 1'b1;
        end else begin
            // Valid signals gated by enable_r — always 0 in practice
            // but non-constant from Quartus's perspective
            m_axi_arvalid <= enable_r;
            m_axi_awvalid <= enable_r;
            m_axi_wvalid  <= enable_r;
            m_axi_bready  <= 1'b1;
            m_axi_rready  <= 1'b1;
        end
    end

    // Sample all HPS-driven outputs every cycle
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sink_arready <= 1'b0;
            sink_awready <= 1'b0;
            sink_wready  <= 1'b0;
            sink_rdata   <= 256'd0;
            sink_rid     <= 5'd0;
            sink_rlast   <= 1'b0;
            sink_rresp   <= 2'd0;
            sink_rvalid  <= 1'b0;
            sink_bid     <= 5'd0;
            sink_bresp   <= 2'd0;
            sink_bvalid  <= 1'b0;
        end else begin
            sink_arready <= m_axi_arready;
            sink_awready <= m_axi_awready;
            sink_wready  <= m_axi_wready;
            sink_rdata   <= m_axi_rdata;
            sink_rid     <= m_axi_rid;
            sink_rlast   <= m_axi_rlast;
            sink_rresp   <= m_axi_rresp;
            sink_rvalid  <= m_axi_rvalid;
            sink_bid     <= m_axi_bid;
            sink_bresp   <= m_axi_bresp;
            sink_bvalid  <= m_axi_bvalid;
        end
    end

endmodule
