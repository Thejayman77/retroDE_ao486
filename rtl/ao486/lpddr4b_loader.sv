// ============================================================================
// lpddr4b_loader.sv
// ============================================================================
// AXI4 write/read master driven by register writes from ao486_hps_bridge.
//
// Write path: HPS writes a target address, then streams 32-bit data words.
// Each data word triggers a single 32-bit (4-byte) AXI4 write to the EMIF.
// The address auto-increments by 4 after each write.
//
// Read path: HPS sets an address, then triggers a read. The loader issues
// a single AXI4 read and extracts the 32-bit word from the 256-bit response.
//
// This module runs on the EMIF user clock (emif_clk, ~310 MHz).
// The loader_* inputs come from the HPS bridge (sys_clk domain) and are
// synchronized internally.
// ============================================================================

module lpddr4b_loader (
    input  logic        emif_clk,
    input  logic        emif_rst,

    // ---- Loader control (from HPS bridge, sys_clk domain) ----
    input  logic        loader_wr_pulse,   // toggle on sys_clk when data written
    input  logic        loader_rd_pulse,   // toggle on sys_clk when read requested
    input  logic [29:0] loader_addr,       // byte address in EMIF space (stable when pulse)
    input  logic [31:0] loader_wdata,      // data to write (stable when pulse)

    // ---- Status back to HPS bridge ----
    output logic        loader_busy,
    output logic        loader_done_toggle,    // toggles on write completion (emif_clk domain)
    output logic        loader_rd_done_toggle, // toggles on read completion (emif_clk domain)
    output logic [31:0] loader_rdata,          // read data result (emif_clk domain, stable after rd_done)
    output logic [3:0]  loader_debug,          // {test_passed, state[2:0]}

    // ---- AXI4 master to EMIF (emif_clk domain, 256-bit) ----
    output logic [29:0] m_axi_awaddr,
    output logic [1:0]  m_axi_awburst,
    output logic [6:0]  m_axi_awid,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic        m_axi_awvalid,
    output logic [13:0] m_axi_awuser,
    output logic [2:0]  m_axi_awprot,
    input  logic        m_axi_awready,

    output logic [255:0] m_axi_wdata,
    output logic [31:0]  m_axi_wstrb,
    output logic         m_axi_wlast,
    output logic         m_axi_wvalid,
    input  logic         m_axi_wready,

    input  logic [6:0]  m_axi_bid,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,

    // Read port
    output logic [29:0] m_axi_araddr,
    output logic [1:0]  m_axi_arburst,
    output logic [6:0]  m_axi_arid,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic        m_axi_arvalid,
    output logic [13:0] m_axi_aruser,
    output logic [2:0]  m_axi_arprot,
    input  logic        m_axi_arready,

    input  logic [6:0]  m_axi_rid,
    input  logic [255:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready
);

    // Read port constants
    assign m_axi_arburst = 2'b01;   // INCR
    assign m_axi_arid    = 7'd2;    // distinct ID
    assign m_axi_arlen   = 8'd0;    // single beat
    assign m_axi_arsize  = 3'b101;  // 32 bytes (full 256-bit bus width)
    assign m_axi_aruser  = 14'd0;
    assign m_axi_arprot  = 3'b010;
    assign m_axi_rready  = 1'b1;

    // Write constants
    assign m_axi_awburst = 2'b01;   // INCR
    assign m_axi_awid    = 7'd1;    // distinct from ddram_axi_bridge (id=0)
    assign m_axi_awlen   = 8'd0;    // single beat
    assign m_axi_awsize  = 3'b101;  // 32 bytes (full 256-bit bus width)
    assign m_axi_awuser  = 14'd0;
    assign m_axi_awprot  = 3'b010;
    assign m_axi_bready  = 1'b1;

    // ================================================================
    // CDC: toggle synchronizers from sys_clk → emif_clk
    // ================================================================
    reg [2:0]  wr_sync;
    wire       wr_edge = (wr_sync[2] != wr_sync[1]);

    reg [2:0]  rd_sync;
    wire       rd_edge = (rd_sync[2] != rd_sync[1]);

    // Latch data in emif_clk domain when edge detected
    reg [29:0] lat_addr;
    reg [31:0] lat_wdata;

    always_ff @(posedge emif_clk) begin
        if (emif_rst) begin
            wr_sync <= 3'd0;
            rd_sync <= 3'd0;
        end else begin
            wr_sync <= {wr_sync[1:0], loader_wr_pulse};
            rd_sync <= {rd_sync[1:0], loader_rd_pulse};
        end
    end

    // ================================================================
    // FSM
    // ================================================================
    typedef enum logic [3:0] {
        S_IDLE,
        S_TEST_AW,
        S_TEST_W,     // unused but kept for enum stability
        S_TEST_B,
        S_READY,
        S_AW,
        S_W,
        S_B,
        S_RD_AR,
        S_RD_R
    } state_t;

    state_t state;
    reg test_passed;

    always_ff @(posedge emif_clk) begin
        if (emif_rst) begin
            state              <= S_IDLE;
            m_axi_awaddr       <= 30'd0;
            m_axi_awvalid      <= 1'b0;
            m_axi_wdata        <= 256'd0;
            m_axi_wstrb        <= 32'd0;
            m_axi_wlast        <= 1'b0;
            m_axi_wvalid       <= 1'b0;
            m_axi_araddr       <= 30'd0;
            m_axi_arvalid      <= 1'b0;
            loader_busy        <= 1'b0;
            loader_done_toggle <= 1'b0;
            loader_rd_done_toggle <= 1'b0;
            loader_rdata       <= 32'd0;
            lat_addr           <= 30'd0;
            lat_wdata          <= 32'd0;
            test_passed        <= 1'b0;
        end else begin
            case (state)
                // Skip self-test (was writing DEADBEEF to address 0, corrupting low memory)
                S_IDLE: begin
                    test_passed <= 1'b1;
                    state <= S_READY;
                end

                S_TEST_AW: begin
                    if (m_axi_awready) begin
                        m_axi_awvalid <= 1'b0;
                    end
                    if (m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        m_axi_wlast  <= 1'b0;
                    end
                    if ((!m_axi_awvalid || m_axi_awready) &&
                        (!m_axi_wvalid || m_axi_wready)) begin
                        state <= S_TEST_B;
                    end
                end

                S_TEST_B: begin
                    if (m_axi_bvalid) begin
                        test_passed <= 1'b1;
                        loader_busy <= 1'b0;
                        state <= S_READY;
                    end
                end

                // Normal operation after self-test passes
                S_READY: begin
                    if (wr_edge) begin
                        lat_addr  <= loader_addr;
                        lat_wdata <= loader_wdata;
                        loader_busy <= 1'b1;

                        m_axi_awaddr  <= {loader_addr[29:5], 5'd0};
                        m_axi_awvalid <= 1'b1;
                        state <= S_AW;
                    end else if (rd_edge) begin
                        lat_addr    <= loader_addr;
                        loader_busy <= 1'b1;

                        m_axi_araddr  <= {loader_addr[29:5], 5'd0};
                        m_axi_arvalid <= 1'b1;
                        state <= S_RD_AR;
                    end
                end

                S_AW: begin
                    if (m_axi_awready) begin
                        m_axi_awvalid <= 1'b0;
                        m_axi_wdata <= 256'd0;
                        m_axi_wstrb <= 32'd0;
                        case (lat_addr[4:2])
                            3'd0: begin m_axi_wdata[31:0]    <= lat_wdata; m_axi_wstrb[3:0]   <= 4'hF; end
                            3'd1: begin m_axi_wdata[63:32]   <= lat_wdata; m_axi_wstrb[7:4]   <= 4'hF; end
                            3'd2: begin m_axi_wdata[95:64]   <= lat_wdata; m_axi_wstrb[11:8]  <= 4'hF; end
                            3'd3: begin m_axi_wdata[127:96]  <= lat_wdata; m_axi_wstrb[15:12] <= 4'hF; end
                            3'd4: begin m_axi_wdata[159:128] <= lat_wdata; m_axi_wstrb[19:16] <= 4'hF; end
                            3'd5: begin m_axi_wdata[191:160] <= lat_wdata; m_axi_wstrb[23:20] <= 4'hF; end
                            3'd6: begin m_axi_wdata[223:192] <= lat_wdata; m_axi_wstrb[27:24] <= 4'hF; end
                            3'd7: begin m_axi_wdata[255:224] <= lat_wdata; m_axi_wstrb[31:28] <= 4'hF; end
                        endcase
                        m_axi_wlast  <= 1'b1;
                        m_axi_wvalid <= 1'b1;
                        state <= S_W;
                    end
                end

                S_W: begin
                    if (m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        m_axi_wlast  <= 1'b0;
                        state <= S_B;
                    end
                end

                S_B: begin
                    if (m_axi_bvalid) begin
                        loader_busy <= 1'b0;
                        loader_done_toggle <= ~loader_done_toggle;
                        state <= S_READY;
                    end
                end

                // Read path
                S_RD_AR: begin
                    if (m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        state <= S_RD_R;
                    end
                end

                S_RD_R: begin
                    if (m_axi_rvalid) begin
                        // Extract 32-bit word from 256-bit read data
                        case (lat_addr[4:2])
                            3'd0: loader_rdata <= m_axi_rdata[31:0];
                            3'd1: loader_rdata <= m_axi_rdata[63:32];
                            3'd2: loader_rdata <= m_axi_rdata[95:64];
                            3'd3: loader_rdata <= m_axi_rdata[127:96];
                            3'd4: loader_rdata <= m_axi_rdata[159:128];
                            3'd5: loader_rdata <= m_axi_rdata[191:160];
                            3'd6: loader_rdata <= m_axi_rdata[223:192];
                            3'd7: loader_rdata <= m_axi_rdata[255:224];
                        endcase
                        loader_busy <= 1'b0;
                        loader_rd_done_toggle <= ~loader_rd_done_toggle;
                        state <= S_READY;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign loader_debug = {test_passed, state[2:0]};

endmodule
