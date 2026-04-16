// ============================================================================
// ddram_axi_bridge.sv
//
// Dual-clock bridge: converts MiSTer DDRAM interface (64-bit, ao486_clk) to
// AXI4 master for Agilex 5 EMIF (256-bit, emif_clk).
//
// DDRAM side runs on ddram_clk (ao486_clk, 90 MHz).
// AXI  side runs on axi_clk   (emif_clk, ~310 MHz).
//
// Uses a toggle-based handshake for requests and a dual-clock FIFO for
// read data return.
//
// DDRAM_ADDR is in 64-bit word units.
// AXI addresses are byte: axi_addr = {ddram_addr, 3'b000}.
// Direct mapping — LPDDR4B address space starts at 0.
//
// Full-width AXI transfers: ARSIZE/AWSIZE = 3'b101 (32 bytes per beat).
// Reads use single-beat (arlen=0) requests with lane extraction from 256-bit
// responses. Multi-word DDRAM bursts are served by issuing multiple AXI reads
// and extracting the appropriate 64-bit lanes from each 32-byte block.
// ============================================================================

module ddram_axi_bridge (
    // DDRAM clock domain (ao486_clk, 90 MHz)
    input  logic        ddram_clk,
    input  logic        ddram_rst,

    // AXI clock domain (emif_clk)
    input  logic        axi_clk,
    input  logic        axi_rst,

    // ----------------------------------------------------------------
    // DDRAM interface (ao486_clk domain, from system.v / L2 cache)
    // ----------------------------------------------------------------
    input  logic        ddram_rd,
    input  logic        ddram_we,
    input  logic [24:0] ddram_addr,
    input  logic [7:0]  ddram_burstcnt,
    input  logic [63:0] ddram_din,
    input  logic [7:0]  ddram_be,
    output logic        ddram_busy,
    output logic [63:0] ddram_dout,
    output logic        ddram_dout_ready,

    // ----------------------------------------------------------------
    // AXI4 Master interface (axi_clk domain, 256-bit)
    // ----------------------------------------------------------------
    output logic [29:0]  m_axi_araddr,
    output logic [1:0]   m_axi_arburst,
    output logic [3:0]   m_axi_arcache,
    output logic [6:0]   m_axi_arid,
    output logic [7:0]   m_axi_arlen,
    output logic         m_axi_arlock,
    output logic [2:0]   m_axi_arprot,
    output logic [3:0]   m_axi_arqos,
    output logic [2:0]   m_axi_arsize,
    output logic         m_axi_arvalid,
    input  logic         m_axi_arready,

    output logic [29:0]  m_axi_awaddr,
    output logic [1:0]   m_axi_awburst,
    output logic [3:0]   m_axi_awcache,
    output logic [6:0]   m_axi_awid,
    output logic [7:0]   m_axi_awlen,
    output logic         m_axi_awlock,
    output logic [2:0]   m_axi_awprot,
    output logic [3:0]   m_axi_awqos,
    output logic [2:0]   m_axi_awsize,
    output logic         m_axi_awvalid,
    input  logic         m_axi_awready,

    output logic [255:0] m_axi_wdata,
    output logic         m_axi_wlast,
    output logic [31:0]  m_axi_wstrb,
    output logic         m_axi_wvalid,
    input  logic         m_axi_wready,

    input  logic [6:0]   m_axi_bid,
    input  logic [1:0]   m_axi_bresp,
    input  logic         m_axi_bvalid,
    output logic         m_axi_bready,

    input  logic [255:0] m_axi_rdata,
    input  logic [6:0]   m_axi_rid,
    input  logic         m_axi_rlast,
    input  logic [1:0]   m_axi_rresp,
    input  logic         m_axi_rvalid,
    output logic         m_axi_rready,

    // Debug counters (axi_clk domain)
    output logic [31:0]  dbg_req_count,     // requests received from DDRAM side
    output logic [31:0]  dbg_done_count,    // transactions completed
    output logic [2:0]   dbg_axi_state      // current AXI FSM state
);

    // ================================================================
    // AXI4 constant assignments
    // ================================================================
    assign m_axi_arburst = 2'b01;       // INCR
    assign m_axi_arcache = 4'b0011;     // Normal non-cacheable bufferable
    assign m_axi_arid    = 7'd0;
    assign m_axi_arlen   = 8'd0;        // always single-beat
    assign m_axi_arlock  = 1'b0;
    assign m_axi_arprot  = 3'b010;
    assign m_axi_arqos   = 4'd0;
    assign m_axi_arsize  = 3'b101;      // 32 bytes (full 256-bit bus width)

    assign m_axi_awburst = 2'b01;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_awid    = 7'd0;
    assign m_axi_awlen   = 8'd0;        // always single-beat
    assign m_axi_awlock  = 1'b0;
    assign m_axi_awprot  = 3'b010;
    assign m_axi_awqos   = 4'd0;
    assign m_axi_awsize  = 3'b101;      // 32 bytes (full 256-bit bus width)

    assign m_axi_bready  = 1'b1;

    // ================================================================
    // Request latch (ddram_clk domain)
    // ================================================================
    reg [27:0]  req_addr;       // byte address = {ddram_addr, 3'b000}
    reg [7:0]   req_burstcnt;
    reg [63:0]  req_din;
    reg [7:0]   req_be;
    reg         req_is_read;
    reg         req_toggle;     // toggles on each new request
    reg         req_active;     // request in flight

    // ================================================================
    // CDC synchronizers (ddram_clk domain)
    // ================================================================
    reg [2:0] ack_sync;
    wire ack_seen = (ack_sync[2] != ack_sync[1]);

    reg         done_toggle_axi;    // in axi_clk domain
    reg [2:0]   done_sync;
    wire done_seen = (done_sync[2] != done_sync[1]);

    // Read pop counter: tracks how many 64-bit words have been delivered
    // via FIFO pops. Completion is based on pop count matching burst count
    // (not CDC-delayed done signal) to avoid FIFO drain race.
    reg [7:0]   rd_pop_count;

    // ================================================================
    // Read data FIFO: 16 entries × 64 bits, dual-clock gray-coded
    // ================================================================
    localparam FIFO_DEPTH_LOG2 = 4;
    localparam FIFO_DEPTH = 1 << FIFO_DEPTH_LOG2;

    reg [63:0] fifo_mem [0:FIFO_DEPTH-1];

    // Write side (axi_clk domain)
    reg [FIFO_DEPTH_LOG2:0] fifo_wr_ptr;
    reg [FIFO_DEPTH_LOG2:0] fifo_wr_ptr_gray;
    reg [FIFO_DEPTH_LOG2:0] fifo_rd_ptr_gray_sync1, fifo_rd_ptr_gray_sync2;

    // Read side (ddram_clk domain)
    reg [FIFO_DEPTH_LOG2:0] fifo_rd_ptr;
    reg [FIFO_DEPTH_LOG2:0] fifo_rd_ptr_gray;
    reg [FIFO_DEPTH_LOG2:0] fifo_wr_ptr_gray_sync1, fifo_wr_ptr_gray_sync2;

    wire fifo_empty = (fifo_rd_ptr_gray == fifo_wr_ptr_gray_sync2);
    wire fifo_full  = (fifo_wr_ptr_gray == ({~fifo_rd_ptr_gray_sync2[FIFO_DEPTH_LOG2:FIFO_DEPTH_LOG2-1],
                                              fifo_rd_ptr_gray_sync2[FIFO_DEPTH_LOG2-2:0]}));

    function automatic [FIFO_DEPTH_LOG2:0] bin2gray(input [FIFO_DEPTH_LOG2:0] b);
        bin2gray = b ^ (b >> 1);
    endfunction

    // ================================================================
    // DDRAM-side logic (ddram_clk)
    // ================================================================
    always_ff @(posedge ddram_clk) begin
        if (ddram_rst) begin
            req_toggle    <= 1'b0;
            req_active    <= 1'b0;
            req_addr      <= 28'd0;
            req_burstcnt  <= 8'd0;
            req_din       <= 64'd0;
            req_be        <= 8'd0;
            req_is_read   <= 1'b0;
            ddram_busy    <= 1'b0;
            ack_sync      <= 3'd0;
            done_sync     <= 3'd0;
            fifo_rd_ptr   <= '0;
            fifo_rd_ptr_gray <= '0;
            fifo_wr_ptr_gray_sync1 <= '0;
            fifo_wr_ptr_gray_sync2 <= '0;
            ddram_dout_ready <= 1'b0;
            ddram_dout       <= 64'd0;
            rd_pop_count     <= 8'd0;
        end else begin
            ack_sync  <= {ack_sync[1:0],  ack_toggle_axi};
            done_sync <= {done_sync[1:0], done_toggle_axi};
            fifo_wr_ptr_gray_sync1 <= fifo_wr_ptr_gray;
            fifo_wr_ptr_gray_sync2 <= fifo_wr_ptr_gray_sync1;

            ddram_dout_ready <= 1'b0;

            // Accept new request
            if (!req_active && (ddram_rd || ddram_we)) begin
                req_addr     <= {ddram_addr, 3'b000};
                req_burstcnt <= ddram_burstcnt;
                req_din      <= ddram_din;
                req_be       <= ddram_be;
                req_is_read  <= ddram_rd;
                req_toggle   <= ~req_toggle;
                req_active   <= 1'b1;
                ddram_busy   <= 1'b1;
                rd_pop_count <= 8'd0;
            end

            // Pop read data from FIFO
            if (req_active && req_is_read && !fifo_empty) begin
                ddram_dout       <= fifo_mem[fifo_rd_ptr[FIFO_DEPTH_LOG2-1:0]];
                ddram_dout_ready <= 1'b1;
                fifo_rd_ptr      <= fifo_rd_ptr + 1'd1;
                fifo_rd_ptr_gray <= bin2gray(fifo_rd_ptr + 1'd1);
                rd_pop_count     <= rd_pop_count + 8'd1;
            end

            // Transaction complete: for reads, wait until all words are
            // popped from FIFO (not just AXI-side done signal) to avoid
            // CDC race where done_seen fires before FIFO is fully drained.
            // For writes, use the CDC done signal as before.
            if (req_active) begin
                if (req_is_read && rd_pop_count == req_burstcnt) begin
                    req_active <= 1'b0;
                    ddram_busy <= 1'b0;
                end else if (!req_is_read && done_seen) begin
                    req_active <= 1'b0;
                    ddram_busy <= 1'b0;
                end
            end
        end
    end

    // ================================================================
    // AXI-side state machine (axi_clk domain)
    // ================================================================
    typedef enum logic [2:0] {
        A_IDLE,
        A_RD_AR,
        A_RD_WAIT,
        A_RD_PUSH,
        A_WR_AW,
        A_WR_W,
        A_WR_B
    } axi_state_t;

    axi_state_t axi_state;

    // Watchdog for A_WR_B: force-complete if bvalid never arrives
    // 1024 cycles @ 310 MHz ~ 3.3 µs — far longer than any valid EMIF response
    reg [10:0] wr_b_watchdog;
    wire wr_b_timeout = wr_b_watchdog[10];

    // Synchronize req_toggle from DDRAM domain
    reg [2:0]  req_sync;
    reg        ack_toggle_axi;
    wire req_edge = (req_sync[2] != req_sync[1]);

    // Latched request in AXI domain
    reg [27:0] axi_addr;        // current byte address (advances per word)
    reg [63:0] axi_wr_data;
    reg [7:0]  axi_wr_be;
    reg        axi_is_read;

    // Read burst tracking
    reg [7:0]   rd_words_left;  // 64-bit words remaining to deliver
    reg [1:0]   rd_lane;        // current lane being extracted (0-3)
    reg [255:0] rd_buf;         // buffered 256-bit AXI response

    // Write data lane placement (combinational)
    wire [1:0] wr_lane = axi_addr[4:3];

    // Aligned block address for AXI (32-byte aligned)
    wire [29:0] block_addr = {2'd0, axi_addr[27:5], 5'd0};

    assign m_axi_araddr = block_addr;
    assign m_axi_awaddr = block_addr;

    always_comb begin
        m_axi_wdata = 256'd0;
        m_axi_wstrb = 32'd0;
        case (wr_lane)
            2'd0: begin m_axi_wdata[63:0]    = axi_wr_data; m_axi_wstrb[7:0]   = axi_wr_be; end
            2'd1: begin m_axi_wdata[127:64]  = axi_wr_data; m_axi_wstrb[15:8]  = axi_wr_be; end
            2'd2: begin m_axi_wdata[191:128] = axi_wr_data; m_axi_wstrb[23:16] = axi_wr_be; end
            2'd3: begin m_axi_wdata[255:192] = axi_wr_data; m_axi_wstrb[31:24] = axi_wr_be; end
        endcase
    end

    // Lane extraction from buffered read data
    reg [63:0] rd_lane_data;
    always_comb begin
        case (rd_lane)
            2'd0:    rd_lane_data = rd_buf[63:0];
            2'd1:    rd_lane_data = rd_buf[127:64];
            2'd2:    rd_lane_data = rd_buf[191:128];
            default: rd_lane_data = rd_buf[255:192];
        endcase
    end

    // ---- Synchronize ddram_rst into AXI domain ----
    // When the ao486 core resets, req_toggle resets to 0 on the DDRAM side.
    // Without resetting the AXI side's req_sync, the stale value causes a
    // spurious req_edge that fires a phantom AXI transaction on reboot.
    // Initialize to 3'b111 so that on EMIF reset (before ddram_rst ever
    // asserts), the sync chain doesn't false-trigger.
    reg [2:0] ddram_rst_sync = 3'b111;
    wire      ddram_rst_axi  = ddram_rst_sync[2];

    always_ff @(posedge axi_clk) begin
        if (axi_rst)
            ddram_rst_sync <= 3'b111;
        else
            ddram_rst_sync <= {ddram_rst_sync[1:0], ddram_rst};
    end

    wire axi_combined_rst = axi_rst || ddram_rst_axi;

    // ---- Combined AXI-side logic (state machine + FIFO write) ----
    always_ff @(posedge axi_clk) begin
        if (axi_combined_rst) begin
            axi_state        <= A_IDLE;
            req_sync         <= 3'd0;
            ack_toggle_axi   <= 1'b0;
            done_toggle_axi  <= 1'b0;
            m_axi_arvalid    <= 1'b0;
            m_axi_awvalid    <= 1'b0;
            m_axi_wvalid     <= 1'b0;
            m_axi_wlast      <= 1'b0;
            m_axi_rready     <= 1'b0;
            axi_addr         <= 28'd0;
            axi_wr_data      <= 64'd0;
            axi_wr_be        <= 8'd0;
            axi_is_read      <= 1'b0;
            rd_words_left    <= 8'd0;
            rd_lane          <= 2'd0;
            rd_buf           <= 256'd0;
            fifo_wr_ptr      <= '0;
            fifo_wr_ptr_gray <= '0;
            fifo_rd_ptr_gray_sync1 <= '0;
            fifo_rd_ptr_gray_sync2 <= '0;
            dbg_req_count    <= 32'd0;
            dbg_done_count   <= 32'd0;
            wr_b_watchdog    <= 11'd0;
        end else begin
            req_sync <= {req_sync[1:0], req_toggle};
            fifo_rd_ptr_gray_sync1 <= fifo_rd_ptr_gray;
            fifo_rd_ptr_gray_sync2 <= fifo_rd_ptr_gray_sync1;

            case (axi_state)
                // ------------------------------------------------
                A_IDLE: begin
                    if (req_edge) begin
                        axi_addr      <= req_addr;
                        axi_wr_data   <= req_din;
                        axi_wr_be     <= req_be;
                        axi_is_read   <= req_is_read;
                        ack_toggle_axi <= ~ack_toggle_axi;
                        dbg_req_count  <= dbg_req_count + 32'd1;

                        if (req_is_read) begin
                            rd_words_left <= req_burstcnt;
                            rd_lane       <= req_addr[4:3];
                            m_axi_arvalid <= 1'b1;
                            axi_state     <= A_RD_AR;
                        end else begin
                            m_axi_awvalid <= 1'b1;
                            wr_b_watchdog <= 11'd0;
                            axi_state     <= A_WR_AW;
                        end
                    end
                end

                // ------------------------------------------------
                // Read: issue address (arlen=0, single 32-byte beat)
                // ------------------------------------------------
                A_RD_AR: begin
                    if (m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        m_axi_rready  <= 1'b1;
                        axi_state     <= A_RD_WAIT;
                    end
                end

                // ------------------------------------------------
                // Read: wait for 256-bit response, buffer it
                // ------------------------------------------------
                A_RD_WAIT: begin
                    if (m_axi_rvalid) begin
                        rd_buf       <= m_axi_rdata;
                        m_axi_rready <= 1'b0;
                        axi_state    <= A_RD_PUSH;
                    end
                end

                // ------------------------------------------------
                // Read: extract 64-bit lanes from buffer, push to FIFO
                // ------------------------------------------------
                A_RD_PUSH: begin
                    if (!fifo_full) begin
                        // Push current lane to FIFO
                        fifo_mem[fifo_wr_ptr[FIFO_DEPTH_LOG2-1:0]] <= rd_lane_data;
                        fifo_wr_ptr      <= fifo_wr_ptr + 1'd1;
                        fifo_wr_ptr_gray <= bin2gray(fifo_wr_ptr + 1'd1);

                        rd_words_left <= rd_words_left - 8'd1;
                        axi_addr      <= axi_addr + 28'd8;
                        rd_lane       <= rd_lane + 2'd1;

                        if (rd_words_left == 8'd1) begin
                            // All words delivered
                            done_toggle_axi <= ~done_toggle_axi;
                            dbg_done_count  <= dbg_done_count + 32'd1;
                            axi_state       <= A_IDLE;
                        end else if (rd_lane == 2'd3) begin
                            // Crossed 32-byte boundary, need next AXI read
                            m_axi_arvalid <= 1'b1;
                            axi_state     <= A_RD_AR;
                        end
                        // else: stay in A_RD_PUSH for next lane
                    end
                    // else: stall — wait for FIFO space
                end

                // ------------------------------------------------
                // Write: issue address (single-beat)
                // ------------------------------------------------
                A_WR_AW: begin
                    if (m_axi_awready) begin
                        m_axi_awvalid <= 1'b0;
                        m_axi_wvalid  <= 1'b1;
                        m_axi_wlast   <= 1'b1;
                        axi_state     <= A_WR_W;
                    end
                end

                // ------------------------------------------------
                // Write: data beat
                // ------------------------------------------------
                A_WR_W: begin
                    if (m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        m_axi_wlast  <= 1'b0;
                        axi_state    <= A_WR_B;
                    end
                end

                // ------------------------------------------------
                // Write: wait for response (with watchdog)
                // ------------------------------------------------
                A_WR_B: begin
                    if (m_axi_bvalid || wr_b_timeout) begin
                        done_toggle_axi <= ~done_toggle_axi;
                        dbg_done_count  <= dbg_done_count + 32'd1;
                        wr_b_watchdog   <= 11'd0;
                        axi_state       <= A_IDLE;
                    end else begin
                        wr_b_watchdog   <= wr_b_watchdog + 11'd1;
                    end
                end

                default: axi_state <= A_IDLE;
            endcase
        end
    end

    assign dbg_axi_state = axi_state[2:0];

endmodule
