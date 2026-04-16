// ============================================================================
// vga_fb_ddr.sv
//
// DDR-backed VGA framebuffer for HDMI output.
//
// Captures ao486 VGA pixels into LPDDR4B via AXI4, reads them back into
// line buffers for 720p HDMI output. Replaces the BRAM-based vga_to_hdmi.
//
// Three clock domains:
//   vga_clk  (ao486_clk, 90 MHz)  — pixel capture, write buffer fill
//   hdmi_clk (sys_clk, 74.25 MHz) — 720p display, line buffer read
//   axi_clk  (emif_clk, ~310 MHz) — DDR read/write transactions
//
// DDR layout: 800x480 RGB565, row-major, stride = 1600 bytes
// Line buffers: double-buffered, 800x16-bit each (~2 M20K blocks)
// ============================================================================

module vga_fb_ddr #(
    parameter [29:0] FB_BASE = 30'h03F0_0000   // 63 MB offset (above ao486 RAM)
) (
    // ----- VGA input (vga_clk domain) -----
    input  logic        vga_clk,
    input  logic        vga_rst,       // active-high, clears frame_valid on core reboot
    input  logic        vga_ce,
    input  logic [7:0]  vga_r,
    input  logic [7:0]  vga_g,
    input  logic [7:0]  vga_b,
    input  logic        vga_hsync,
    input  logic        vga_vsync,
    input  logic        vga_blank_n,

    // ----- 720p HDMI output (hdmi_clk domain) -----
    input  logic        hdmi_clk,
    input  logic [11:0] pixel_x,
    input  logic [11:0] pixel_y,
    input  logic        de,
    output logic [23:0] hdmi_rgb,

    // ----- AXI4 master (axi_clk domain) -----
    input  logic        axi_clk,
    input  logic        axi_rst,

    output logic [29:0] m_axi_awaddr,
    output logic [1:0]  m_axi_awburst,
    output logic [6:0]  m_axi_awid,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [255:0] m_axi_wdata,
    output logic [31:0] m_axi_wstrb,
    output logic        m_axi_wlast,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    input  logic [6:0]  m_axi_bid,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,
    output logic [29:0] m_axi_araddr,
    output logic [1:0]  m_axi_arburst,
    output logic [6:0]  m_axi_arid,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    input  logic [6:0]  m_axi_rid,
    input  logic [255:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,

    // ----- Debug -----
    output logic [31:0] dbg_vga_capture,
    output logic [31:0] dbg_scaler_state,

    // ----- DISPI SVGA source (clk_sys domain, CDC'd internally) -----
    input  logic        dispi_enabled,
    input  logic [10:0] dispi_xres,
    input  logic [10:0] dispi_yres,
    input  logic [20:0] dispi_stride,
    // dispi_source_changed removed: redundant with dispi_enabled edge
    // detection (all config changes happen on ENABLE transition per
    // the staged-on-enable contract in vga_dispi.v)
    input  logic        dispi_source_changed  // kept as port for interface compatibility
);

    // AXI4 constants
    assign m_axi_awburst = 2'b01;       // INCR
    assign m_axi_awid    = 7'd1;        // ID=1 (distinct from CPU ID=0)
    assign m_axi_awlen   = 8'd0;        // single-beat
    assign m_axi_awsize  = 3'b101;      // 32 bytes
    assign m_axi_arburst = 2'b01;
    assign m_axi_arid    = 7'd1;
    assign m_axi_arlen   = 8'd0;
    assign m_axi_arsize  = 3'b101;

    localparam [29:0] FB_SIZE  = 30'h0010_0000; // 1 MB per frame (>= 800*480*2)

    // Propagate ao486 reboots into the HDMI and AXI domains so the framebuffer
    // pipeline can't keep stale state across soft resets/reloads.
    reg [1:0] vga_rst_hdmi_sync = 2'b11;
    reg [1:0] vga_rst_axi_sync  = 2'b11;

    always_ff @(posedge hdmi_clk or posedge vga_rst) begin
        if (vga_rst)
            vga_rst_hdmi_sync <= 2'b11;
        else
            vga_rst_hdmi_sync <= {vga_rst_hdmi_sync[0], 1'b0};
    end

    always_ff @(posedge axi_clk or posedge axi_rst or posedge vga_rst) begin
        if (axi_rst || vga_rst)
            vga_rst_axi_sync <= 2'b11;
        else
            vga_rst_axi_sync <= {vga_rst_axi_sync[0], 1'b0};
    end

    wire hdmi_core_rst = vga_rst_hdmi_sync[1];
    wire axi_core_rst  = axi_rst || vga_rst_axi_sync[1];

    // ================================================================
    // Write path — VGA pixel capture -> DDR
    // ================================================================

    // -- vga_clk domain: pixel capture and write buffer --
    reg [9:0]   wr_x = 10'd0;
    reg [9:0]   wr_y = 10'd0;
    reg [9:0]   wr_width = 10'd0;
    reg [9:0]   wr_height = 10'd0;       // captured frame height (lines with active pixels)
    reg [9:0]   wr_active_max_y = 10'd0; // highest Y that had pixels written this frame
    reg         wr_line_had_pixels = 1'b0; // did current line have any active pixels?
    reg         prev_hsync = 1'b0;
    reg         prev_vsync = 1'b0;

    wire hsync_rise = vga_hsync & ~prev_hsync;
    wire vsync_rise = vga_vsync & ~prev_vsync;

    // Frame write selector: toggles on vsync, selects which DDR frame is being captured
    reg        frame_wr_sel = 1'b0;  // which DDR frame is being captured
    reg        frame_pub_sel = 1'b0;  // published only after old frame fully drained
    wire [29:0] fb_wr_base = frame_wr_sel ? (FB_BASE + FB_SIZE) : FB_BASE;

    // 16-pixel write buffer (256 bits = one AXI word)
    reg [255:0] wr_buf = 256'd0;
    reg [3:0]   wr_pix_cnt = 4'd0;         // 0-15 pixels accumulated
    reg [29:0]  wr_group_addr = FB_BASE;    // DDR byte address for current group
    reg         wr_flush_full = 1'b0;       // set when 16th pixel written, latch next cycle
    reg         wr_flush_partial = 1'b0;    // set on hsync with partial buffer
    reg [29:0]  wr_flush_addr = FB_BASE;    // saved address for deferred flush
    reg [3:0]   wr_flush_cnt = 4'd0;        // saved pixel count for partial strobe

    // Toggle handshake: vga_clk -> axi_clk
    reg         wr_req_toggle = 1'b0;
    reg         wr_ack_sync1 = 1'b0, wr_ack_sync2 = 1'b0;
    reg         wr_pending = 1'b0;
    reg [19:0]  wr_pending_timer = 20'd0;  // safety net for orphaned writes

    localparam int WR_QUEUE_DEPTH = 16;
    localparam int WR_QUEUE_BITS  = $clog2(WR_QUEUE_DEPTH);

    // Small write queue absorbs short AXI stalls without corrupting capture.
    logic [255:0] wr_queue_buf [0:WR_QUEUE_DEPTH-1];
    logic [29:0]  wr_queue_addr[0:WR_QUEUE_DEPTH-1];
    logic [31:0]  wr_queue_strb[0:WR_QUEUE_DEPTH-1];
    logic [WR_QUEUE_BITS-1:0] wr_queue_wptr = '0;
    logic [WR_QUEUE_BITS-1:0] wr_queue_rptr = '0;
    logic [WR_QUEUE_BITS:0]   wr_queue_count = '0;
    logic                     wr_queue_overflow = 1'b0;

    // Latched write data for CDC (stable while handshake in flight)
    reg [255:0] wr_buf_latch = 256'd0;
    reg [29:0]  wr_addr_latch = 30'd0;
    reg [31:0]  wr_strb_latch = 32'hFFFFFFFF;

    // Sync ack from axi_clk
    wire wr_ack_done = (wr_ack_sync2 == wr_req_toggle);
    wire wr_queue_full = (wr_queue_count == WR_QUEUE_DEPTH);
    wire wr_queue_empty = (wr_queue_count == 0);
    wire wr_enqueue_full = wr_flush_full && !wr_queue_full;
    wire wr_enqueue_partial = !wr_flush_full && wr_flush_partial && !wr_queue_full;
    wire wr_enqueue_any = wr_enqueue_full || wr_enqueue_partial;
    wire wr_dequeue_any = !wr_pending && !wr_queue_empty;

    always_ff @(posedge vga_clk) begin
        if (vga_rst) begin
            // Core reboot: restart capture from a known-empty pipeline.
            prev_hsync         <= vga_hsync;
            prev_vsync         <= vga_vsync;
            wr_x               <= 10'd0;
            wr_y               <= 10'd0;
            wr_width           <= 10'd0;
            wr_height          <= 10'd0;
            wr_active_max_y    <= 10'd0;
            wr_line_had_pixels <= 1'b0;
            wr_pix_cnt         <= 4'd0;
            wr_group_addr      <= FB_BASE;
            wr_flush_full      <= 1'b0;
            wr_flush_partial   <= 1'b0;
            wr_queue_wptr      <= '0;
            wr_queue_rptr      <= '0;
            wr_queue_count     <= '0;
            wr_queue_overflow  <= 1'b0;
            wr_req_toggle      <= 1'b0;
            wr_ack_sync1       <= 1'b0;
            wr_ack_sync2       <= 1'b0;
            wr_pending         <= 1'b0;
            wr_buf_latch       <= 256'd0;
            wr_addr_latch      <= FB_BASE;
            wr_strb_latch      <= 32'hFFFF_FFFF;
            frame_wr_sel       <= 1'b0;
            frame_pub_sel      <= 1'b0;
        end else begin
            prev_hsync <= vga_hsync;
            prev_vsync <= vga_vsync;

            // Publish frame selector only after write queue is fully drained.
            // frame_wr_sel flips immediately on vsync; frame_pub_sel follows
            // once all queued writes for the old frame have committed to DDR.
            if (frame_pub_sel != frame_wr_sel && wr_queue_empty && !wr_pending) begin
                frame_pub_sel <= frame_wr_sel;
            end

            // Sync ack toggle from axi_clk
            wr_ack_sync1 <= wr_ack_axi;
            wr_ack_sync2 <= wr_ack_sync1;

            // Clear pending when ack received
            if (wr_pending && wr_ack_done) begin
                wr_pending       <= 1'b0;
                wr_pending_timer <= 20'd0;
            end else if (wr_pending) begin
                wr_pending_timer <= wr_pending_timer + 20'd1;
                if (&wr_pending_timer)
                    wr_pending <= 1'b0;  // force-clear after ~11ms
            end

            if (wr_flush_full) begin
                wr_flush_full <= 1'b0;
                if (!wr_queue_full) begin
                    wr_queue_buf[wr_queue_wptr]  <= wr_buf;
                    wr_queue_addr[wr_queue_wptr] <= wr_flush_addr;
                    wr_queue_strb[wr_queue_wptr] <= 32'hFFFF_FFFF;
                    wr_queue_wptr <= wr_queue_wptr + 1'b1;
                end else begin
                    wr_queue_overflow <= 1'b1;
                end
            end else if (wr_flush_partial) begin
                wr_flush_partial <= 1'b0;
                if (!wr_queue_full) begin
                    wr_queue_buf[wr_queue_wptr]  <= wr_buf;
                    wr_queue_addr[wr_queue_wptr] <= wr_flush_addr;
                    wr_queue_strb[wr_queue_wptr] <= (32'hFFFF_FFFF >> (32 - ({28'd0, wr_flush_cnt} << 1)));
                    wr_queue_wptr <= wr_queue_wptr + 1'b1;
                end else begin
                    wr_queue_overflow <= 1'b1;
                end
            end

            if (wr_dequeue_any) begin
                wr_buf_latch     <= wr_queue_buf[wr_queue_rptr];
                wr_addr_latch    <= wr_queue_addr[wr_queue_rptr];
                wr_strb_latch    <= wr_queue_strb[wr_queue_rptr];
                wr_req_toggle    <= ~wr_req_toggle;
                wr_pending       <= 1'b1;
                wr_queue_rptr    <= wr_queue_rptr + 1'b1;
            end

            case ({wr_enqueue_any, wr_dequeue_any})
                2'b10: wr_queue_count <= wr_queue_count + 1'b1;
                2'b01: wr_queue_count <= wr_queue_count - 1'b1;
                default: begin end
            endcase

            // Pixel capture
            if (vga_ce) begin
                if (vga_blank_n && wr_x < 10'd800 && wr_y < 10'd480) begin
                    // RGB888 -> RGB565
                    wr_buf[wr_pix_cnt*16 +: 16] <= {vga_r[7:3], vga_g[7:2], vga_b[7:3]};
                    wr_pix_cnt <= wr_pix_cnt + 4'd1;
                    wr_x <= wr_x + 10'd1;
                    wr_line_had_pixels <= 1'b1;

                    // Full 16-pixel group -> schedule flush next cycle
                    if (wr_pix_cnt == 4'd15) begin
                        wr_flush_full <= 1'b1;
                        wr_flush_addr <= wr_group_addr;
                        wr_pix_cnt    <= 4'd0;
                        wr_group_addr <= wr_group_addr + 30'd32;
                    end
                end else if (vga_blank_n) begin
                    wr_x <= wr_x + 10'd1;
                end
            end

            // End of line -- schedule partial flush, advance write pointer
            if (hsync_rise) begin
                if (wr_pix_cnt > 4'd0 && !wr_flush_full) begin
                    wr_flush_partial <= 1'b1;
                    wr_flush_addr    <= wr_group_addr;
                    wr_flush_cnt     <= wr_pix_cnt;
                end
                wr_pix_cnt <= 4'd0;
                wr_x <= 10'd0;

                // Only advance wr_y and DDR address when the line had active pixels.
                // VGA blank lines (vga_blank_n=0 throughout) must NOT advance the
                // write pointer, otherwise the first N DDR lines are never written
                // and the HDMI prefetch reads garbage = multicolored bar at top.
                if (wr_line_had_pixels) begin
                    if (wr_x > 10'd0) wr_width <= wr_x;
                    wr_active_max_y <= wr_y;
                    if (wr_y < 10'd511) wr_y <= wr_y + 10'd1;
                    // Next line's DDR address: fb_wr_base + (wr_y+1) * 1600
                    wr_group_addr <= fb_wr_base + (({20'd0, wr_y} + 30'd1) << 10)
                                                + (({20'd0, wr_y} + 30'd1) << 9)
                                                + (({20'd0, wr_y} + 30'd1) << 6);
                end
                // else: blank line -- hold wr_y and wr_group_addr so next
                // active line writes contiguously from where we left off

                wr_line_had_pixels <= 1'b0;
            end

            // Start of frame
            if (vsync_rise) begin
                // Height = highest active line + 1 (line numbers are 0-based)
                if (wr_active_max_y > 10'd0)
                    wr_height <= wr_active_max_y + 10'd1;
                wr_active_max_y <= 10'd0;
                wr_line_had_pixels <= 1'b0;
                wr_x <= 10'd0;
                wr_y <= 10'd0;
                wr_pix_cnt <= 4'd0;
                // Toggle frame selector; use NEW frame's base for wr_group_addr
                frame_wr_sel <= ~frame_wr_sel;
                wr_group_addr <= (~frame_wr_sel) ? (FB_BASE + FB_SIZE) : FB_BASE;
                wr_flush_full <= 1'b0;
                wr_flush_partial <= 1'b0;
            end
        end
    end

    // Toggle handshake for width/height CDC (vga_clk -> hdmi_clk)
    // Multi-bit values latched on vsync_rise, then toggle signals safe transfer
    reg [9:0]  dim_lat_width = 10'd640;
    reg [9:0]  dim_lat_height = 10'd480;
    reg        dim_toggle = 1'b0;
    reg        frame_valid = 1'b0;  // set after first complete frame written

    always_ff @(posedge vga_clk) begin
        if (vga_rst) begin
            frame_valid <= 1'b0;
            dim_lat_width  <= 10'd640;
            dim_lat_height <= 10'd480;
            dim_toggle     <= 1'b0;
        end else if (vsync_rise) begin
            dim_lat_width  <= wr_width;
            if (wr_active_max_y > 10'd0)
                dim_lat_height <= wr_active_max_y + 10'd1;
            else
                dim_lat_height <= wr_height;
            dim_toggle     <= ~dim_toggle;
            frame_valid    <= 1'b1;  // at least one frame has been captured
        end
    end

    // Debug: count framebuffer writes per frame
    reg [11:0] fb_wr_cnt = 12'd0;
    always_ff @(posedge vga_clk) begin
        if (vsync_rise)
            fb_wr_cnt <= 12'd0;
        else if (wr_pending && wr_ack_done && fb_wr_cnt != 12'hFFF)
            fb_wr_cnt <= fb_wr_cnt + 12'd1;
    end
    assign dbg_vga_capture = {wr_width, wr_y, fb_wr_cnt};

    // -- axi_clk domain: write engine --
    reg         wr_req_sync1 = 1'b0, wr_req_sync2 = 1'b0, wr_req_sync3 = 1'b0;
    reg         wr_ack_axi = 1'b0;
    reg [255:0] wr_data_axi;
    reg [29:0]  wr_addr_axi;
    reg [31:0]  wr_strb_axi;

    localparam WR_IDLE = 2'd0, WR_AW = 2'd1, WR_W = 2'd2, WR_B = 2'd3;
    reg [1:0]   wr_state = WR_IDLE;
    reg [15:0]  wr_watchdog = 16'd0;   // ~210us at 310 MHz

    always_ff @(posedge axi_clk) begin
        if (axi_core_rst) begin
            wr_req_sync1 <= 1'b0;
            wr_req_sync2 <= 1'b0;
            wr_req_sync3 <= 1'b0;
            wr_ack_axi   <= 1'b0;
            wr_data_axi  <= 256'd0;
            wr_addr_axi  <= FB_BASE;
            wr_strb_axi  <= 32'hFFFF_FFFF;
            wr_state     <= WR_IDLE;
            wr_watchdog  <= 16'd0;
        end else begin
            wr_req_sync1 <= wr_req_toggle;
            wr_req_sync2 <= wr_req_sync1;
            wr_req_sync3 <= wr_req_sync2;

            case (wr_state)
                WR_IDLE: begin
                    wr_watchdog <= 16'd0;
                    if (wr_req_sync2 != wr_req_sync3) begin
                        // New write request detected
                        wr_data_axi <= wr_buf_latch;
                        wr_addr_axi <= wr_addr_latch;
                        wr_strb_axi <= wr_strb_latch;
                        wr_state    <= WR_AW;
                    end
                end
                WR_AW: begin
                    wr_watchdog <= wr_watchdog + 16'd1;
                    if (m_axi_awready && m_axi_awvalid)
                        wr_state <= WR_W;
                    else if (&wr_watchdog) begin
                        // Timeout -- abandon write, ack to unblock pipeline
                        wr_ack_axi <= wr_req_sync2;
                        wr_state   <= WR_IDLE;
                    end
                end
                WR_W: begin
                    wr_watchdog <= wr_watchdog + 16'd1;
                    if (m_axi_wready && m_axi_wvalid)
                        wr_state <= WR_B;
                    else if (&wr_watchdog) begin
                        wr_ack_axi <= wr_req_sync2;
                        wr_state   <= WR_IDLE;
                    end
                end
                WR_B: begin
                    wr_watchdog <= wr_watchdog + 16'd1;
                    if (m_axi_bvalid) begin
                        wr_ack_axi <= wr_req_sync2;  // match req toggle
                        wr_state   <= WR_IDLE;
                    end else if (&wr_watchdog) begin
                        wr_ack_axi <= wr_req_sync2;
                        wr_state   <= WR_IDLE;
                    end
                end
            endcase
        end
    end

    // Write AXI outputs
    assign m_axi_awaddr  = wr_addr_axi;
    assign m_axi_awvalid = (wr_state == WR_AW);
    assign m_axi_wdata   = wr_data_axi;
    assign m_axi_wstrb   = wr_strb_axi;
    assign m_axi_wlast   = 1'b1;
    assign m_axi_wvalid  = (wr_state == WR_W);
    assign m_axi_bready  = (wr_state == WR_B);

    // ================================================================
    // Read path — DDR -> line buffers -> HDMI
    // Final architecture: 3-slot rolling cache + 4-tap scratch buffer
    // ================================================================
    //
    // Main cache: 4 x 3072x16 RAMs (3 slots, rolling reuse)
    // Scratch:    4 x 1024x16 RAMs (frame-transition bridge)
    //
    // Pipeline: combinational addresses -> RAM 2-stage -> blend -> output
    // Display mux: scratch_active selects scratch vs cache data
    //
    // Frame transition: preload new frame into scratch during vblank,
    // atomically switch, seed cache from new frame, hand off at hblank.
    //
    // ================================================================

    // -- Frame read base (CDC from vga_clk) --
    reg [1:0]  frame_sel_hdmi_sync = 2'b0;
    wire       frame_rd_sel_hdmi = frame_sel_hdmi_sync[1];
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_core_rst)
            frame_sel_hdmi_sync <= 2'b0;
        else
            frame_sel_hdmi_sync <= {frame_sel_hdmi_sync[0], frame_pub_sel};
    end

    reg        frame_disp_sel = 1'b0;
    reg        frame_boot_sel = 1'b0;
    reg        frame_changed_pending = 1'b0;

    // Frame-transition state machine
    localparam FT_IDLE = 4'd0, FT_PRELOAD_TOP = 4'd1, FT_PRELOAD_TOP_WAIT = 4'd2,
               FT_PRELOAD_BOT = 4'd3, FT_PRELOAD_BOT_WAIT = 4'd4,
               FT_SCRATCH_ACTIVE = 4'd5, FT_SEED_TOP = 4'd6, FT_SEED_BOT = 4'd7,
               FT_HANDOFF_READY = 4'd8;
    reg [3:0]  ft_state = FT_IDLE;
    reg        scratch_active = 1'b0;  // display reads from scratch when true
    reg        scratch_top_valid = 1'b0;
    reg        scratch_bot_valid = 1'b0;
    reg [9:0]  scratch_top_y = 10'h3FF;
    reg [9:0]  scratch_bot_y = 10'h3FF;

    // AXI reads from frame_disp_sel normally, frame_boot_sel during preload/seed
    wire       pf_active_frame_sel = (ft_state != FT_IDLE) ? frame_boot_sel : frame_disp_sel;
    reg [1:0]  frame_active_axi_sync = 2'b0;
    wire       frame_active_sel_axi = frame_active_axi_sync[1];
    always_ff @(posedge axi_clk) begin
        if (axi_core_rst)
            frame_active_axi_sync <= 2'b0;
        else
            frame_active_axi_sync <= {frame_active_axi_sync[0], pf_active_frame_sel};
    end
    wire [29:0] fb_rd_base_axi = frame_active_sel_axi ? FB_BASE : (FB_BASE + FB_SIZE);

    // -- DISPI config CDC (clk_sys -> hdmi_clk) --
    // dispi_enabled is level-stable after ENABLE transition; 2-stage sync + edge detect.
    // Multi-bit config fields (xres/yres/stride) are stable for many cycles after
    // the ENABLE transition, so safe to sample on the detected edge.
    reg [1:0]  dispi_en_sync = 2'b0;
    wire       dispi_en_hdmi = dispi_en_sync[1];
    reg        dispi_en_prev = 1'b0;
    wire       dispi_src_changed_hdmi = (dispi_en_hdmi != dispi_en_prev);

    reg [10:0] dispi_xres_hdmi = 11'd0;
    reg [10:0] dispi_yres_hdmi = 11'd0;
    reg [20:0] dispi_stride_hdmi = 21'd0;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_core_rst) begin
            dispi_en_sync     <= 2'b0;
            dispi_en_prev     <= 1'b0;
            dispi_xres_hdmi   <= 11'd0;
            dispi_yres_hdmi   <= 11'd0;
            dispi_stride_hdmi <= 21'd0;
        end else begin
            dispi_en_sync <= {dispi_en_sync[0], dispi_enabled};
            dispi_en_prev <= dispi_en_hdmi;
            if (dispi_src_changed_hdmi) begin
                dispi_xres_hdmi   <= dispi_xres;
                dispi_yres_hdmi   <= dispi_yres;
                dispi_stride_hdmi <= dispi_stride;
            end
        end
    end

    // -- DISPI config CDC (clk_sys -> axi_clk) --
    reg [1:0]  dispi_en_axi_sync = 2'b0;
    wire       dispi_en_axi = dispi_en_axi_sync[1];
    always_ff @(posedge axi_clk) begin
        if (axi_core_rst) dispi_en_axi_sync <= 2'b0;
        else dispi_en_axi_sync <= {dispi_en_axi_sync[0], dispi_enabled};
    end

    // Stride: stable after ENABLE transition, safe to sample when dispi_en_axi high
    reg [20:0] dispi_stride_axi = 21'd0;
    always_ff @(posedge axi_clk) begin
        if (axi_core_rst) dispi_stride_axi <= 21'd0;
        else if (dispi_en_axi) dispi_stride_axi <= dispi_stride;
    end

    // -- Main cache RAMs (4 x 3072x16, 3 slots) --
    logic        lb_wr_en = 1'b0;
    logic [11:0] lb_wr_addr = 12'd0;
    logic [15:0] lb_wr_data = 16'd0;

    wire  [11:0] lb_rd_tl_addr, lb_rd_tr_addr;
    wire  [11:0] lb_rd_bl_addr, lb_rd_br_addr;
    logic [15:0] lb_rd_tl_data, lb_rd_tr_data;
    logic [15:0] lb_rd_bl_data, lb_rd_br_data;

    `define LBUF_RAM_INST(NAME, RD_ADDR, RD_DATA) \
    altsyncram #( \
        .address_reg_b("CLOCK1"), .byte_size(8), \
        .clock_enable_input_a("BYPASS"), .clock_enable_input_b("BYPASS"), \
        .clock_enable_output_b("BYPASS"), .intended_device_family("Agilex"), \
        .lpm_type("altsyncram"), .numwords_a(3072), .numwords_b(3072), \
        .operation_mode("DUAL_PORT"), .outdata_aclr_b("NONE"), \
        .outdata_reg_b("CLOCK1"), .power_up_uninitialized("FALSE"), \
        .read_during_write_mode_mixed_ports("DONT_CARE"), \
        .widthad_a(12), .widthad_b(12), .width_a(16), .width_b(16), \
        .width_byteena_a(2) \
    ) NAME ( \
        .clock0(axi_clk), .clock1(hdmi_clk), \
        .address_a(lb_wr_addr), .address_b(RD_ADDR), \
        .byteena_a(2'b11), .byteena_b(1'b1), \
        .data_a(lb_wr_data), .data_b(16'd0), \
        .wren_a(lb_wr_en), .wren_b(1'b0), \
        .rden_a(1'b1), .rden_b(1'b1), \
        .q_a(), .q_b(RD_DATA), .eccstatus(), \
        .aclr0(1'b0), .aclr1(1'b0), \
        .addressstall_a(1'b0), .addressstall_b(1'b0), \
        .clocken0(1'b1), .clocken1(1'b1), .clocken2(1'b1), .clocken3(1'b1) \
    );

    `LBUF_RAM_INST(lbuf_tl, lb_rd_tl_addr, lb_rd_tl_data)
    `LBUF_RAM_INST(lbuf_tr, lb_rd_tr_addr, lb_rd_tr_data)
    `LBUF_RAM_INST(lbuf_bl, lb_rd_bl_addr, lb_rd_bl_data)
    `LBUF_RAM_INST(lbuf_br, lb_rd_br_addr, lb_rd_br_data)
    `undef LBUF_RAM_INST

    // -- Scratch RAMs (4 x 1024x16, frame-transition bridge) --
    logic        scratch_wr_en_top = 1'b0;
    logic        scratch_wr_en_bot = 1'b0;
    logic [9:0]  scratch_wr_addr = 10'd0;
    logic [15:0] scratch_wr_data = 16'd0;

    wire  [9:0]  scratch_rd_tl_addr, scratch_rd_tr_addr;
    wire  [9:0]  scratch_rd_bl_addr, scratch_rd_br_addr;
    logic [15:0] scratch_rd_tl_data, scratch_rd_tr_data;
    logic [15:0] scratch_rd_bl_data, scratch_rd_br_data;

    `define SCRATCH_RAM_INST(NAME, WR_EN, RD_ADDR, RD_DATA) \
    altsyncram #( \
        .address_reg_b("CLOCK1"), .byte_size(8), \
        .clock_enable_input_a("BYPASS"), .clock_enable_input_b("BYPASS"), \
        .clock_enable_output_b("BYPASS"), .intended_device_family("Agilex"), \
        .lpm_type("altsyncram"), .numwords_a(1024), .numwords_b(1024), \
        .operation_mode("DUAL_PORT"), .outdata_aclr_b("NONE"), \
        .outdata_reg_b("CLOCK1"), .power_up_uninitialized("FALSE"), \
        .read_during_write_mode_mixed_ports("DONT_CARE"), \
        .widthad_a(10), .widthad_b(10), .width_a(16), .width_b(16), \
        .width_byteena_a(2) \
    ) NAME ( \
        .clock0(axi_clk), .clock1(hdmi_clk), \
        .address_a(scratch_wr_addr), .address_b(RD_ADDR), \
        .byteena_a(2'b11), .byteena_b(1'b1), \
        .data_a(scratch_wr_data), .data_b(16'd0), \
        .wren_a(WR_EN), .wren_b(1'b0), \
        .rden_a(1'b1), .rden_b(1'b1), \
        .q_a(), .q_b(RD_DATA), .eccstatus(), \
        .aclr0(1'b0), .aclr1(1'b0), \
        .addressstall_a(1'b0), .addressstall_b(1'b0), \
        .clocken0(1'b1), .clocken1(1'b1), .clocken2(1'b1), .clocken3(1'b1) \
    );

    `SCRATCH_RAM_INST(scratch_tl, scratch_wr_en_top, scratch_rd_tl_addr, scratch_rd_tl_data)
    `SCRATCH_RAM_INST(scratch_tr, scratch_wr_en_top, scratch_rd_tr_addr, scratch_rd_tr_data)
    `SCRATCH_RAM_INST(scratch_bl, scratch_wr_en_bot, scratch_rd_bl_addr, scratch_rd_bl_data)
    `SCRATCH_RAM_INST(scratch_br, scratch_wr_en_bot, scratch_rd_br_addr, scratch_rd_br_data)
    `undef SCRATCH_RAM_INST

    // -- hdmi_clk domain --

    // CDC: width/height
    reg [2:0]  dim_sync = 3'd0;
    reg [9:0]  vga_width = 10'd640;
    reg [9:0]  vga_height = 10'd480;
    reg        frame_valid_hdmi = 1'b0;
    reg        dim_changed = 1'b0;
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_core_rst) begin
            dim_sync <= 3'd0;
            vga_width <= 10'd640;
            vga_height <= 10'd480;
            frame_valid_hdmi <= 1'b0;
            dim_changed <= 1'b0;
        end else begin
            dim_sync <= {dim_sync[1:0], dim_toggle};
            dim_changed <= 1'b0;
            if (dim_sync[2] != dim_sync[1]) begin
                if (dim_lat_width != vga_width || dim_lat_height != vga_height)
                    dim_changed <= 1'b1;
                vga_width  <= dim_lat_width;
                vga_height <= dim_lat_height;
                frame_valid_hdmi <= frame_valid;
            end
        end
    end

    // Source-muxed parameters (DISPI or VGA capture)
    wire [10:0] src_width  = dispi_en_hdmi ? dispi_xres_hdmi : {1'b0, vga_width};
    wire [10:0] src_height = dispi_en_hdmi ? dispi_yres_hdmi : {1'b0, vga_height};

    // Source-valid: DISPI is always valid once enabled; VGA needs capture frame
    wire src_valid = dispi_en_hdmi ? 1'b1 : frame_valid_hdmi;

    // 4:3 aspect ratio at 720p
    localparam [11:0] H_OFFSET   = 12'd160;
    localparam [11:0] H_ACTIVE_R = 12'd1120;

    // ---- Horizontal mapping (center-aligned, /960 via *69905>>26) ----
    wire [11:0] h_rel_full    = pixel_x - H_OFFSET;
    wire [19:0] h_map_prod    = {10'd0, h_rel_full[9:0]} * {10'd0, src_width};
    wire [36:0] h_map_raw     = {17'd0, h_map_prod} * 37'd69905;
    wire [26:0] h_center_half = {10'd0, src_width} * 27'd69905;
    wire [36:0] h_half_step   = {11'd0, h_center_half[26:1]};
    wire [36:0] h_half_pixel  = 37'd1 << 25;
    wire [36:0] h_map_center  = h_map_raw + h_half_step;
    wire [36:0] h_map_sub     = (h_map_center >= h_half_pixel)
                              ?  h_map_center - h_half_pixel + 37'd131072 : 37'd0;
    wire [9:0]  vga_x_mapped  = h_map_sub[35:26];
    wire [7:0]  vga_x_frac    = h_map_sub[25:18];
    wire [9:0]  vga_x_next    = (vga_x_mapped + 10'd1 < src_width)
                              ?  vga_x_mapped + 10'd1 : vga_x_mapped;

    // ---- Vertical mapping (center-aligned, /720 via *93207>>26) ----
    wire [18:0] v_map_prod    = {9'd0, pixel_y[9:0]} * {9'd0, src_height};
    wire [36:0] v_map_raw     = {18'd0, v_map_prod} * 37'd93207;
    wire [26:0] v_center_half = {10'd0, src_height} * 27'd93207;
    wire [36:0] v_half_step   = {11'd0, v_center_half[26:1]};
    wire [36:0] v_half_pixel  = 37'd1 << 25;
    wire [36:0] v_map_center  = v_map_raw + v_half_step;
    wire [36:0] v_map_sub     = (v_map_center >= v_half_pixel)
                              ?  v_map_center - v_half_pixel + 37'd131072 : 37'd0;
    wire [9:0]  vga_y_mapped  = v_map_sub[35:26];
    wire [7:0]  vga_y_frac    = v_map_sub[25:18];
    wire [9:0]  vga_y_next    = (vga_y_mapped + 10'd1 < src_height)
                              ?  vga_y_mapped + 10'd1 : vga_y_mapped;

    // Prefetch look-ahead
    wire [18:0] v_pf_prod     = {9'd0, pixel_y[9:0] + 10'd1} * {9'd0, src_height};
    wire [36:0] v_pf_raw      = {18'd0, v_pf_prod} * 37'd93207;
    wire [36:0] v_pf_center   = v_pf_raw + v_half_step;
    wire [36:0] v_pf_sub      = (v_pf_center >= v_half_pixel)
                              ?  v_pf_center - v_half_pixel + 37'd131072 : 37'd0;
    wire [9:0]  pf_need_top_comb = v_pf_sub[35:26];
    wire [9:0]  pf_need_bot_comb = (pf_need_top_comb + 10'd1 < src_height)
                                 ?  pf_need_top_comb + 10'd1 : pf_need_top_comb;

    // Registered look-ahead pair: latched at pixel_x==0, used at pixel_x==1 launch
    reg [9:0]  pf_need_top = 10'd0;
    reg [9:0]  pf_need_bot = 10'd0;

    // Precomputed line bases (hdmi_clk domain, latched at pixel_x==0)
    // Removes the multiply from the axi_clk domain entirely.
    reg [29:0] pf_need_top_base = 30'd0;  // frame_base + top_line * stride
    reg [29:0] pf_need_bot_base = 30'd0;  // frame_base + bot_line * stride

    // ---- Scaling policy ----
    wire text_mode = !dispi_en_hdmi && (src_height <= 10'd400);
    wire text_400  = !dispi_en_hdmi && (src_height == 10'd400);
    wire text_720  = text_mode && (src_width == 10'd720);
    wire need_vertical_pair = !text_mode || text_400;

    // ---- Read addresses (combinational) ----
    wire in_active = de && pixel_x >= H_OFFSET && pixel_x < H_ACTIVE_R;

    // 3-slot cache roles
    reg [1:0]  role_top  = 2'd0;
    reg [1:0]  role_bot  = 2'd1;
    reg [1:0]  role_fill = 2'd2;

    // Cache read addresses (always driven, mux selects output)
    assign lb_rd_tl_addr = in_active ? {role_top, vga_x_mapped} : {role_top, 10'd0};
    assign lb_rd_tr_addr = in_active ? {role_top, vga_x_next}   : {role_top, 10'd0};
    assign lb_rd_bl_addr = in_active ? {role_bot, vga_x_mapped} : {role_bot, 10'd0};
    assign lb_rd_br_addr = in_active ? {role_bot, vga_x_next}   : {role_bot, 10'd0};

    // Scratch read addresses (always driven)
    assign scratch_rd_tl_addr = vga_x_mapped;
    assign scratch_rd_tr_addr = vga_x_next;
    assign scratch_rd_bl_addr = vga_x_mapped;
    assign scratch_rd_br_addr = vga_x_next;

    // Display data mux: scratch vs cache
    wire [15:0] disp_tl = scratch_active ? scratch_rd_tl_data : lb_rd_tl_data;
    wire [15:0] disp_tr = scratch_active ? scratch_rd_tr_data : lb_rd_tr_data;
    wire [15:0] disp_bl = scratch_active ? scratch_rd_bl_data : lb_rd_bl_data;
    wire [15:0] disp_br = scratch_active ? scratch_rd_br_data : lb_rd_br_data;

    // ---- Per-slot metadata ----
    reg [9:0]  slot_line_y [0:2];
    reg        slot_valid  [0:2];
    reg        disp_valid = 1'b0;

    // ---- Mailbox CDC (35-bit payload: {line_base[29:0], is_scratch, target_id[1:0], epoch[1:0]}) ----
    localparam PF_REQ_WIDTH = 35;
    reg [PF_REQ_WIDTH-1:0] pf_mbox_data = 35'd0;
    reg        pf_mbox_valid = 1'b0;
    reg        pf_mbox_consumed = 1'b0;
    reg [1:0]  pf_mbox_valid_sync = 2'b0;
    wire       pf_mbox_valid_axi = pf_mbox_valid_sync[1];
    reg [1:0]  pf_mbox_consumed_sync = 2'b0;
    wire       pf_mbox_consumed_hdmi = pf_mbox_consumed_sync[1];
    wire       pf_mbox_ready = (pf_mbox_consumed_hdmi == pf_mbox_valid);
    wire       pf_mbox_pending_axi = (pf_mbox_valid_axi != pf_mbox_consumed);

    always_ff @(posedge axi_clk) begin
        if (axi_core_rst) pf_mbox_valid_sync <= 2'b0;
        else pf_mbox_valid_sync <= {pf_mbox_valid_sync[0], pf_mbox_valid};
    end
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_core_rst) pf_mbox_consumed_sync <= 2'b0;
        else pf_mbox_consumed_sync <= {pf_mbox_consumed_sync[0], pf_mbox_consumed};
    end

    // ---- Prefetch control ----
    reg        pf_req_phase = 1'b0;
    reg        pf_ack_sync1 = 1'b0, pf_ack_sync2 = 1'b0;
    reg [1:0]  pf_epoch = 2'd0;
    reg [1:0]  pf_ack_epoch_axi = 2'd0;
    reg [1:0]  pf_ack_epoch_sync1 = 2'd0, pf_ack_epoch_sync2 = 2'd0;
    reg        pf_busy = 1'b0;
    reg [19:0] pf_busy_timer = 20'd0;

    // Rolling reuse
    reg        pf_need_bot_fetch = 1'b0;
    reg [9:0]  pf_bot_line = 10'd0;
    reg [1:0]  pf_bot_slot = 2'd0;

    // Deferred role commit
    reg        role_rotate_pending = 1'b0;
    reg [1:0]  pend_top = 2'd0, pend_bot = 2'd1, pend_fill = 2'd2;
    reg [9:0]  pf_new_top_y = 10'd0;
    reg [9:0]  pf_new_bot_y = 10'd0;

    // Track last fetch
    reg [1:0]  pf_last_slot = 2'd0;
    reg [9:0]  pf_last_line_y = 10'd0;

    // Debug counters
    (* preserve *) reg [7:0]  pf_timeout_cnt = 8'd0;
    (* preserve *) reg [7:0]  dim_changed_cnt = 8'd0;
    (* preserve *) reg [15:0] stale_line_cnt = 16'd0;
    (* preserve *) reg [7:0]  frame_commit_cnt = 8'd0;
    (* preserve *) reg        frame_change_ever = 1'b0;

    // Display pipeline
    reg        de_d1 = 1'b0, de_d2 = 1'b0;
    reg [7:0]  frac_x_d1 = 8'd0, frac_x_d2 = 8'd0;
    reg [7:0]  frac_y_d1 = 8'd0, frac_y_d2 = 8'd0;

    wire pf_ack_done = (pf_ack_sync2 == pf_req_phase) && (pf_ack_epoch_sync2 == pf_epoch);

    // ---- Source-aware validity ----
    // Cache validity (for normal display)
    wire cache_top_ok = slot_valid[role_top] && (slot_line_y[role_top] == pf_need_top);
    wire cache_bot_ok = !need_vertical_pair
                     || (slot_valid[role_bot] && (slot_line_y[role_bot] == pf_need_bot))
                     || (pf_need_top == pf_need_bot);
    wire cache_cur_ok = disp_valid
                     && slot_valid[role_top] && (slot_line_y[role_top] == vga_y_mapped)
                     && (!need_vertical_pair
                         || (slot_valid[role_bot] && (slot_line_y[role_bot] == vga_y_next))
                         || (vga_y_mapped == vga_y_next));
    wire can_reuse_bot_as_top = slot_valid[role_bot] && (slot_line_y[role_bot] == pf_need_top);

    // Scratch validity (for frame-transition display)
    wire scratch_cur_ok = scratch_top_valid && (scratch_top_y == vga_y_mapped)
                       && (!need_vertical_pair
                           || (scratch_bot_valid && (scratch_bot_y == vga_y_next))
                           || (vga_y_mapped == vga_y_next));

    // Active validity: depends on display source
    wire cur_lines_ok = scratch_active ? scratch_cur_ok : cache_cur_ok;

    // Frame commit
    wire frame_commit = !dispi_en_hdmi && frame_changed_pending && pixel_y == 12'd719 && !de;

    // Handoff condition: cache has correct pair for the NEXT active line
    wire handoff_ok = scratch_active
                   && slot_valid[0] && (slot_line_y[0] == pf_need_top)
                   && (!need_vertical_pair
                       || (slot_valid[1] && (slot_line_y[1] == pf_need_bot))
                       || (pf_need_top == pf_need_bot));

    // Debug output
    // [31]    scratch_active
    // [30:24] frame_commit_cnt[6:0]
    // [23:16] pf_timeout_cnt[7:0]
    // [15:8]  stale_line_cnt[15:8]
    // [7]     dim_ever
    // [6]     fchg_ever
    // [5]     disp_sel
    // [4]     pub_sel
    // [3]     valid
    // [2]     cur_ok
    // [1]     rot_pend
    // [0]     frame_pend
    assign dbg_scaler_state = {scratch_active, frame_commit_cnt[6:0],
                               pf_timeout_cnt,
                               stale_line_cnt[15:8],
                               |dim_changed_cnt, frame_change_ever,
                               frame_disp_sel, frame_rd_sel_hdmi,
                               disp_valid, cur_lines_ok,
                               role_rotate_pending, frame_changed_pending};

    // ======== Main HDMI control always_ff ========
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_core_rst) begin
            role_top            <= 2'd0;
            role_bot            <= 2'd1;
            role_fill           <= 2'd2;
            slot_valid[0]       <= 1'b0;
            slot_valid[1]       <= 1'b0;
            slot_valid[2]       <= 1'b0;
            slot_line_y[0]      <= 10'h3FF;
            slot_line_y[1]      <= 10'h3FF;
            slot_line_y[2]      <= 10'h3FF;
            disp_valid          <= 1'b0;
            frame_disp_sel      <= 1'b0;
            frame_boot_sel      <= 1'b0;
            frame_changed_pending <= 1'b0;
            ft_state            <= FT_IDLE;
            scratch_active      <= 1'b0;
            scratch_top_valid   <= 1'b0;
            scratch_bot_valid   <= 1'b0;
            scratch_top_y       <= 10'h3FF;
            scratch_bot_y       <= 10'h3FF;
            pf_mbox_data        <= 35'd0;
            pf_mbox_valid       <= 1'b0;
            pf_req_phase        <= 1'b0;
            pf_ack_sync1        <= 1'b0;
            pf_ack_sync2        <= 1'b0;
            pf_epoch            <= 2'd0;
            pf_ack_epoch_sync1  <= 2'd0;
            pf_ack_epoch_sync2  <= 2'd0;
            pf_busy             <= 1'b0;
            pf_busy_timer       <= 20'd0;
            pf_need_bot_fetch   <= 1'b0;
            pf_bot_line         <= 10'd0;
            pf_bot_slot         <= 2'd0;
            pf_last_slot        <= 2'd0;
            pf_last_line_y      <= 10'd0;
            role_rotate_pending <= 1'b0;
            pend_top            <= 2'd0;
            pend_bot            <= 2'd1;
            pend_fill           <= 2'd2;
            pf_new_top_y        <= 10'd0;
            pf_new_bot_y        <= 10'd0;
            pf_need_top         <= 10'd0;
            pf_need_bot         <= 10'd0;
            pf_timeout_cnt      <= 8'd0;
            dim_changed_cnt     <= 8'd0;
            stale_line_cnt      <= 16'd0;
            frame_commit_cnt    <= 8'd0;
            frame_change_ever   <= 1'b0;
            de_d1               <= 1'b0;
            de_d2               <= 1'b0;
            frac_x_d1           <= 8'd0;
            frac_x_d2           <= 8'd0;
            frac_y_d1           <= 8'd0;
            frac_y_d2           <= 8'd0;
        end else begin
            pf_ack_sync1 <= pf_ack_axi;
            pf_ack_sync2 <= pf_ack_sync1;
            pf_ack_epoch_sync1 <= pf_ack_epoch_axi;
            pf_ack_epoch_sync2 <= pf_ack_epoch_sync1;

            // ---- Frame change detection (suppressed during transition) ----
            if (!dispi_en_hdmi && frame_rd_sel_hdmi != frame_disp_sel && !frame_changed_pending && ft_state == FT_IDLE) begin
                frame_changed_pending <= 1'b1;
                frame_change_ever     <= 1'b1;
            end

            // ---- Frame transition trigger (pixel_y==719, !de) ----
            if (frame_commit && ft_state == FT_IDLE) begin
                frame_boot_sel        <= frame_rd_sel_hdmi;
                frame_changed_pending <= 1'b0;
                ft_state              <= FT_PRELOAD_TOP;
                scratch_top_valid     <= 1'b0;
                scratch_bot_valid     <= 1'b0;
                if (!(&frame_commit_cnt))
                    frame_commit_cnt <= frame_commit_cnt + 8'd1;
                // Cancel in-flight cache work
                pf_busy               <= 1'b0;
                pf_busy_timer         <= 20'd0;
                pf_need_bot_fetch     <= 1'b0;
                role_rotate_pending   <= 1'b0;
                pf_mbox_valid         <= pf_mbox_consumed_hdmi;
                pf_epoch              <= pf_epoch + 2'd1;
            end

            // ---- Scratch preload (vblank only: !de && pixel_y==0) ----
            // ---- Scratch preload: launch top ----
            if (ft_state == FT_PRELOAD_TOP && !pf_busy && pf_mbox_ready && !de && pixel_y == 12'd0) begin
                pf_mbox_data   <= {pf_need_top_base, 1'b1, 2'd0, pf_epoch};  // is_scratch=1, target=0 (top)
                pf_mbox_valid  <= ~pf_mbox_valid;
                pf_req_phase   <= ~pf_req_phase;
                pf_busy        <= 1'b1;
                ft_state       <= FT_PRELOAD_TOP_WAIT;
            end

            // ---- Scratch preload: top ACK ----
            if (ft_state == FT_PRELOAD_TOP_WAIT && pf_busy && pf_ack_done) begin
                pf_busy           <= 1'b0;
                pf_busy_timer     <= 20'd0;
                scratch_top_valid <= 1'b1;
                scratch_top_y     <= 10'd0;
                ft_state          <= FT_PRELOAD_BOT;
            end

            // ---- Scratch preload: launch bot (or skip) ----
            if (ft_state == FT_PRELOAD_BOT && !pf_busy && pf_mbox_ready && !de && pixel_y == 12'd0) begin
                if (need_vertical_pair) begin
                    pf_mbox_data   <= {pf_need_bot_base, 1'b1, 2'd1, pf_epoch};  // is_scratch=1, target=1 (bot)
                    pf_mbox_valid  <= ~pf_mbox_valid;
                    pf_req_phase   <= ~pf_req_phase;
                    pf_busy        <= 1'b1;
                    ft_state       <= FT_PRELOAD_BOT_WAIT;
                end else begin
                    ft_state <= FT_SCRATCH_ACTIVE;
                end
            end

            // ---- Scratch preload: bot ACK ----
            if (ft_state == FT_PRELOAD_BOT_WAIT && pf_busy && pf_ack_done) begin
                pf_busy           <= 1'b0;
                pf_busy_timer     <= 20'd0;
                scratch_bot_valid <= 1'b1;
                scratch_bot_y     <= 10'd1;
                ft_state          <= FT_SCRATCH_ACTIVE;
            end

            // ---- Preload timeout (preload wait states only) ----
            if ((ft_state == FT_PRELOAD_TOP_WAIT || ft_state == FT_PRELOAD_BOT_WAIT) && pf_busy && !pf_ack_done) begin
                pf_busy_timer <= pf_busy_timer + 20'd1;
                if (&pf_busy_timer) begin
                    pf_busy  <= 1'b0;
                    ft_state <= FT_IDLE;  // abort, hold old frame
                    if (!(&pf_timeout_cnt))
                        pf_timeout_cnt <= pf_timeout_cnt + 8'd1;
                end
            end

            // ---- Scratch activation (vblank commit) ----
            if (ft_state == FT_SCRATCH_ACTIVE && !de && pixel_y == 12'd0 &&
                scratch_top_valid && (scratch_bot_valid || !need_vertical_pair)) begin
                // Atomic switch to new frame via scratch
                frame_disp_sel        <= frame_boot_sel;
                frame_changed_pending <= 1'b0;
                scratch_active        <= 1'b1;
                disp_valid            <= 1'b1;
                // Invalidate cache (old frame data, safe since scratch is now displaying)
                slot_valid[0]         <= 1'b0;
                slot_valid[1]         <= 1'b0;
                slot_valid[2]         <= 1'b0;
                role_top              <= 2'd0;
                role_bot              <= 2'd1;
                role_fill             <= 2'd2;
                // Begin cache seeding
                ft_state              <= FT_SEED_TOP;
            end

            // ---- Cache seeding (while scratch is active) ----
            // Seed cache slot 0 with pf_need_top, slot 1 with pf_need_bot
            if (ft_state == FT_SEED_TOP && !pf_busy && pf_mbox_ready) begin
                pf_mbox_data   <= {pf_need_top_base, 1'b0, 2'd0, pf_epoch};  // cache slot 0
                pf_mbox_valid  <= ~pf_mbox_valid;
                pf_req_phase   <= ~pf_req_phase;
                pf_last_slot   <= 2'd0;
                pf_last_line_y <= pf_need_top;
                pf_busy        <= 1'b1;
                pf_new_top_y   <= pf_need_top;
                pf_new_bot_y   <= pf_need_bot;
                if (need_vertical_pair && pf_need_top != pf_need_bot)
                    ft_state <= FT_SEED_BOT;
                else
                    ft_state <= FT_HANDOFF_READY;
            end

            if (ft_state == FT_SEED_BOT && !pf_busy && pf_mbox_ready) begin
                pf_mbox_data   <= {pf_need_bot_base, 1'b0, 2'd1, pf_epoch};  // cache slot 1
                pf_mbox_valid  <= ~pf_mbox_valid;
                pf_req_phase   <= ~pf_req_phase;
                pf_last_slot   <= 2'd1;
                pf_last_line_y <= pf_need_bot;
                pf_busy        <= 1'b1;
                ft_state       <= FT_HANDOFF_READY;
            end

            // Seed ACK: mark slots valid (reuses normal completion but only during seeding)
            if ((ft_state == FT_SEED_BOT || ft_state == FT_HANDOFF_READY) && pf_busy && pf_ack_done) begin
                pf_busy       <= 1'b0;
                pf_busy_timer <= 20'd0;
                slot_valid[pf_last_slot]  <= 1'b1;
                slot_line_y[pf_last_slot] <= pf_last_line_y;
            end else if ((ft_state == FT_SEED_BOT || ft_state == FT_HANDOFF_READY) && pf_busy) begin
                pf_busy_timer <= pf_busy_timer + 20'd1;
                if (&pf_busy_timer) begin
                    pf_busy <= 1'b0;
                    // Seed timeout: stay on scratch, re-evaluate next line
                    if (!(&pf_timeout_cnt))
                        pf_timeout_cnt <= pf_timeout_cnt + 8'd1;
                end
            end

            // ---- Handoff: scratch -> cache (at hblank when cache ready for next line) ----
            if (ft_state == FT_HANDOFF_READY && !pf_busy && handoff_ok && !de) begin
                scratch_active <= 1'b0;
                role_top       <= 2'd0;
                role_bot       <= need_vertical_pair ? 2'd1 : 2'd0;
                role_fill      <= 2'd2;
                ft_state       <= FT_IDLE;
            end

            // Chase rule: if seed target moved, re-seed
            if (ft_state == FT_HANDOFF_READY && !pf_busy && !handoff_ok && !de) begin
                // Seed target is stale — epoch bump and re-seed
                pf_epoch      <= pf_epoch + 2'd1;
                slot_valid[0] <= 1'b0;
                slot_valid[1] <= 1'b0;
                ft_state      <= FT_SEED_TOP;
            end

            // ---- Mode change (highest priority) ----
            if (dim_changed || dispi_src_changed_hdmi) begin
                disp_valid            <= 1'b0;
                scratch_active        <= 1'b0;
                ft_state              <= FT_IDLE;
                role_rotate_pending   <= 1'b0;
                pf_busy               <= 1'b0;
                pf_busy_timer         <= 20'd0;
                pf_need_bot_fetch     <= 1'b0;
                slot_valid[0]         <= 1'b0;
                slot_valid[1]         <= 1'b0;
                slot_valid[2]         <= 1'b0;
                scratch_top_valid     <= 1'b0;
                scratch_bot_valid     <= 1'b0;
                pf_mbox_valid         <= pf_mbox_consumed_hdmi;
                pf_epoch              <= pf_epoch + 2'd1;
                if (!(&dim_changed_cnt))
                    dim_changed_cnt <= dim_changed_cnt + 8'd1;
            end

            // ---- Normal prefetch completion (only in FT_IDLE, not during transition) ----
            if (!dim_changed && !frame_commit && ft_state == FT_IDLE && pf_busy && pf_ack_done) begin
                pf_busy       <= 1'b0;
                pf_busy_timer <= 20'd0;
                slot_valid[pf_last_slot]  <= 1'b1;
                slot_line_y[pf_last_slot] <= pf_last_line_y;

                if (pf_need_bot_fetch && pf_mbox_ready) begin
                    pf_need_bot_fetch <= 1'b0;
                    pf_mbox_data      <= {pf_need_bot_base, 1'b0, pf_bot_slot, pf_epoch};
                    pf_mbox_valid     <= ~pf_mbox_valid;
                    pf_req_phase      <= ~pf_req_phase;
                    pf_last_slot      <= pf_bot_slot;
                    pf_last_line_y    <= pf_bot_line;
                    pf_busy           <= 1'b1;
                    pf_new_bot_y      <= pf_bot_line;
                end else begin
                    role_rotate_pending <= 1'b1;
                end
            end else if (!dim_changed && !frame_commit && ft_state == FT_IDLE && pf_busy) begin
                pf_busy_timer <= pf_busy_timer + 20'd1;
                if (&pf_busy_timer) begin
                    pf_busy           <= 1'b0;
                    pf_need_bot_fetch <= 1'b0;
                    if (!(&pf_timeout_cnt))
                        pf_timeout_cnt <= pf_timeout_cnt + 8'd1;
                end
            end

            // ---- Role commit at hblank (only in FT_IDLE) ----
            if (!dim_changed && !frame_commit && ft_state == FT_IDLE && role_rotate_pending && !de) begin
                role_top            <= pend_top;
                role_bot            <= pend_bot;
                role_fill           <= pend_fill;
                disp_valid          <= 1'b1;
                role_rotate_pending <= 1'b0;
            end

            // ---- Normal prefetch launch (only in FT_IDLE) ----
            if (!dim_changed && !frame_commit && ft_state == FT_IDLE && !scratch_active &&
                pixel_x == 12'd2 && !pf_busy && !role_rotate_pending && pf_mbox_ready &&
                src_valid && pixel_y < 12'd719) begin

                if (cache_top_ok && cache_bot_ok) begin
                    // Same pair
                end else if (can_reuse_bot_as_top) begin
                    // Advance-by-one
                    pf_mbox_data      <= {pf_need_bot_base, 1'b0, role_fill, pf_epoch};
                    pf_mbox_valid     <= ~pf_mbox_valid;
                    pf_req_phase      <= ~pf_req_phase;
                    pf_last_slot      <= role_fill;
                    pf_last_line_y    <= pf_need_bot;
                    pf_busy           <= 1'b1;
                    pf_new_top_y      <= pf_need_top;
                    pf_new_bot_y      <= pf_need_bot;
                    pend_top          <= role_bot;
                    pend_bot          <= role_fill;
                    pend_fill         <= role_top;
                    pf_need_bot_fetch <= 1'b0;
                end else begin
                    // Skip-ahead
                    slot_valid[0]     <= 1'b0;
                    slot_valid[1]     <= 1'b0;
                    slot_valid[2]     <= 1'b0;
                    pf_mbox_data      <= {pf_need_top_base, 1'b0, role_fill, pf_epoch};
                    pf_mbox_valid     <= ~pf_mbox_valid;
                    pf_req_phase      <= ~pf_req_phase;
                    pf_last_slot      <= role_fill;
                    pf_last_line_y    <= pf_need_top;
                    pf_busy           <= 1'b1;
                    pf_new_top_y      <= pf_need_top;
                    pf_new_bot_y      <= pf_need_bot;
                    if (need_vertical_pair && pf_need_top != pf_need_bot) begin
                        pf_need_bot_fetch <= 1'b1;
                        pf_bot_line       <= pf_need_bot;
                        pf_bot_slot       <= role_top;
                    end else begin
                        pf_need_bot_fetch <= 1'b0;
                    end
                    pend_top          <= role_fill;
                    pend_bot          <= role_top;
                    pend_fill         <= role_bot;
                end
            end

            // ---- 2-stage line-start pipeline ----
            // Stage 1 (pixel_x==0): register look-ahead pair from combinational mapping
            if (pixel_x == 12'd0) begin
                pf_need_top <= pf_need_top_comb;
                pf_need_bot <= pf_need_bot_comb;
            end

            // Stage 2 (pixel_x==1): compute line bases from registered pair
            // The multiply/shift uses the stable registered values, not the
            // combinational chain. Launch decision moves to pixel_x==2.
            if (pixel_x == 12'd1) begin
                if (dispi_en_hdmi) begin
                    pf_need_top_base <= 30'h0370_0000
                                     + pf_need_top * dispi_stride_hdmi;
                    pf_need_bot_base <= 30'h0370_0000
                                     + pf_need_bot * dispi_stride_hdmi;
                end else begin
                    pf_need_top_base <= (pf_active_frame_sel ? FB_BASE : (FB_BASE + FB_SIZE))
                                     + ({20'd0, pf_need_top} << 10)
                                     + ({20'd0, pf_need_top} << 9)
                                     + ({20'd0, pf_need_top} << 6);
                    pf_need_bot_base <= (pf_active_frame_sel ? FB_BASE : (FB_BASE + FB_SIZE))
                                     + ({20'd0, pf_need_bot} << 10)
                                     + ({20'd0, pf_need_bot} << 9)
                                     + ({20'd0, pf_need_bot} << 6);
                end
            end

            // ---- Pipeline registers ----
            de_d1 <= in_active;
            de_d2 <= de_d1;
            if (in_active) begin
                frac_x_d1 <= vga_x_frac;
                if ((text_mode && !text_400) || !cur_lines_ok || vga_y_mapped == vga_y_next)
                    frac_y_d1 <= 8'd0;
                else
                    frac_y_d1 <= vga_y_frac;
            end else begin
                frac_x_d1 <= 8'd0;
                frac_y_d1 <= 8'd0;
            end
            frac_x_d2 <= frac_x_d1;
            frac_y_d2 <= frac_y_d1;

            // Diagnostic
            if (in_active && !cur_lines_ok && !(&stale_line_cnt))
                stale_line_cnt <= stale_line_cnt + 16'd1;
        end
    end

    // ---- Blend pipeline (uses display mux output) ----

    // RGB565 -> RGB888 (4 taps from display mux)
    wire [7:0] tl_r = {disp_tl[15:11], disp_tl[15:13]};
    wire [7:0] tl_g = {disp_tl[10:5],  disp_tl[10:9]};
    wire [7:0] tl_b = {disp_tl[4:0],   disp_tl[4:2]};
    wire [7:0] tr_r = {disp_tr[15:11], disp_tr[15:13]};
    wire [7:0] tr_g = {disp_tr[10:5],  disp_tr[10:9]};
    wire [7:0] tr_b = {disp_tr[4:0],   disp_tr[4:2]};
    wire [7:0] bl_r = {disp_bl[15:11], disp_bl[15:13]};
    wire [7:0] bl_g = {disp_bl[10:5],  disp_bl[10:9]};
    wire [7:0] bl_b = {disp_bl[4:0],   disp_bl[4:2]};
    wire [7:0] br_r = {disp_br[15:11], disp_br[15:13]};
    wire [7:0] br_g = {disp_br[10:5],  disp_br[10:9]};
    wire [7:0] br_b = {disp_br[4:0],   disp_br[4:2]};

    // H-weights: text_720 4-phase or bilinear
    wire [1:0] text_phase = (frac_x_d2 < 8'd64)  ? 2'd0 :
                             (frac_x_d2 > 8'd192) ? 2'd1 :
                             (frac_x_d2 > 8'd128) ? 2'd2 : 2'd3;
    wire [8:0] text_wx_l = (text_phase == 2'd0) ? 9'd256 :
                            (text_phase == 2'd1) ? 9'd0   :
                            (text_phase == 2'd2) ? 9'd64  : 9'd192;
    wire [8:0] text_wx_r = 9'd256 - text_wx_l;
    wire [8:0] wx_l = text_720 ? text_wx_l : (9'd256 - {1'b0, frac_x_d2});
    wire [8:0] wx_r = text_720 ? text_wx_r : {1'b0, frac_x_d2};

    // H-blend
    wire [17:0] ht_r = tl_r * wx_l + tr_r * wx_r;
    wire [17:0] ht_g = tl_g * wx_l + tr_g * wx_r;
    wire [17:0] ht_b = tl_b * wx_l + tr_b * wx_r;
    wire [17:0] hb_r = bl_r * wx_l + br_r * wx_r;
    wire [17:0] hb_g = bl_g * wx_l + br_g * wx_r;
    wire [17:0] hb_b = bl_b * wx_l + br_b * wx_r;
    wire [7:0] htop_r = ht_r[15:8], htop_g = ht_g[15:8], htop_b = ht_b[15:8];
    wire [7:0] hbot_r = hb_r[15:8], hbot_g = hb_g[15:8], hbot_b = hb_b[15:8];

    // V-weights: text_400 9-phase or bilinear
    wire [3:0] text_y_phase =
        (frac_y_d2 < 8'd16)  ? 4'd0 : (frac_y_d2 < 8'd43)  ? 4'd1 :
        (frac_y_d2 < 8'd71)  ? 4'd2 : (frac_y_d2 < 8'd99)  ? 4'd3 :
        (frac_y_d2 < 8'd128) ? 4'd4 : (frac_y_d2 < 8'd156) ? 4'd5 :
        (frac_y_d2 < 8'd185) ? 4'd6 : (frac_y_d2 < 8'd213) ? 4'd7 : 4'd8;
    wire [8:0] text_wy_t =
        (text_y_phase == 4'd0) ? 9'd256 : (text_y_phase == 4'd1) ? 9'd256 :
        (text_y_phase == 4'd2) ? 9'd224 : (text_y_phase == 4'd3) ? 9'd192 :
        (text_y_phase == 4'd4) ? 9'd160 : (text_y_phase == 4'd5) ? 9'd96  :
        (text_y_phase == 4'd6) ? 9'd64  : (text_y_phase == 4'd7) ? 9'd32  : 9'd0;
    wire [8:0] text_wy_b = 9'd256 - text_wy_t;
    wire [8:0] wy_t = text_400 ? text_wy_t : (9'd256 - {1'b0, frac_y_d2});
    wire [8:0] wy_b = text_400 ? text_wy_b : {1'b0, frac_y_d2};

    // V-blend
    wire [17:0] vb_r = htop_r * wy_t + hbot_r * wy_b;
    wire [17:0] vb_g = htop_g * wy_t + hbot_g * wy_b;
    wire [17:0] vb_b = htop_b * wy_t + hbot_b * wy_b;
    wire [7:0] out_r = vb_r[15:8], out_g = vb_g[15:8], out_b = vb_b[15:8];

    // Output
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_core_rst)
            hdmi_rgb <= 24'd0;
        else if (de_d2 && src_valid && disp_valid)
            hdmi_rgb <= {out_r, out_g, out_b};
        else
            hdmi_rgb <= 24'd0;
    end

    // ======== AXI prefetch engine ========
    reg        pf_ack_axi = 1'b0;
    reg        pf_is_scratch_axi;
    reg [1:0]  pf_target_axi;      // slot_id (cache) or top/bot (scratch)
    reg [5:0]  pf_word_cnt;
    reg [3:0]  pf_pix_cnt;

    localparam PF_IDLE = 3'd0, PF_AR = 3'd2, PF_R = 3'd3, PF_STORE = 3'd4;
    reg [2:0]  pf_state = PF_IDLE;
    reg [15:0] pf_watchdog = 16'd0;

    // Line base: precomputed in hdmi_clk, carried through mailbox.
    // AR path is just registered base + small word offset.
    reg [29:0] pf_line_base_axi;  // frame_base + line*stride (from mailbox)
    wire [29:0] pf_ddr_addr = pf_line_base_axi + ({24'd0, pf_word_cnt} << 5);

    // Words per line: stride / 32. For stride=2048: 64 words, last index=63.
    // Compute in 7 bits, subtract 1, then take low 6 bits (63 fits in 6 bits).
    wire [6:0] dispi_words = dispi_stride_axi[11:5];  // stride / 32 (7 bits, max 64)
    wire [5:0] pf_max_word = dispi_en_axi ? (dispi_words - 7'd1) : 6'd49;

    reg [255:0] pf_rdata;

    always_ff @(posedge axi_clk) begin
        if (axi_core_rst) begin
            pf_ack_axi         <= 1'b0;
            pf_ack_epoch_axi   <= 2'd0;
            pf_is_scratch_axi  <= 1'b0;
            pf_target_axi      <= 2'd0;
            pf_word_cnt        <= 6'd0;
            pf_pix_cnt         <= 4'd0;
            pf_rdata           <= 256'd0;
            pf_state           <= PF_IDLE;
            pf_watchdog        <= 16'd0;
            lb_wr_en           <= 1'b0;
            scratch_wr_en_top  <= 1'b0;
            scratch_wr_en_bot  <= 1'b0;
            pf_mbox_consumed   <= 1'b0;
            pf_line_base_axi   <= FB_BASE;
        end else begin
            lb_wr_en          <= 1'b0;
            scratch_wr_en_top <= 1'b0;
            scratch_wr_en_bot <= 1'b0;

            case (pf_state)
                PF_IDLE: begin
                    pf_watchdog <= 16'd0;
                    if (pf_mbox_pending_axi) begin
                        pf_line_base_axi  <= pf_mbox_data[34:5];
                        pf_is_scratch_axi <= pf_mbox_data[4];
                        pf_target_axi     <= pf_mbox_data[3:2];
                        pf_ack_epoch_axi  <= pf_mbox_data[1:0];
                        pf_mbox_consumed  <= ~pf_mbox_consumed;
                        pf_word_cnt       <= 6'd0;
                        pf_state          <= PF_AR;
                    end
                end

                PF_AR: begin
                    pf_watchdog <= pf_watchdog + 16'd1;
                    if (m_axi_arready && m_axi_arvalid)
                        pf_state <= PF_R;
                    else if (&pf_watchdog) begin
                        pf_ack_axi <= ~pf_ack_axi;
                        pf_state   <= PF_IDLE;
                    end
                end

                PF_R: begin
                    pf_watchdog <= pf_watchdog + 16'd1;
                    if (m_axi_rvalid) begin
                        pf_rdata   <= m_axi_rdata;
                        pf_pix_cnt <= 4'd0;
                        pf_state   <= PF_STORE;
                    end else if (&pf_watchdog) begin
                        pf_ack_axi <= ~pf_ack_axi;
                        pf_state   <= PF_IDLE;
                    end
                end

                PF_STORE: begin
                    if (pf_is_scratch_axi) begin
                        // Write to scratch RAMs
                        if (pf_target_axi[0])
                            scratch_wr_en_bot <= 1'b1;
                        else
                            scratch_wr_en_top <= 1'b1;
                        scratch_wr_addr <= {pf_word_cnt[5:0], pf_pix_cnt};
                        scratch_wr_data <= pf_rdata[pf_pix_cnt*16 +: 16];
                    end else begin
                        // Write to cache RAMs (all 4, slot selected by address)
                        lb_wr_en   <= 1'b1;
                        lb_wr_addr <= {pf_target_axi, pf_word_cnt[5:0], pf_pix_cnt};
                        lb_wr_data <= pf_rdata[pf_pix_cnt*16 +: 16];
                    end
                    pf_pix_cnt <= pf_pix_cnt + 4'd1;

                    if (pf_pix_cnt == 4'd15) begin
                        if (pf_word_cnt == pf_max_word) begin
                            pf_ack_axi <= ~pf_ack_axi;
                            pf_state   <= PF_IDLE;
                        end else begin
                            pf_word_cnt <= pf_word_cnt + 6'd1;
                            pf_state    <= PF_AR;
                        end
                    end
                end
            endcase
        end
    end

    assign m_axi_araddr  = pf_ddr_addr;
    assign m_axi_arvalid = (pf_state == PF_AR);
    assign m_axi_rready  = (pf_state == PF_R);

endmodule
