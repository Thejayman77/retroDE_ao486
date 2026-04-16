// ============================================================================
// ao486_video_source.sv
//
// Per-core video source adapter for ao486.
//
// Captures ao486 VGA pixels into LPDDR4B via AXI4 write channel, tracks
// source dimensions, resolves double-buffering, and presents a generic
// source descriptor to the shared video backend.
//
// Three clock domains:
//   vga_clk  (ao486_clk, ~90 MHz) — pixel capture, write buffer fill
//   hdmi_clk (sys_clk)            — source descriptor output, CDC targets
//   axi_clk  (emif_clk, ~310 MHz) — DDR write transactions
//
// The video backend never sees ao486-specific state (DISPI, frame toggle,
// text mode heuristics). It only receives the source descriptor outputs.
// ============================================================================

module ao486_video_source #(
    parameter [29:0] FB_BASE = 30'h03F0_0000   // 63 MB offset (above ao486 RAM)
) (
    // ----- VGA input (vga_clk domain) -----
    input  logic        vga_clk,
    input  logic        vga_rst,       // active-high, clears pipeline on core reboot
    input  logic        vga_ce,
    input  logic [7:0]  vga_r,
    input  logic [7:0]  vga_g,
    input  logic [7:0]  vga_b,
    input  logic        vga_hsync,
    input  logic        vga_vsync,
    input  logic        vga_blank_n,

    // ----- Clocks for CDC targets -----
    input  logic        hdmi_clk,
    input  logic        hdmi_rst,      // active-high, synchronous to hdmi_clk
    input  logic        axi_clk,
    input  logic        axi_rst,       // active-high, synchronous to axi_clk

    // ----- AXI4 write channel (axi_clk domain) -----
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

    // ----- DISPI SVGA source (clk_sys domain, CDC'd internally) -----
    input  logic        dispi_enabled,
    input  logic [10:0] dispi_xres,
    input  logic [10:0] dispi_yres,
    input  logic [20:0] dispi_stride,
    input  logic        dispi_source_changed,

    // ----- Source descriptor output (hdmi_clk domain) -----
    output logic [10:0] src_width,
    output logic [10:0] src_height,
    output logic [20:0] src_stride,
    output logic [29:0] src_fb_base,      // resolved readable frame address
    output logic [1:0]  src_scale_policy, // 0=GRAPHICS, 1=TEXT, 2=PIXEL_ART, 3=RESERVED
    output logic        src_valid,
    output logic        src_changed,      // pulse: dimensions/mode changed (NOT frame flip)

    // ----- Debug -----
    output logic [31:0] dbg_vga_capture
);

    // Scale policy constants
    localparam [1:0] SCALE_GRAPHICS  = 2'd0;
    localparam [1:0] SCALE_TEXT      = 2'd1;
    // SCALE_PIXEL_ART = 2'd2, SCALE_RESERVED = 2'd3 — defined but unused for ao486

    // AXI4 write channel constants
    assign m_axi_awburst = 2'b01;       // INCR
    assign m_axi_awid    = 7'd1;        // ID=1 (distinct from CPU ID=0)
    assign m_axi_awlen   = 8'd0;        // single-beat
    assign m_axi_awsize  = 3'b101;      // 32 bytes

    localparam [29:0] FB_SIZE  = 30'h0010_0000; // 1 MB per frame (>= 800*480*2)
    localparam [20:0] VGA_STRIDE = 21'd1600;    // 800 pixels * 2 bytes (RGB565)
    localparam [29:0] DISPI_VRAM_BASE = 30'h0370_0000;

    // ================================================================
    // Write path — VGA pixel capture -> DDR
    // ================================================================

    reg [9:0]   wr_x = 10'd0;
    reg [9:0]   wr_y = 10'd0;
    reg [9:0]   wr_width = 10'd0;
    reg [9:0]   wr_height = 10'd0;
    reg [9:0]   wr_active_max_y = 10'd0;
    reg         wr_line_had_pixels = 1'b0;
    reg         prev_hsync = 1'b0;
    reg         prev_vsync = 1'b0;

    wire hsync_rise = vga_hsync & ~prev_hsync;
    wire vsync_rise = vga_vsync & ~prev_vsync;

    // Frame write selector: toggles on vsync
    reg        frame_wr_sel = 1'b0;
    reg        frame_complete_sel = 1'b0;    // the frame that just finished writing
    reg        frame_complete_pending = 1'b0; // set at vsync, cleared when published
    reg        frame_pub_sel = 1'b0;         // published to backend after queue drains
    (* preserve *) reg frame_pub_err = 1'b0; // sticky: published frame == active write frame
    wire [29:0] fb_wr_base = frame_wr_sel ? (FB_BASE + FB_SIZE) : FB_BASE;

    // 16-pixel write buffer (256 bits = one AXI word)
    reg [255:0] wr_buf = 256'd0;
    reg [3:0]   wr_pix_cnt = 4'd0;
    reg [29:0]  wr_group_addr = FB_BASE;
    reg         wr_flush_full = 1'b0;
    reg         wr_flush_partial = 1'b0;
    reg [29:0]  wr_flush_addr = FB_BASE;
    reg [3:0]   wr_flush_cnt = 4'd0;

    // Toggle handshake: vga_clk -> axi_clk
    reg         wr_req_toggle = 1'b0;
    reg         wr_ack_sync1 = 1'b0, wr_ack_sync2 = 1'b0;
    reg         wr_pending = 1'b0;
    reg [19:0]  wr_pending_timer = 20'd0;

    localparam int WR_QUEUE_DEPTH = 16;
    localparam int WR_QUEUE_BITS  = $clog2(WR_QUEUE_DEPTH);

    logic [255:0] wr_queue_buf [0:WR_QUEUE_DEPTH-1];
    logic [29:0]  wr_queue_addr[0:WR_QUEUE_DEPTH-1];
    logic [31:0]  wr_queue_strb[0:WR_QUEUE_DEPTH-1];
    logic [WR_QUEUE_BITS-1:0] wr_queue_wptr = '0;
    logic [WR_QUEUE_BITS-1:0] wr_queue_rptr = '0;
    logic [WR_QUEUE_BITS:0]   wr_queue_count = '0;
    logic                     wr_queue_overflow = 1'b0;

    reg [255:0] wr_buf_latch = 256'd0;
    reg [29:0]  wr_addr_latch = 30'd0;
    reg [31:0]  wr_strb_latch = 32'hFFFFFFFF;

    wire wr_ack_done = (wr_ack_sync2 == wr_req_toggle);
    wire wr_queue_full = (wr_queue_count == WR_QUEUE_DEPTH);
    wire wr_queue_empty = (wr_queue_count == 0);
    wire wr_enqueue_full = wr_flush_full && !wr_queue_full;
    wire wr_enqueue_partial = !wr_flush_full && wr_flush_partial && !wr_queue_full;
    wire wr_enqueue_any = wr_enqueue_full || wr_enqueue_partial;
    wire wr_dequeue_any = !wr_pending && !wr_queue_empty;

    always_ff @(posedge vga_clk) begin
        if (vga_rst) begin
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
            frame_wr_sel           <= 1'b0;
            frame_complete_sel     <= 1'b0;
            frame_complete_pending <= 1'b0;
            frame_pub_sel          <= 1'b0;
            frame_pub_err          <= 1'b0;
        end else begin
            prev_hsync <= vga_hsync;
            prev_vsync <= vga_vsync;

            // Publish the COMPLETED frame only when:
            //   1. A completed frame is pending publication
            //   2. The write queue has fully drained
            //   3. No AXI write is in flight
            if (frame_complete_pending && wr_queue_empty && !wr_pending) begin
                frame_pub_sel          <= frame_complete_sel;
                frame_complete_pending <= 1'b0;
                // Error check: published frame must not equal the active write frame
                if (frame_complete_sel == frame_wr_sel)
                    frame_pub_err <= 1'b1;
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
                    wr_pending <= 1'b0;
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
                    wr_buf[wr_pix_cnt*16 +: 16] <= {vga_r[7:3], vga_g[7:2], vga_b[7:3]};
                    wr_pix_cnt <= wr_pix_cnt + 4'd1;
                    wr_x <= wr_x + 10'd1;
                    wr_line_had_pixels <= 1'b1;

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

            // End of line
            if (hsync_rise) begin
                if (wr_pix_cnt > 4'd0 && !wr_flush_full) begin
                    wr_flush_partial <= 1'b1;
                    wr_flush_addr    <= wr_group_addr;
                    wr_flush_cnt     <= wr_pix_cnt;
                end
                wr_pix_cnt <= 4'd0;
                wr_x <= 10'd0;

                if (wr_line_had_pixels) begin
                    if (wr_x > 10'd0) wr_width <= wr_x;
                    wr_active_max_y <= wr_y;
                    if (wr_y < 10'd511) wr_y <= wr_y + 10'd1;
                    wr_group_addr <= fb_wr_base + (({20'd0, wr_y} + 30'd1) << 10)
                                                + (({20'd0, wr_y} + 30'd1) << 9)
                                                + (({20'd0, wr_y} + 30'd1) << 6);
                end

                wr_line_had_pixels <= 1'b0;
            end

            // Start of frame
            if (vsync_rise) begin
                if (wr_active_max_y > 10'd0)
                    wr_height <= wr_active_max_y + 10'd1;
                wr_active_max_y <= 10'd0;
                wr_line_had_pixels <= 1'b0;
                wr_x <= 10'd0;
                wr_y <= 10'd0;
                wr_pix_cnt <= 4'd0;
                // Latch the just-completed frame BEFORE flipping to new frame.
                // frame_wr_sel currently points to the frame we just finished writing.
                frame_complete_sel     <= frame_wr_sel;
                frame_complete_pending <= 1'b1;
                frame_wr_sel           <= ~frame_wr_sel;
                wr_group_addr <= (~frame_wr_sel) ? (FB_BASE + FB_SIZE) : FB_BASE;
                wr_flush_full <= 1'b0;
                wr_flush_partial <= 1'b0;
            end
        end
    end

    // Toggle handshake for width/height CDC (vga_clk -> hdmi_clk)
    reg [9:0]  dim_lat_width = 10'd640;
    reg [9:0]  dim_lat_height = 10'd480;
    reg        dim_toggle = 1'b0;
    reg        frame_valid = 1'b0;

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
            frame_valid    <= 1'b1;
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
    // Write-path debug: overflow detection + queue high-water mark
    (* preserve *) reg        wr_overflow_ever = 1'b0;
    (* preserve *) reg [4:0]  wr_queue_highwater = 5'd0;
    (* preserve *) reg [7:0]  wr_overflow_cnt = 8'd0;  // per-frame overflow count
    (* preserve *) reg [7:0]  wr_overflow_latch = 8'd0; // latched from previous frame

    always_ff @(posedge vga_clk) begin
        if (vga_rst) begin
            wr_overflow_ever   <= 1'b0;
            wr_queue_highwater <= 5'd0;
            wr_overflow_cnt    <= 8'd0;
            wr_overflow_latch  <= 8'd0;
        end else begin
            if (wr_queue_overflow) begin
                wr_overflow_ever <= 1'b1;
                if (!(&wr_overflow_cnt))
                    wr_overflow_cnt <= wr_overflow_cnt + 8'd1;
            end
            if ({1'b0, wr_queue_count[WR_QUEUE_BITS-1:0]} > {1'b0, wr_queue_highwater[3:0]})
                wr_queue_highwater <= wr_queue_count[WR_QUEUE_BITS:0];
            // Latch + reset at vsync
            if (vsync_rise) begin
                wr_overflow_latch <= wr_overflow_cnt;
                wr_overflow_cnt   <= 8'd0;
            end
        end
    end

    // dbg_vga_capture:
    // [31]    overflow_ever
    // [30]    frame_pub_err (sticky: published == active write)
    // [29]    frame_complete_pending
    // [28]    frame_complete_sel
    // [27:24] queue_highwater
    // [23:20] frame_pub_sel, frame_wr_sel, frame_complete_sel, 0
    // [19:16] overflow_per_frame[7:4]
    // [15:6]  wr_y
    // [5:0]   overflow_per_frame[5:0]
    assign dbg_vga_capture = {wr_overflow_ever, frame_pub_err,
                              frame_complete_pending, frame_complete_sel,
                              wr_queue_highwater[3:0],
                              frame_pub_sel, frame_wr_sel, frame_complete_sel, 1'b0,
                              wr_overflow_latch[7:4],
                              wr_y,
                              wr_overflow_latch[5:0]};

    // ================================================================
    // AXI write FSM (axi_clk domain)
    // ================================================================
    reg         wr_req_sync1 = 1'b0, wr_req_sync2 = 1'b0, wr_req_sync3 = 1'b0;
    reg         wr_ack_axi = 1'b0;
    reg [255:0] wr_data_axi;
    reg [29:0]  wr_addr_axi;
    reg [31:0]  wr_strb_axi;

    localparam WR_IDLE = 2'd0, WR_AW = 2'd1, WR_W = 2'd2, WR_B = 2'd3;
    reg [1:0]   wr_state = WR_IDLE;
    reg [15:0]  wr_watchdog = 16'd0;

    always_ff @(posedge axi_clk) begin
        if (axi_rst) begin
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
                        wr_ack_axi <= wr_req_sync2;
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
    // CDC: Dimensions (vga_clk -> hdmi_clk)
    // ================================================================
    reg [2:0]  dim_sync = 3'd0;
    reg [9:0]  vga_width = 10'd640;
    reg [9:0]  vga_height = 10'd480;
    reg        frame_valid_hdmi = 1'b0;
    reg        dim_changed_i = 1'b0;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            dim_sync <= 3'd0;
            vga_width <= 10'd640;
            vga_height <= 10'd480;
            frame_valid_hdmi <= 1'b0;
            dim_changed_i <= 1'b0;
        end else begin
            dim_sync <= {dim_sync[1:0], dim_toggle};
            dim_changed_i <= 1'b0;
            if (dim_sync[2] != dim_sync[1]) begin
                if (dim_lat_width != vga_width || dim_lat_height != vga_height)
                    dim_changed_i <= 1'b1;
                vga_width  <= dim_lat_width;
                vga_height <= dim_lat_height;
                frame_valid_hdmi <= frame_valid;
            end
        end
    end

    // ================================================================
    // CDC: Frame publish selector (vga_clk -> hdmi_clk)
    // ================================================================
    reg [1:0]  frame_sel_hdmi_sync = 2'b0;
    wire       frame_rd_sel_hdmi = frame_sel_hdmi_sync[1];

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst)
            frame_sel_hdmi_sync <= 2'b0;
        else
            frame_sel_hdmi_sync <= {frame_sel_hdmi_sync[0], frame_pub_sel};
    end

    // ================================================================
    // CDC: DISPI config (clk_sys -> hdmi_clk)
    // ================================================================
    reg [1:0]  dispi_en_sync = 2'b0;
    wire       dispi_en_hdmi = dispi_en_sync[1];
    reg        dispi_en_prev = 1'b0;
    wire       dispi_en_edge = (dispi_en_hdmi != dispi_en_prev);

    // TODO: dispi_source_changed is in ao486_clk domain. Now that hdmi_clk
    // is vid_clk (not sys_clk), this is a real CDC crossing. Currently safe
    // because it's OR'd with the already-CDC'd enable edge, and the signal
    // is level-stable after ENABLE transitions. Add proper CDC if vga_dispi
    // ever emits standalone pulses.
    // Honor both enable-edge transitions AND explicit source-changed pulses,
    // so the contract works even if vga_dispi later emits changes without
    // toggling the enable line.
    wire       dispi_src_changed_hdmi = dispi_en_edge || dispi_source_changed;

    reg [10:0] dispi_xres_hdmi = 11'd0;
    reg [10:0] dispi_yres_hdmi = 11'd0;
    reg [20:0] dispi_stride_hdmi = 21'd0;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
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

    // ================================================================
    // Source descriptor (hdmi_clk domain, REGISTERED)
    // ================================================================
    // All outputs are registered to break the combinational chain from
    // dispi_en_sync through the backend mapping/address path. Values
    // update only on: reset, dimension change, DISPI change, or VGA
    // frame-publish events. They are stable for the entire frame.

    // Combinational resolve (internal only, not exported)
    wire [10:0] mux_width  = dispi_en_hdmi ? dispi_xres_hdmi : {1'b0, vga_width};
    wire [10:0] mux_height = dispi_en_hdmi ? dispi_yres_hdmi : {1'b0, vga_height};
    wire [20:0] mux_stride = dispi_en_hdmi ? dispi_stride_hdmi : VGA_STRIDE;
    wire [29:0] vga_read_base = frame_rd_sel_hdmi ? FB_BASE : (FB_BASE + FB_SIZE);
    wire [29:0] mux_fb_base   = dispi_en_hdmi ? DISPI_VRAM_BASE : vga_read_base;
    wire        text_mode = !dispi_en_hdmi && (mux_height <= 11'd400);
    wire [1:0]  mux_scale_policy = text_mode ? SCALE_TEXT : SCALE_GRAPHICS;
    wire        mux_valid = dispi_en_hdmi ? 1'b1 : frame_valid_hdmi;
    wire        mux_changed = dim_changed_i || dispi_src_changed_hdmi;

    // Registered outputs — updated on events, stable between them.
    // The fb_base also updates on frame-publish (VGA double-buffer flip).
    reg [10:0] src_width_r  = 11'd640;
    reg [10:0] src_height_r = 11'd480;
    reg [20:0] src_stride_r = VGA_STRIDE;
    reg [29:0] src_fb_base_r = FB_BASE + FB_SIZE;  // initial: read frame B
    reg [1:0]  src_scale_policy_r = SCALE_TEXT;     // default 640x480 = text
    reg        src_valid_r  = 1'b0;
    reg        src_changed_r = 1'b0;

    // Track frame_rd_sel to detect VGA base address changes
    reg        prev_frame_rd_sel = 1'b0;
    wire       frame_base_changed = (frame_rd_sel_hdmi != prev_frame_rd_sel);

    // Update trigger: any source event or frame flip
    wire       desc_update = mux_changed || frame_base_changed;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            src_width_r        <= 11'd640;
            src_height_r       <= 11'd480;
            src_stride_r       <= VGA_STRIDE;
            src_fb_base_r      <= FB_BASE + FB_SIZE;
            src_scale_policy_r <= SCALE_TEXT;
            src_valid_r        <= 1'b0;
            src_changed_r      <= 1'b0;
            prev_frame_rd_sel  <= 1'b0;
        end else begin
            src_changed_r     <= mux_changed;  // pulse, 1 cycle delayed
            prev_frame_rd_sel <= frame_rd_sel_hdmi;

            if (desc_update) begin
                src_width_r        <= mux_width;
                src_height_r       <= mux_height;
                src_stride_r       <= mux_stride;
                src_fb_base_r      <= mux_fb_base;
                src_scale_policy_r <= mux_scale_policy;
                src_valid_r        <= mux_valid;
            end else begin
                // src_valid can become true outside of desc_update
                // (first frame captured without dimension change)
                src_valid_r <= mux_valid;
            end
        end
    end

    assign src_width        = src_width_r;
    assign src_height       = src_height_r;
    assign src_stride       = src_stride_r;
    assign src_fb_base      = src_fb_base_r;
    assign src_scale_policy = src_scale_policy_r;
    assign src_valid        = src_valid_r;
    assign src_changed      = src_changed_r;

endmodule
