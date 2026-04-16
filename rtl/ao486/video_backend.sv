// ============================================================================
// video_backend.sv
//
// Shared video output backend for RetroDE platform.
//
// Reads source pixels from DDR via AXI4 read channel, scales them to the
// output resolution using bilinear or text-aware kernels, and produces
// HDMI RGB output.
//
// This module knows NOTHING about ao486, DISPI, VGA raster capture, or
// double-buffering. It receives a generic source descriptor from the
// per-core source adapter and a pixel coordinate stream from video_timing.
//
// Two clock domains:
//   hdmi_clk — display pipeline, coordinate mapping, source descriptor input
//   axi_clk  — DDR read transactions, cache/scratch write
// ============================================================================

module video_backend #(
    parameter [29:0] FB_BASE_INIT = 30'h03F0_0000  // initial display base (before first src_fb_base)
) (
    // ----- HDMI display (hdmi_clk domain) -----
    input  logic        hdmi_clk,
    input  logic        hdmi_rst,      // active-high, synchronous to hdmi_clk
    input  logic [11:0] pixel_x,
    input  logic [11:0] pixel_y,
    input  logic        de,
    output logic [23:0] hdmi_rgb,

    // ----- AXI4 read channel (axi_clk domain) -----
    input  logic        axi_clk,
    input  logic        axi_rst,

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

    // ----- Source descriptor (hdmi_clk domain, from source adapter) -----
    input  logic [10:0] src_width,
    input  logic [10:0] src_height,
    input  logic [20:0] src_stride,
    input  logic [29:0] src_fb_base,      // resolved readable frame base
    input  logic [1:0]  src_scale_policy, // 0=GRAPHICS, 1=TEXT, 2=PIXEL_ART
    input  logic        src_valid,
    input  logic        src_changed,      // pulse: config changed (NOT frame flip)

    // ----- Output mode scaling constants (hdmi_clk domain, from mode LUT) -----
    input  logic [11:0] mode_h_offset,    // left pillarbox: (h_active - 4:3_width) / 2
    input  logic [11:0] mode_h_active_r,  // right edge: h_offset + 4:3_width
    input  logic [17:0] mode_h_recip,     // 2^26 / active_4_3_width
    input  logic [17:0] mode_v_recip,     // 2^26 / v_active
    input  logic [11:0] mode_v_active_m1, // v_active - 1
    input  logic [7:0]  mode_v_text_snap,  // vertical text kernel snap threshold
    input  logic [7:0]  mode_v_text_tscale, // transition zone scale (3.5 fixed-point)
    input  logic        mode_h_text_nn,    // 1 = nearest-neighbor H for text (integer 2x modes)

    // ----- Debug -----
    output logic [31:0] dbg_scaler_state
);

    // Scale policy constants
    localparam [1:0] SCALE_GRAPHICS  = 2'd0;
    localparam [1:0] SCALE_TEXT      = 2'd1;
    localparam [1:0] SCALE_PIXEL_ART = 2'd2;

    // AXI4 read constants
    assign m_axi_arburst = 2'b01;       // INCR
    assign m_axi_arid    = 7'd1;
    assign m_axi_arlen   = 8'd0;        // single-beat
    assign m_axi_arsize  = 3'b101;      // 32 bytes

    // ================================================================
    // Applied mode config — registered locally to isolate mode inputs
    // from the hot pixel pipeline. Updated on reset or src_changed only.
    // ================================================================
    (* preserve *) reg [11:0] mcfg_h_offset = 12'd240;
    (* preserve *) reg [11:0] mcfg_h_active_r = 12'd1680;
    (* preserve *) reg [17:0] mcfg_h_recip = 18'd46603;
    (* preserve *) reg [17:0] mcfg_v_recip = 18'd62138;
    (* preserve *) reg [11:0] mcfg_v_active_m1 = 12'd1079;
    (* preserve *) reg [7:0]  mcfg_v_text_snap = 8'd43;
    (* preserve *) reg [7:0]  mcfg_v_text_tscale = 8'd48;
    (* preserve *) reg        mcfg_h_text_nn = 1'b1;

    // Always track inputs — they're registered at the top level with (* preserve *)
    // and only change during mode switch events. Continuous sampling ensures the
    // backend picks up new mode config without needing a dedicated reload signal.
    always_ff @(posedge hdmi_clk) begin
        mcfg_h_offset     <= mode_h_offset;
        mcfg_h_active_r   <= mode_h_active_r;
        mcfg_h_recip      <= mode_h_recip;
        mcfg_v_recip      <= mode_v_recip;
        mcfg_v_active_m1  <= mode_v_active_m1;
        mcfg_v_text_snap  <= mode_v_text_snap;
        mcfg_v_text_tscale<= mode_v_text_tscale;
        mcfg_h_text_nn    <= mode_h_text_nn;
    end

    // ================================================================
    // Frame base tracking
    // ================================================================
    // The backend tracks two base addresses:
    //   display_fb_base   — the frame currently being displayed
    //   transition_fb_base — the frame being preloaded during transition
    //
    // Frame flips (src_fb_base changes) trigger a graceful scratch-buffer
    // transition. src_changed (dimension/mode change) triggers a hard reset.
    reg [29:0] display_fb_base = FB_BASE_INIT;
    reg [29:0] transition_fb_base = FB_BASE_INIT;
    reg        frame_changed_pending = 1'b0;

    // The prefetch engine reads from transition_fb_base during transitions,
    // display_fb_base during normal display.
    wire [29:0] prefetch_fb_base;  // assigned below after ft_state declaration

    // ================================================================
    // Source stride CDC (hdmi_clk -> axi_clk)
    // ================================================================
    // Stride is stable for many frames; safe to sample after CDC toggle.
    // Initialized to 1600 (800px * 2B, VGA default) so the prefetch engine
    // has a valid stride from first boot even if src_changed never fires
    // for the default 640x480 mode.
    localparam [20:0] DEFAULT_STRIDE = 21'd1600;
    reg [20:0] src_stride_axi = DEFAULT_STRIDE;
    reg [1:0]  stride_sync = 2'b0;
    reg        stride_toggle_hdmi = 1'b0;
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) stride_toggle_hdmi <= 1'b0;
        else if (src_changed) stride_toggle_hdmi <= ~stride_toggle_hdmi;
    end
    always_ff @(posedge axi_clk) begin
        if (axi_rst) begin
            stride_sync <= 2'b0;
            src_stride_axi <= DEFAULT_STRIDE;
        end else begin
            stride_sync <= {stride_sync[0], stride_toggle_hdmi};
            if (stride_sync[1] != stride_sync[0])
                src_stride_axi <= src_stride;
        end
    end

    // ================================================================
    // Scaling policy (registered — stable per frame, updated on source changes)
    // ================================================================
    // These flags are derived from src_scale_policy + source dimensions but
    // only change on source events. Registering them removes src_width/src_height
    // from the per-pixel blend weight selection and validity paths.
    reg text_mode = 1'b1;
    reg text_720  = 1'b0;
    reg text_400  = 1'b0;
    reg need_vertical_pair = 1'b0;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            text_mode          <= 1'b1;   // default 640x480 = text
            text_720           <= 1'b0;
            text_400           <= 1'b0;
            need_vertical_pair <= 1'b0;
        end else begin
            text_mode          <= (src_scale_policy == SCALE_TEXT);
            text_720           <= (src_scale_policy == SCALE_TEXT) && (src_width == 11'd720);
            text_400           <= (src_scale_policy == SCALE_TEXT) && (src_height == 11'd400);
            need_vertical_pair <= (src_scale_policy != SCALE_TEXT)
                               || ((src_scale_policy == SCALE_TEXT) && (src_height >= 11'd400));
        end
    end

    // ================================================================
    // Pipeline register: timing inputs → mapping chain
    // ================================================================
    // Breaks the critical path from video_timing combinational outputs
    // through the multiply chain to line-buffer addresses. All downstream
    // pixel_x/pixel_y/de references use these registered versions.
    // This adds 1 cycle of latency (total 4 cycles timing→HDMI output).
    reg [11:0] px_r = 12'd0;
    reg [11:0] py_r = 12'd0;
    reg        de_r = 1'b0;
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            px_r <= 12'd0;
            py_r <= 12'd0;
            de_r <= 1'b0;
        end else begin
            px_r <= pixel_x;
            py_r <= pixel_y;
            de_r <= de;
        end
    end

    // ================================================================
    // Coordinate mapping (2-stage pipelined: multiply1 → reg → multiply2 + extract)
    // ================================================================
    // Stage 1 (combinational from px_r/py_r): first multiply (coord * src_dim)
    // Registered into m1_* registers.
    // Stage 2 (combinational from m1_*): second multiply (* reciprocal) + center + extract.
    // Results feed into the existing mx_r/my_r mapping output registers.
    //
    // This splits the two back-to-back DSP multiplies that couldn't close
    // at 148.5 MHz in a single cycle (~6 ns for two DSPs vs 6.73 ns period).

    // ---- Stage 1: first multiply (combinational) ----
    wire [11:0] h_rel_full    = px_r - mcfg_h_offset;
    wire [21:0] h_map_prod_c  = {11'd0, h_rel_full[10:0]} * {11'd0, src_width};
    wire [21:0] v_map_prod_c  = {11'd0, py_r[10:0]} * {11'd0, src_height};
    wire [21:0] v_pf_prod_c   = {11'd0, py_r[10:0] + 11'd1} * {11'd0, src_height};
    // Center-half is src_dim * reciprocal — constant per frame, but computed
    // here so it's available for stage 2. Could be optimized to per-frame latch.
    wire [28:0] h_center_half_c = {11'd0, src_width}  * {11'd0, mcfg_h_recip};
    wire [28:0] v_center_half_c = {11'd0, src_height} * {11'd0, mcfg_v_recip};

    // ---- Stage 1 register ----
    reg [21:0] h_map_prod_r = 22'd0;
    reg [21:0] v_map_prod_r = 22'd0;
    reg [21:0] v_pf_prod_r  = 22'd0;
    reg [28:0] h_center_half_r = 29'd0;
    reg [28:0] v_center_half_r = 29'd0;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            h_map_prod_r    <= 22'd0;
            v_map_prod_r    <= 22'd0;
            v_pf_prod_r     <= 22'd0;
            h_center_half_r <= 29'd0;
            v_center_half_r <= 29'd0;
        end else begin
            h_map_prod_r    <= h_map_prod_c;
            v_map_prod_r    <= v_map_prod_c;
            v_pf_prod_r     <= v_pf_prod_c;
            h_center_half_r <= h_center_half_c;
            v_center_half_r <= v_center_half_c;
        end
    end

    // ---- Stage 2a: second multiply only (combinational → registered) ----
    localparam [36:0] HALF_PIXEL = 37'd1 << 25;
    localparam [36:0] HALF_LSB   = 37'd131072;

    wire [36:0] h_map_raw_c   = {15'd0, h_map_prod_r} * {19'd0, mcfg_h_recip};
    wire [36:0] v_map_raw_c   = {15'd0, v_map_prod_r} * {19'd0, mcfg_v_recip};
    wire [36:0] v_pf_raw_c    = {15'd0, v_pf_prod_r}  * {19'd0, mcfg_v_recip};

    // Register multiply results to split DSP → add/extract across a cycle boundary
    reg [36:0] h_map_raw_r = 37'd0;
    reg [36:0] v_map_raw_r = 37'd0;
    reg [36:0] v_pf_raw_r  = 37'd0;
    reg [28:0] h_center_half_r2 = 29'd0;  // carry center_half through for stage 2b
    reg [28:0] v_center_half_r2 = 29'd0;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            h_map_raw_r      <= 37'd0;
            v_map_raw_r      <= 37'd0;
            v_pf_raw_r       <= 37'd0;
            h_center_half_r2 <= 29'd0;
            v_center_half_r2 <= 29'd0;
        end else begin
            h_map_raw_r      <= h_map_raw_c;
            v_map_raw_r      <= v_map_raw_c;
            v_pf_raw_r       <= v_pf_raw_c;
            h_center_half_r2 <= h_center_half_r;
            v_center_half_r2 <= v_center_half_r;
        end
    end

    // ---- Stage 2b: center-align + extract (combinational from registered multiply) ----

    // Horizontal
    wire [36:0] h_half_step   = {9'd0, h_center_half_r2[28:1]};
    wire [36:0] h_map_center  = h_map_raw_r + h_half_step;
    wire [36:0] h_map_sub     = (h_map_center >= HALF_PIXEL)
                              ?  h_map_center - HALF_PIXEL + HALF_LSB : 37'd0;
    wire [9:0]  vga_x_mapped  = h_map_sub[35:26];
    wire [7:0]  vga_x_frac    = h_map_sub[25:18];

    // Vertical
    wire [36:0] v_half_step   = {9'd0, v_center_half_r2[28:1]};
    wire [36:0] v_map_center  = v_map_raw_r + v_half_step;
    wire [36:0] v_map_sub     = (v_map_center >= HALF_PIXEL)
                              ?  v_map_center - HALF_PIXEL + HALF_LSB : 37'd0;
    wire [9:0]  vga_y_mapped  = v_map_sub[35:26];
    wire [7:0]  vga_y_frac    = v_map_sub[25:18];

    // Prefetch look-ahead
    wire [36:0] v_pf_center   = v_pf_raw_r + v_half_step;
    wire [36:0] v_pf_sub      = (v_pf_center >= HALF_PIXEL)
                              ?  v_pf_center - HALF_PIXEL + HALF_LSB : 37'd0;
    wire [9:0]  pf_need_top_comb = v_pf_sub[35:26];
    // pf_need_bot derived from registered pf_need_top in the line-start pipeline

    reg [9:0]  pf_need_top = 10'd0;
    reg [9:0]  pf_need_bot = 10'd0;

    // Precomputed line bases (hdmi_clk domain)
    reg [29:0] pf_need_top_base = 30'd0;
    reg [29:0] pf_need_bot_base = 30'd0;

    // ================================================================
    // Line cache RAMs (4 x 3072x16, 3-slot rolling)
    // ================================================================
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

    // ================================================================
    // Scratch RAMs (4 x 1024x16, frame-transition bridge)
    // ================================================================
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

    // ================================================================
    // Mapping output register stage
    // ================================================================
    // Breaks the critical path: px_r → multiply chain → BRAM address.
    // All display-path consumers use these registered mapped coordinates.
    // Prefetch path is independent (uses separately-latched pf_need_top/bot).
    // in_active must be delayed to match the 3-stage mapping pipeline.
    // Stage m1: in_active_comb → in_active_m1
    // Stage 2a: in_active_m1 → in_active_m2
    // Stage 2b→mx: in_active_m2 → in_active_r (aligned with mx_r/my_r)
    wire in_active_comb = de_r && px_r >= mcfg_h_offset && px_r < mcfg_h_active_r;
    reg        in_active_m1 = 1'b0;
    reg        in_active_m2 = 1'b0;

    reg [9:0]  mx_r = 10'd0;
    reg [7:0]  mx_frac_r = 8'd0;
    reg [9:0]  my_r = 10'd0;
    reg [7:0]  my_frac_r = 8'd0;
    reg        in_active_r = 1'b0;  // aligned with mx_r/my_r (stage 2 output)

    // _next computed combinationally from registered mx_r/my_r.
    // This is just an increment + clamp — trivial logic, no DSP involvement.
    wire [9:0] mx_next_r = (mx_r + 10'd1 < src_width)  ? mx_r + 10'd1 : mx_r;
    wire [9:0] my_next_r = (my_r + 10'd1 < src_height) ? my_r + 10'd1 : my_r;

    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            in_active_m1 <= 1'b0;
            in_active_m2 <= 1'b0;
            mx_r        <= 10'd0;
            mx_frac_r   <= 8'd0;
            my_r        <= 10'd0;
            my_frac_r   <= 8'd0;
            in_active_r <= 1'b0;
        end else begin
            // Delay chain aligned with mapping pipeline stages
            in_active_m1 <= in_active_comb;  // aligned with m1 registers
            in_active_m2 <= in_active_m1;    // aligned with stage 2a registers
            // Stage 2b → mapping output register
            // Only register the raw mapped values. _next is computed
            // combinationally from the registered values (see below).
            mx_r        <= vga_x_mapped;
            mx_frac_r   <= vga_x_frac;
            my_r        <= vga_y_mapped;
            my_frac_r   <= vga_y_frac;
            in_active_r <= in_active_m2;
        end
    end

    // ================================================================
    // Display read addresses + slot management
    // ================================================================
    reg [1:0]  role_top  = 2'd0;
    reg [1:0]  role_bot  = 2'd1;
    reg [1:0]  role_fill = 2'd2;

    // BRAM addresses from registered mapped coordinates
    assign lb_rd_tl_addr = in_active_r ? {role_top, mx_r}      : {role_top, 10'd0};
    assign lb_rd_tr_addr = in_active_r ? {role_top, mx_next_r}  : {role_top, 10'd0};
    assign lb_rd_bl_addr = in_active_r ? {role_bot, mx_r}      : {role_bot, 10'd0};
    assign lb_rd_br_addr = in_active_r ? {role_bot, mx_next_r}  : {role_bot, 10'd0};

    assign scratch_rd_tl_addr = mx_r;
    assign scratch_rd_tr_addr = mx_next_r;
    assign scratch_rd_bl_addr = mx_r;
    assign scratch_rd_br_addr = mx_next_r;

    // Display data mux: scratch vs cache
    reg        scratch_active = 1'b0;
    wire [15:0] disp_tl = scratch_active ? scratch_rd_tl_data : lb_rd_tl_data;
    wire [15:0] disp_tr = scratch_active ? scratch_rd_tr_data : lb_rd_tr_data;
    wire [15:0] disp_bl = scratch_active ? scratch_rd_bl_data : lb_rd_bl_data;
    wire [15:0] disp_br = scratch_active ? scratch_rd_br_data : lb_rd_br_data;

    // ================================================================
    // Slot metadata
    // ================================================================
    reg [9:0]  slot_line_y [0:2];
    reg        slot_valid  [0:2];
    reg        disp_valid = 1'b0;

    // ================================================================
    // Frame transition state machine
    // ================================================================
    localparam FT_IDLE = 4'd0, FT_PRELOAD_TOP = 4'd1, FT_PRELOAD_TOP_WAIT = 4'd2,
               FT_PRELOAD_BOT = 4'd3, FT_PRELOAD_BOT_WAIT = 4'd4,
               FT_SCRATCH_ACTIVE = 4'd5, FT_SEED_TOP = 4'd6, FT_SEED_BOT = 4'd7,
               FT_HANDOFF_READY = 4'd8;
    reg [3:0]  ft_state = FT_IDLE;

    reg        scratch_top_valid = 1'b0;
    reg        scratch_bot_valid = 1'b0;
    reg [9:0]  scratch_top_y = 10'h3FF;
    reg [9:0]  scratch_bot_y = 10'h3FF;

    // Prefetch base selection: during transition read from new frame, else current
    assign prefetch_fb_base = (ft_state != FT_IDLE) ? transition_fb_base : display_fb_base;

    // ================================================================
    // Mailbox CDC (35-bit payload)
    // {line_base[29:0], is_scratch, target_id[1:0], epoch[1:0]}
    // ================================================================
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
        if (axi_rst) pf_mbox_valid_sync <= 2'b0;
        else pf_mbox_valid_sync <= {pf_mbox_valid_sync[0], pf_mbox_valid};
    end
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) pf_mbox_consumed_sync <= 2'b0;
        else pf_mbox_consumed_sync <= {pf_mbox_consumed_sync[0], pf_mbox_consumed};
    end

    // ================================================================
    // Prefetch control (hdmi_clk domain)
    // ================================================================
    reg        pf_req_phase = 1'b0;
    reg        pf_ack_sync1 = 1'b0, pf_ack_sync2 = 1'b0;
    reg [1:0]  pf_epoch = 2'd0;
    reg [1:0]  pf_ack_epoch_axi = 2'd0;
    reg [1:0]  pf_ack_epoch_sync1 = 2'd0, pf_ack_epoch_sync2 = 2'd0;
    reg        pf_busy = 1'b0;
    reg [19:0] pf_busy_timer = 20'd0;

    reg        pf_need_bot_fetch = 1'b0;
    reg [9:0]  pf_bot_line = 10'd0;
    reg [1:0]  pf_bot_slot = 2'd0;

    reg        role_rotate_pending = 1'b0;
    reg [1:0]  pend_top = 2'd0, pend_bot = 2'd1, pend_fill = 2'd2;
    reg [9:0]  pf_new_top_y = 10'd0;
    reg [9:0]  pf_new_bot_y = 10'd0;

    reg [1:0]  pf_last_slot = 2'd0;
    reg [9:0]  pf_last_line_y = 10'd0;

    // Debug counters
    (* preserve *) reg [7:0]  pf_timeout_cnt = 8'd0;
    (* preserve *) reg [7:0]  dim_changed_cnt = 8'd0;
    (* preserve *) reg [15:0] stale_line_cnt = 16'd0;
    reg        stale_bad_d1 = 1'b0;
    (* preserve *) reg [7:0]  frame_commit_cnt = 8'd0;
    (* preserve *) reg        frame_change_ever = 1'b0;

    // Per-frame stale miss counter — resets at vblank, counts misses during active display.
    // stale_frame_cnt: saturating count of !cur_lines_ok hits this frame
    // stale_frame_latch: latched value from previous frame (readable via HPS)
    (* preserve *) reg [7:0]  stale_frame_cnt = 8'd0;
    (* preserve *) reg [7:0]  stale_frame_latch = 8'd0;

    // Display pipeline
    reg        de_d1 = 1'b0, de_d2 = 1'b0;
    reg [7:0]  frac_x_d1 = 8'd0, frac_x_d2 = 8'd0;
    reg [7:0]  frac_y_d1 = 8'd0, frac_y_d2 = 8'd0;

    wire pf_ack_done = (pf_ack_sync2 == pf_req_phase) && (pf_ack_epoch_sync2 == pf_epoch);

    // ---- Source-aware validity ----
    wire cache_top_ok = slot_valid[role_top] && (slot_line_y[role_top] == pf_need_top);
    wire cache_bot_ok = !need_vertical_pair
                     || (slot_valid[role_bot] && (slot_line_y[role_bot] == pf_need_bot))
                     || (pf_need_top == pf_need_bot);
    wire cache_cur_ok = disp_valid
                     && slot_valid[role_top] && (slot_line_y[role_top] == my_r)
                     && (!need_vertical_pair
                         || (slot_valid[role_bot] && (slot_line_y[role_bot] == my_next_r))
                         || (my_r == my_next_r));
    wire can_reuse_bot_as_top = slot_valid[role_bot] && (slot_line_y[role_bot] == pf_need_top);

    // ---- Registered copies for the prefetch-launch decision path (timing fix) ----
    //
    // The three wires above fan out to the prefetch launch branch at px_r==6,
    // where they sit inside a 6-level-deep AND chain that feeds the clock-enable
    // of pf_mbox_data[*]. On Agilex 5 at 148.5 MHz the launch-vs-latch clock skew
    // through the glitchless video clock mux eats ~1.4 ns of the 6.7 ns period,
    // leaving no margin for that combinational chain (reported: Slack −0.055 ns,
    // 25 paths from role_top[1] → pf_mbox_data[N].ena).
    //
    // These wires all derive from registers in the same hdmi_clk domain
    // (slot_valid/slot_line_y/role_top/role_bot/pf_need_top/pf_need_bot), so
    // we can safely register them one cycle early and use those in the launch
    // decision. The 1-cycle latency is invisible to the pipeline because the
    // launch decision only fires once per scan-line at px_r==12'd6, which is
    // thousands of cycles away from any pipeline stage that depends on it.
    //
    // cache_cur_ok stays combinational — its path goes to the display pixel
    // pipeline (frac_y_d1 / stale_bad_d1), not to pf_mbox_data.
    reg cache_top_ok_r       = 1'b0;
    reg cache_bot_ok_r       = 1'b1;
    reg can_reuse_bot_as_top_r = 1'b0;
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
            cache_top_ok_r         <= 1'b0;
            cache_bot_ok_r         <= 1'b1;
            can_reuse_bot_as_top_r <= 1'b0;
        end else begin
            cache_top_ok_r         <= cache_top_ok;
            cache_bot_ok_r         <= cache_bot_ok;
            can_reuse_bot_as_top_r <= can_reuse_bot_as_top;
        end
    end

    wire scratch_cur_ok = scratch_top_valid && (scratch_top_y == my_r)
                       && (!need_vertical_pair
                           || (scratch_bot_valid && (scratch_bot_y == my_next_r))
                           || (my_r == my_next_r));

    wire cur_lines_ok = scratch_active ? scratch_cur_ok : cache_cur_ok;

    // Frame commit: src_fb_base differs from display_fb_base, trigger at end of frame
    wire base_changed = (src_fb_base != display_fb_base);
    wire frame_commit = base_changed && frame_changed_pending && py_r == mcfg_v_active_m1 && !de_r;

    // Handoff condition
    wire handoff_ok = scratch_active
                   && slot_valid[0] && (slot_line_y[0] == pf_need_top)
                   && (!need_vertical_pair
                       || (slot_valid[1] && (slot_line_y[1] == pf_need_bot))
                       || (pf_need_top == pf_need_bot));

    // Debug output (registered to keep HPS bridge read path off live combinational chains)
    reg [31:0] dbg_scaler_state_r = 32'd0;
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst)
            dbg_scaler_state_r <= 32'd0;
        else
            dbg_scaler_state_r <= {scratch_active, frame_commit_cnt[6:0],
                                   pf_timeout_cnt,
                                   stale_frame_latch,  // per-frame miss count (replaces historical stale_hi)
                                   |dim_changed_cnt, frame_change_ever,
                                   base_changed, 1'b0,
                                   disp_valid, cur_lines_ok,
                                   role_rotate_pending, frame_changed_pending};
    end
    assign dbg_scaler_state = dbg_scaler_state_r;

    // ======== Main HDMI control always_ff ========
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst) begin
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
            display_fb_base     <= FB_BASE_INIT;
            transition_fb_base  <= FB_BASE_INIT;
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
            stale_bad_d1        <= 1'b0;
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

            // ---- Frame change detection ----
            // Detect when src_fb_base differs from what we're displaying.
            // Only set pending when in FT_IDLE and no src_changed reset pending.
            if (base_changed && !frame_changed_pending && ft_state == FT_IDLE && !src_changed) begin
                frame_changed_pending <= 1'b1;
                frame_change_ever     <= 1'b1;
            end

            // ---- Frame transition trigger (end of frame) ----
            if (frame_commit && ft_state == FT_IDLE) begin
                transition_fb_base    <= src_fb_base;
                frame_changed_pending <= 1'b0;
                ft_state              <= FT_PRELOAD_TOP;
                scratch_top_valid     <= 1'b0;
                scratch_bot_valid     <= 1'b0;
                if (!(&frame_commit_cnt))
                    frame_commit_cnt <= frame_commit_cnt + 8'd1;
                pf_busy               <= 1'b0;
                pf_busy_timer         <= 20'd0;
                pf_need_bot_fetch     <= 1'b0;
                role_rotate_pending   <= 1'b0;
                pf_mbox_valid         <= pf_mbox_consumed_hdmi;
                pf_epoch              <= pf_epoch + 2'd1;
            end

            // ---- Scratch preload: launch top ----
            if (ft_state == FT_PRELOAD_TOP && !pf_busy && pf_mbox_ready && !de_r && py_r == 12'd0) begin
                pf_mbox_data   <= {pf_need_top_base, 1'b1, 2'd0, pf_epoch};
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
            if (ft_state == FT_PRELOAD_BOT && !pf_busy && pf_mbox_ready && !de_r && py_r == 12'd0) begin
                if (need_vertical_pair) begin
                    pf_mbox_data   <= {pf_need_bot_base, 1'b1, 2'd1, pf_epoch};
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

            // ---- Preload timeout ----
            if ((ft_state == FT_PRELOAD_TOP_WAIT || ft_state == FT_PRELOAD_BOT_WAIT) && pf_busy && !pf_ack_done) begin
                pf_busy_timer <= pf_busy_timer + 20'd1;
                if (&pf_busy_timer) begin
                    pf_busy  <= 1'b0;
                    ft_state <= FT_IDLE;
                    if (!(&pf_timeout_cnt))
                        pf_timeout_cnt <= pf_timeout_cnt + 8'd1;
                end
            end

            // ---- Scratch activation (vblank commit) ----
            if (ft_state == FT_SCRATCH_ACTIVE && !de_r && py_r == 12'd0 &&
                scratch_top_valid && (scratch_bot_valid || !need_vertical_pair)) begin
                display_fb_base       <= transition_fb_base;
                frame_changed_pending <= 1'b0;
                scratch_active        <= 1'b1;
                disp_valid            <= 1'b1;
                slot_valid[0]         <= 1'b0;
                slot_valid[1]         <= 1'b0;
                slot_valid[2]         <= 1'b0;
                role_top              <= 2'd0;
                role_bot              <= 2'd1;
                role_fill             <= 2'd2;
                ft_state              <= FT_SEED_TOP;
            end

            // ---- Cache seeding ----
            if (ft_state == FT_SEED_TOP && !pf_busy && pf_mbox_ready) begin
                pf_mbox_data   <= {pf_need_top_base, 1'b0, 2'd0, pf_epoch};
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
                pf_mbox_data   <= {pf_need_bot_base, 1'b0, 2'd1, pf_epoch};
                pf_mbox_valid  <= ~pf_mbox_valid;
                pf_req_phase   <= ~pf_req_phase;
                pf_last_slot   <= 2'd1;
                pf_last_line_y <= pf_need_bot;
                pf_busy        <= 1'b1;
                ft_state       <= FT_HANDOFF_READY;
            end

            // Seed ACK
            if ((ft_state == FT_SEED_BOT || ft_state == FT_HANDOFF_READY) && pf_busy && pf_ack_done) begin
                pf_busy       <= 1'b0;
                pf_busy_timer <= 20'd0;
                slot_valid[pf_last_slot]  <= 1'b1;
                slot_line_y[pf_last_slot] <= pf_last_line_y;
            end else if ((ft_state == FT_SEED_BOT || ft_state == FT_HANDOFF_READY) && pf_busy) begin
                pf_busy_timer <= pf_busy_timer + 20'd1;
                if (&pf_busy_timer) begin
                    pf_busy <= 1'b0;
                    if (!(&pf_timeout_cnt))
                        pf_timeout_cnt <= pf_timeout_cnt + 8'd1;
                end
            end

            // ---- Handoff: scratch -> cache ----
            if (ft_state == FT_HANDOFF_READY && !pf_busy && handoff_ok && !de_r) begin
                scratch_active <= 1'b0;
                role_top       <= 2'd0;
                role_bot       <= need_vertical_pair ? 2'd1 : 2'd0;
                role_fill      <= 2'd2;
                ft_state       <= FT_IDLE;
            end

            // Chase rule: re-seed if target moved
            if (ft_state == FT_HANDOFF_READY && !pf_busy && !handoff_ok && !de_r) begin
                pf_epoch      <= pf_epoch + 2'd1;
                slot_valid[0] <= 1'b0;
                slot_valid[1] <= 1'b0;
                ft_state      <= FT_SEED_TOP;
            end

            // ---- Source change (highest priority — hard reset) ----
            if (src_changed) begin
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
                frame_changed_pending <= 1'b0;
                display_fb_base       <= src_fb_base;
                if (!(&dim_changed_cnt))
                    dim_changed_cnt <= dim_changed_cnt + 8'd1;
            end

            // ---- Normal prefetch completion (FT_IDLE only) ----
            if (!src_changed && !frame_commit && ft_state == FT_IDLE && pf_busy && pf_ack_done) begin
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
            end else if (!src_changed && !frame_commit && ft_state == FT_IDLE && pf_busy) begin
                pf_busy_timer <= pf_busy_timer + 20'd1;
                if (&pf_busy_timer) begin
                    pf_busy           <= 1'b0;
                    pf_need_bot_fetch <= 1'b0;
                    if (!(&pf_timeout_cnt))
                        pf_timeout_cnt <= pf_timeout_cnt + 8'd1;
                end
            end

            // ---- Role commit at hblank ----
            if (!src_changed && !frame_commit && ft_state == FT_IDLE && role_rotate_pending && !de_r) begin
                role_top            <= pend_top;
                role_bot            <= pend_bot;
                role_fill           <= pend_fill;
                disp_valid          <= 1'b1;
                role_rotate_pending <= 1'b0;
            end

            // ---- Normal prefetch launch (FT_IDLE only) ----
            // Note: uses the 1-cycle-registered cache_*_r flags (see declaration
            // block above) to break a critical path through role_top[1] →
            // pf_mbox_data[*].ena on 148.5 MHz sys_clk. Safe because this branch
            // only fires once per scan-line at px_r==6.
            if (!src_changed && !frame_commit && ft_state == FT_IDLE && !scratch_active &&
                px_r == 12'd6 && !pf_busy && !role_rotate_pending && pf_mbox_ready &&
                src_valid && py_r < mcfg_v_active_m1) begin

                if (cache_top_ok_r && cache_bot_ok_r) begin
                    // Same pair — nothing to do
                end else if (can_reuse_bot_as_top_r) begin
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

            // ---- 3-stage line-start pipeline ----
            // Stage A (px_r==3): latch pf_need_top from stage 2b extract output
            // (shifted +1 from previous due to stage 2a register insertion)
            if (px_r == 12'd3) begin
                pf_need_top <= pf_need_top_comb;
            end

            // Stage B (px_r==4): derive pf_need_bot from REGISTERED pf_need_top
            if (px_r == 12'd4) begin
                pf_need_bot <= (pf_need_top + 10'd1 < src_height)
                             ?  pf_need_top + 10'd1 : pf_need_top;
            end

            // Stage C (px_r==5): compute line bases from registered pf_need values
            if (px_r == 12'd5) begin
                pf_need_top_base <= prefetch_fb_base
                                 + ({9'd0, pf_need_top} * src_stride);
                pf_need_bot_base <= prefetch_fb_base
                                 + ({9'd0, pf_need_bot} * src_stride);
            end

            // ---- Pipeline registers (aligned with mapping output register stage) ----
            de_d1 <= in_active_r;
            de_d2 <= de_d1;
            if (in_active_r) begin
                frac_x_d1 <= mx_frac_r;
                if ((text_mode && !text_400) || !cur_lines_ok || my_r == my_next_r)
                    frac_y_d1 <= 8'd0;
                else
                    frac_y_d1 <= my_frac_r;
            end else begin
                frac_x_d1 <= 8'd0;
                frac_y_d1 <= 8'd0;
            end
            frac_x_d2 <= frac_x_d1;
            frac_y_d2 <= frac_y_d1;

            // Diagnostic (uses registered mapping outputs)
            stale_bad_d1 <= in_active_r && !cur_lines_ok;
            if (stale_bad_d1 && !(&stale_line_cnt))
                stale_line_cnt <= stale_line_cnt + 16'd1;

            // Per-frame stale counter: latch + reset at vblank
            if (py_r == 12'd0 && !de_r && px_r < 12'd2) begin
                stale_frame_latch <= stale_frame_cnt;
                stale_frame_cnt   <= 8'd0;
            end else if (stale_bad_d1 && !(&stale_frame_cnt)) begin
                stale_frame_cnt <= stale_frame_cnt + 8'd1;
            end
        end
    end

    // ================================================================
    // Blend pipeline (registered tap + weight stage before H-blend DSPs)
    // ================================================================

    // RGB565 -> RGB888 (combinational from display mux)
    wire [7:0] tl_r_c = {disp_tl[15:11], disp_tl[15:13]};
    wire [7:0] tl_g_c = {disp_tl[10:5],  disp_tl[10:9]};
    wire [7:0] tl_b_c = {disp_tl[4:0],   disp_tl[4:2]};
    wire [7:0] tr_r_c = {disp_tr[15:11], disp_tr[15:13]};
    wire [7:0] tr_g_c = {disp_tr[10:5],  disp_tr[10:9]};
    wire [7:0] tr_b_c = {disp_tr[4:0],   disp_tr[4:2]};
    wire [7:0] bl_r_c = {disp_bl[15:11], disp_bl[15:13]};
    wire [7:0] bl_g_c = {disp_bl[10:5],  disp_bl[10:9]};
    wire [7:0] bl_b_c = {disp_bl[4:0],   disp_bl[4:2]};
    wire [7:0] br_r_c = {disp_br[15:11], disp_br[15:13]};
    wire [7:0] br_g_c = {disp_br[10:5],  disp_br[10:9]};
    wire [7:0] br_b_c = {disp_br[4:0],   disp_br[4:2]};

    // H-weights (combinational)
    // Three modes:
    //   text_720 + mode_h_text_nn: nearest-neighbor snap (for integer 2x like 720->1440)
    //   text_720 + !mode_h_text_nn: 4-phase snap-and-sharpen (for fractional like 720->960)
    //   !text_720: standard bilinear
    wire [8:0] nn_wx_l = (frac_x_d2 < 8'd128) ? 9'd256 : 9'd0;  // nearest-neighbor
    wire [1:0] text_phase = (frac_x_d2 < 8'd64)  ? 2'd0 :
                             (frac_x_d2 > 8'd192) ? 2'd1 :
                             (frac_x_d2 > 8'd128) ? 2'd2 : 2'd3;
    wire [8:0] phase_wx_l = (text_phase == 2'd0) ? 9'd256 :       // 4-phase kernel
                             (text_phase == 2'd1) ? 9'd0   :
                             (text_phase == 2'd2) ? 9'd64  : 9'd192;
    wire [8:0] text_wx_l = (text_720 && mcfg_h_text_nn) ? nn_wx_l : phase_wx_l;
    wire [8:0] text_wx_r = 9'd256 - text_wx_l;
    wire [8:0] wx_l_c = text_720 ? text_wx_l : (9'd256 - {1'b0, frac_x_d2});
    wire [8:0] wx_r_c = text_720 ? text_wx_r : {1'b0, frac_x_d2};

    // ---- Register taps + weights before H-blend DSPs ----
    reg [7:0] tl_r_r, tl_g_r, tl_b_r;
    reg [7:0] tr_r_r, tr_g_r, tr_b_r;
    reg [7:0] bl_r_r, bl_g_r, bl_b_r;
    reg [7:0] br_r_r, br_g_r, br_b_r;
    reg [8:0] wx_l_r, wx_r_r;
    reg       de_d3 = 1'b0;
    reg [7:0] frac_y_d3 = 8'd0;

    always_ff @(posedge hdmi_clk) begin
        tl_r_r <= tl_r_c; tl_g_r <= tl_g_c; tl_b_r <= tl_b_c;
        tr_r_r <= tr_r_c; tr_g_r <= tr_g_c; tr_b_r <= tr_b_c;
        bl_r_r <= bl_r_c; bl_g_r <= bl_g_c; bl_b_r <= bl_b_c;
        br_r_r <= br_r_c; br_g_r <= br_g_c; br_b_r <= br_b_c;
        wx_l_r <= wx_l_c;
        wx_r_r <= wx_r_c;
        de_d3  <= de_d2;
        frac_y_d3 <= frac_y_d2;
    end

    // H-blend (combinational from registered taps + weights)
    wire [17:0] ht_r = tl_r_r * wx_l_r + tr_r_r * wx_r_r;
    wire [17:0] ht_g = tl_g_r * wx_l_r + tr_g_r * wx_r_r;
    wire [17:0] ht_b = tl_b_r * wx_l_r + tr_b_r * wx_r_r;
    wire [17:0] hb_r = bl_r_r * wx_l_r + br_r_r * wx_r_r;
    wire [17:0] hb_g = bl_g_r * wx_l_r + br_g_r * wx_r_r;
    wire [17:0] hb_b = bl_b_r * wx_l_r + br_b_r * wx_r_r;

    // ---- Register H-blend results before V-blend ----
    reg [7:0] htop_r_r, htop_g_r, htop_b_r;
    reg [7:0] hbot_r_r, hbot_g_r, hbot_b_r;
    reg       de_d4 = 1'b0;
    reg [7:0] frac_y_d4 = 8'd0;

    always_ff @(posedge hdmi_clk) begin
        htop_r_r <= ht_r[15:8]; htop_g_r <= ht_g[15:8]; htop_b_r <= ht_b[15:8];
        hbot_r_r <= hb_r[15:8]; hbot_g_r <= hb_g[15:8]; hbot_b_r <= hb_b[15:8];
        de_d4     <= de_d3;
        frac_y_d4 <= frac_y_d3;
    end

    // V-weights (from registered frac_y_d4, aligned with H-blend output)
    wire [7:0] v_snap = mcfg_v_text_snap;
    wire [7:0] v_snap_bot = 8'd255 - v_snap;

    // Normalized transition ramp: maps position within transition zone to 0-255,
    // then converts to weight 256→0. Uses per-mode scale factor (3.5 fixed-point)
    // to ensure the ramp spans the FULL 256→0 range regardless of snap width.
    // Without normalization, snap=85 would only ramp from 171→86 (never reaching
    // the extremes), creating visible banding on dithered backgrounds like EDIT.
    wire [7:0]  v_trans_pos   = frac_y_d4 - v_snap;            // 0..transition_width-1
    wire [15:0] v_trans_scaled = {8'd0, v_trans_pos} * {8'd0, mcfg_v_text_tscale}; // 8x8 multiply
    wire [7:0]  v_trans_idx   = (v_trans_scaled[12:5] > 8'd255) ? 8'd255 : v_trans_scaled[12:5]; // >>5, clamp
    wire [8:0]  v_trans_wt    = 9'd256 - {1'b0, v_trans_idx};  // 256→0

    wire [8:0] text_wy_t = (frac_y_d4 < v_snap)     ? 9'd256 :
                            (frac_y_d4 > v_snap_bot)  ? 9'd0   : v_trans_wt;
    wire [8:0] text_wy_b = 9'd256 - text_wy_t;
    wire [8:0] wy_t_c = text_400 ? text_wy_t : (9'd256 - {1'b0, frac_y_d4});
    wire [8:0] wy_b_c = text_400 ? text_wy_b : {1'b0, frac_y_d4};

    // ---- Register V-weights + H-blend data before V-blend DSPs ----
    reg [8:0]  wy_t_r = 9'd0, wy_b_r = 9'd0;
    reg [7:0]  htop_r_r2, htop_g_r2, htop_b_r2;
    reg [7:0]  hbot_r_r2, hbot_g_r2, hbot_b_r2;
    reg        de_d5 = 1'b0;

    always_ff @(posedge hdmi_clk) begin
        wy_t_r    <= wy_t_c;
        wy_b_r    <= wy_b_c;
        htop_r_r2 <= htop_r_r; htop_g_r2 <= htop_g_r; htop_b_r2 <= htop_b_r;
        hbot_r_r2 <= hbot_r_r; hbot_g_r2 <= hbot_g_r; hbot_b_r2 <= hbot_b_r;
        de_d5     <= de_d4;
    end

    // V-blend (from registered weights + registered H-blend results)
    wire [17:0] vb_r = htop_r_r2 * wy_t_r + hbot_r_r2 * wy_b_r;
    wire [17:0] vb_g = htop_g_r2 * wy_t_r + hbot_g_r2 * wy_b_r;
    wire [17:0] vb_b = htop_b_r2 * wy_t_r + hbot_b_r2 * wy_b_r;
    wire [7:0] out_r = vb_r[15:8], out_g = vb_g[15:8], out_b = vb_b[15:8];

    // Output (de_d5 aligned with V-blend output)
    always_ff @(posedge hdmi_clk) begin
        if (hdmi_rst)
            hdmi_rgb <= 24'd0;
        else if (de_d5 && src_valid && disp_valid)
            hdmi_rgb <= {out_r, out_g, out_b};
        else
            hdmi_rgb <= 24'd0;
    end

    // ================================================================
    // AXI prefetch engine (axi_clk domain)
    // ================================================================
    reg        pf_ack_axi = 1'b0;
    reg        pf_is_scratch_axi;
    reg [1:0]  pf_target_axi;
    reg [5:0]  pf_word_cnt;
    reg [3:0]  pf_pix_cnt;

    localparam PF_IDLE = 3'd0, PF_AR = 3'd2, PF_R = 3'd3, PF_STORE = 3'd4;
    reg [2:0]  pf_state = PF_IDLE;
    reg [15:0] pf_watchdog = 16'd0;

    reg [29:0] pf_line_base_axi;
    wire [29:0] pf_ddr_addr = pf_line_base_axi + ({24'd0, pf_word_cnt} << 5);

    // Words per line from stride
    wire [6:0] stride_words = src_stride_axi[11:5];  // stride / 32
    wire [5:0] pf_max_word = stride_words[5:0] - 6'd1;

    reg [255:0] pf_rdata;

    always_ff @(posedge axi_clk) begin
        if (axi_rst) begin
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
            pf_line_base_axi   <= 30'd0;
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
                        if (pf_target_axi[0])
                            scratch_wr_en_bot <= 1'b1;
                        else
                            scratch_wr_en_top <= 1'b1;
                        scratch_wr_addr <= {pf_word_cnt[5:0], pf_pix_cnt};
                        scratch_wr_data <= pf_rdata[pf_pix_cnt*16 +: 16];
                    end else begin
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
