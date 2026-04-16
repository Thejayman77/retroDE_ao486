// ============================================================================
// vga_to_hdmi.sv
//
// Scan converter: captures ao486 VGA output into an on-chip frame buffer,
// reads it back scaled to 720p for HDMI output.
//
// Write side: ao486_clk (90 MHz) with vga_ce clock enable
// Read  side: sys_clk   (74.25 MHz) continuous 720p pixel stream
//
// Frame buffer: 640 × 480 × 16-bit RGB565 in M20K BRAM (~300 blocks)
// Scaling: nearest-neighbor, supports 320- and 640-wide VGA modes
// ============================================================================

module vga_to_hdmi (
    // ----- VGA input (ao486_clk domain) -----
    input  logic        vga_clk,
    input  logic        vga_ce,
    input  logic [7:0]  vga_r,
    input  logic [7:0]  vga_g,
    input  logic [7:0]  vga_b,
    input  logic        vga_hsync,
    input  logic        vga_vsync,
    input  logic        vga_blank_n,

    // ----- 720p output (sys_clk domain) -----
    input  logic        hdmi_clk,
    input  logic [11:0] pixel_x,        // from video_timing
    input  logic [11:0] pixel_y,
    input  logic        de,             // data enable from video_timing
    output logic [23:0] hdmi_rgb,       // {R[7:0], G[7:0], B[7:0]}

    // ----- Debug (vga_clk domain) -----
    output logic [31:0] dbg_vga_capture // {wr_width[9:0], wr_y[9:0], fb_wr_cnt[11:0]}
);

    // ================================================================
    // Frame buffer — simple dual-port, dual-clock
    // Write port: vga_clk   Read port: hdmi_clk
    // 640 × 480 = 307,200 entries at 16 bits (RGB565)
    // ================================================================
    localparam FB_ENTRIES = 640 * 480;   // 307,200

    (* ramstyle = "M20K" *)
    reg [15:0] fbuf [0:FB_ENTRIES-1];

    // ----- Write-side signals -----
    reg        fb_wr_en;
    reg [18:0] fb_wr_addr;
    reg [15:0] fb_wr_data;

    // ----- Read-side signals -----
    reg [18:0] fb_rd_addr;
    reg [15:0] fb_rd_data;

    // Port A: write (vga_clk)
    always @(posedge vga_clk) begin
        if (fb_wr_en)
            fbuf[fb_wr_addr] <= fb_wr_data;
    end

    // Port B: read (hdmi_clk)
    always @(posedge hdmi_clk) begin
        fb_rd_data <= fbuf[fb_rd_addr];
    end

    // ================================================================
    // Write side — VGA pixel capture (ao486_clk domain)
    // ================================================================
    reg [9:0]  wr_x;
    reg [9:0]  wr_y;
    reg [9:0]  wr_width;         // captured line width
    reg        prev_hsync;
    reg        prev_vsync;

    wire hsync_rise = vga_hsync & ~prev_hsync;
    wire vsync_rise = vga_vsync & ~prev_vsync;

    // Address: wr_y * 640 + wr_x = (wr_y << 9) + (wr_y << 7) + wr_x
    wire [18:0] wr_addr_calc = ({9'd0, wr_y} << 9) + ({9'd0, wr_y} << 7) + {9'd0, wr_x};

    always @(posedge vga_clk) begin
        prev_hsync <= vga_hsync;
        prev_vsync <= vga_vsync;
        fb_wr_en   <= 1'b0;

        if (vga_ce) begin
            if (vga_blank_n && wr_x < 10'd640 && wr_y < 10'd480) begin
                fb_wr_en   <= 1'b1;
                fb_wr_addr <= wr_addr_calc;
                // RGB888 → RGB565
                fb_wr_data <= {vga_r[7:3], vga_g[7:2], vga_b[7:3]};
                wr_x       <= wr_x + 10'd1;
            end else if (vga_blank_n) begin
                wr_x <= wr_x + 10'd1;  // count but don't write past bounds
            end
        end

        if (hsync_rise) begin
            if (wr_x > 10'd0)
                wr_width <= wr_x;      // capture actual line width
            wr_x <= 10'd0;
            if (wr_y < 10'd511)
                wr_y <= wr_y + 10'd1;
        end

        if (vsync_rise) begin
            wr_y <= 10'd0;
        end
    end

    // ================================================================
    // Debug: count framebuffer writes per frame (saturating 12-bit)
    // ================================================================
    reg [11:0] fb_wr_cnt = 12'd0;
    always @(posedge vga_clk) begin
        if (vsync_rise)
            fb_wr_cnt <= 12'd0;
        else if (fb_wr_en && fb_wr_cnt != 12'hFFF)
            fb_wr_cnt <= fb_wr_cnt + 12'd1;
    end
    assign dbg_vga_capture = {wr_width, wr_y, fb_wr_cnt};

    // ================================================================
    // CDC: pass vga_width from vga_clk to hdmi_clk
    // ================================================================
    reg [9:0] width_sync1, width_sync2;
    always @(posedge hdmi_clk) begin
        width_sync1 <= wr_width;
        width_sync2 <= width_sync1;
    end
    wire [9:0] vga_width = width_sync2;

    // ================================================================
    // Read side — 720p pixel generation (sys_clk domain)
    // ================================================================

    // Vertical centering: 480 VGA lines centered in 720 HDMI lines
    // v_offset = (720 - 480) / 2 = 120
    localparam V_OFFSET = 120;

    // Horizontal scaling:
    //   vga_width <= 360 → 4x (pixel_x >> 2)
    //   vga_width <= 640 → 2x (pixel_x >> 1)
    //   vga_width  > 640 → ~1.78x (pixel_x * 9 >> 4, approximation)
    reg [9:0] rd_vga_x;
    reg [9:0] rd_vga_y;
    reg       rd_active;
    reg       de_d1, de_d2;

    always @(posedge hdmi_clk) begin
        // Pipeline stage 0: compute VGA coordinates and read address
        if (pixel_y >= V_OFFSET && pixel_y < (V_OFFSET + 480) && de) begin
            rd_vga_y <= pixel_y - V_OFFSET;
            rd_active <= 1'b1;
        end else begin
            rd_vga_y <= 10'd0;
            rd_active <= 1'b0;
        end

        // Horizontal mapping
        if (vga_width <= 10'd360)
            rd_vga_x <= pixel_x[11:2];      // 4x scale (320 → 1280)
        else if (vga_width <= 10'd640)
            rd_vga_x <= pixel_x[11:1];      // 2x scale (640 → 1280)
        else
            rd_vga_x <= (pixel_x * 9) >> 4; // ~1.78x (720 → ~1280)

        // Compute frame buffer read address
        // rd_addr = rd_vga_y * 640 + rd_vga_x
        fb_rd_addr <= ({9'd0, rd_vga_y} << 9) + ({9'd0, rd_vga_y} << 7) + {9'd0, rd_vga_x};

        // Pipeline delay for data enable (2 cycles: coord calc + BRAM read)
        de_d1 <= rd_active;
        de_d2 <= de_d1;
    end

    // Pipeline stage 2: output RGB
    // Expand RGB565 → RGB888: replicate upper bits into lower positions
    wire [7:0] out_r = {fb_rd_data[15:11], fb_rd_data[15:13]};
    wire [7:0] out_g = {fb_rd_data[10:5],  fb_rd_data[10:9]};
    wire [7:0] out_b = {fb_rd_data[4:0],   fb_rd_data[4:2]};

    always @(posedge hdmi_clk) begin
        if (de_d2)
            hdmi_rgb <= {out_r, out_g, out_b};
        else
            hdmi_rgb <= 24'd0;
    end

endmodule
