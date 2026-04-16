// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 retroDE contributors
// ============================================================================
// RetroDE ao486 - Top Level Module
// ============================================================================
// First-pass ao486 scaffold for the RetroDE DE25 platform.
//
// This stage intentionally contains only shared platform bring-up:
//   - HPS/qsys shell
//   - HPS-to-FPGA AXI bridge placeholder for ao486 control
//   - 720p HDMI timing with black video
//   - Silent I2S audio path
//
// Deferred to a later phase:
//   - ao486 RTL integration
//   - LPDDR4-backed memory services
//   - disk/CD image loading
//   - PS/2, VGA, and sound-blaster style peripheral models
// ============================================================================

module retroDE_ao486 (
    input              CLOCK0_50,
    input              CLOCK1_50,
    input              CLOCK2_50,

    input      [1:0]   KEY,
    input      [3:0]   SW,
    output     [7:0]   LED,

    output             HDMI_TX_CLK,
    output             HDMI_TX_HS,
    output             HDMI_TX_VS,
    output     [23:0]  HDMI_TX_D,
    output             HDMI_TX_DE,
    inout              HDMI_I2C_SCL,
    inout              HDMI_I2C_SDA,
    input              HDMI_TX_INT,
    output             HDMI_MCLK,
    output             HDMI_SCLK,
    output             HDMI_LRCLK,
    output             HDMI_I2S,

    input              LPDDR4A_REFCLK_p,
    output             LPDDR4A_CS_n,
    output     [5:0]   LPDDR4A_CA,
    output             LPDDR4A_CK,
    output             LPDDR4A_CKE,
    output             LPDDR4A_CK_n,
    inout      [3:0]   LPDDR4A_DM,
    inout      [31:0]  LPDDR4A_DQ,
    inout      [3:0]   LPDDR4A_DQS,
    inout      [3:0]   LPDDR4A_DQS_n,
    output             LPDDR4A_RESET_n,
    input              LPDDR4A_RZQ,

    input              LPDDR4B_REFCLK_p,
    output             LPDDR4B_CS_n,
    output     [5:0]   LPDDR4B_CA,
    output             LPDDR4B_CK,
    output             LPDDR4B_CKE,
    output             LPDDR4B_CK_n,
    inout      [3:0]   LPDDR4B_DM,
    inout      [31:0]  LPDDR4B_DQ,
    inout      [3:0]   LPDDR4B_DQS,
    inout      [3:0]   LPDDR4B_DQS_n,
    output             LPDDR4B_RESET_n,
    input              LPDDR4B_RZQ,

    input              HPS_CLK_25,
    output             HPS_ENET_MDC,
    inout              HPS_ENET_MDIO,
    input              HPS_ENET_RX_CLK,
    input              HPS_ENET_RX_CTL,
    input      [3:0]   HPS_ENET_RX_DATA,
    output             HPS_ENET_TX_CLK,
    output             HPS_ENET_TX_CTL,
    output     [3:0]   HPS_ENET_TX_DATA,
    inout              HPS_GSENSOR_I2C_EN,
    inout              HPS_GSENSOR_INT,
    inout              HPS_I2C_SCL,
    inout              HPS_I2C_SDA,
    inout              HPS_KEY,
    inout              HPS_LED,
    output             HPS_SD_CLK,
    inout              HPS_SD_CMD,
    inout      [3:0]   HPS_SD_DATA,
    input              HPS_UART_RX,
    output             HPS_UART_TX,
    input              HPS_USB_CLK,
    inout      [7:0]   HPS_USB_DATA,
    input              HPS_USB_DIR,
    input              HPS_USB_NXT,
    output             HPS_USB_STP,

    output             DRAM_CLK,
    output             DRAM_CKE,
    output     [12:0]  DRAM_ADDR,
    output     [1:0]   DRAM_BA,
    inout      [15:0]  DRAM_DQ,
    output     [1:0]   DRAM_CS_n,
    output             DRAM_RAS_n,
    output             DRAM_CAS_n,
    output             DRAM_WE_n,
    output             DRAM_LDQM,
    output             DRAM_UDQM,

    input              FAN_ALERT_n,

    ///////// DS2 Wired Controller (GPIO 0 header, JP1) /////////
    output             GPIO_0_DS2_CLK,
    output             GPIO_0_DS2_CMD,
    input              GPIO_0_DS2_DATA,
    output             GPIO_0_DS2_ATTN
);

// ============================================================================
// External SDRAM - unused in the scaffold
// ============================================================================

assign DRAM_CLK   = 1'b0;
assign DRAM_CKE   = 1'b0;
assign DRAM_ADDR  = 13'd0;
assign DRAM_BA    = 2'd0;
assign DRAM_CS_n  = 2'b11;
assign DRAM_RAS_n = 1'b1;
assign DRAM_CAS_n = 1'b1;
assign DRAM_WE_n  = 1'b1;
assign DRAM_LDQM  = 1'b1;
assign DRAM_UDQM  = 1'b1;
assign DRAM_DQ    = 16'hZZZZ;

// ============================================================================
// Reset and clocks
// ============================================================================

wire ninit_done;
wire reset_n = ~ninit_done;

wire sys_clk;          // fixed 148.5 MHz system/control clock (never switched)
wire vid_clk;          // muxed video pixel clock (148.5 or 74.25 MHz)
wire sys_clk_720p;     // 74.25 MHz (outclk_1)
wire sys_pll_locked;

sys_pll u_sys_pll (
    .refclk   (CLOCK2_50),
    .outclk_0 (sys_clk),          // fixed 148.5 MHz — drives all control/system logic
    .outclk_1 (sys_clk_720p),     // 74.25 MHz — 720p video clock source
    .locked   (sys_pll_locked),
    .rst      (ninit_done)
);

// Glitchless 2:1 video clock mux — drives ONLY the video pipeline
// (video_timing, video_backend, HDMI output regs, OSD render path)
// sel=0 → 148.5 MHz (1080p), sel=1 → 74.25 MHz (720p)
wire vid_clk_sel;  // driven by mode switch sequencer
glitchless_clkmux u_vid_clkmux (
    .reset_n (~ninit_done),
    .sel     ({1'b0, vid_clk_sel}),
    .clk0    (sys_clk),           // sel=0: 1080p (same as sys_clk)
    .clk1    (sys_clk_720p),      // sel=1: 720p
    .clk2    (sys_clk),           // unused, tied
    .clk3    (sys_clk),           // unused, tied
    .clk_out (vid_clk)
);

wire audio_mclk;
wire audio_pll_locked;

audio_pll u_audio_pll (
    .refclk   (CLOCK2_50),
    .outclk_0 (audio_mclk),
    .locked   (audio_pll_locked),
    .rst      (ninit_done)
);

// ao486 clock domain — 90 MHz system + peripheral clocks
wire ao486_clk;         // Selectable CPU clock via glitchless mux (15/30/56.25/90 MHz)
wire ao486_clk_uart1;   // 50 MHz — UART1 (fixed)
wire ao486_clk_mpu;     // ~3.5 MHz — MPU-401/MIDI (fixed)
wire ao486_clk_uart2;   // 50 MHz — UART2 (fixed)
wire ao486_clk_vga;     // 90 MHz — VGA display (fixed, never reconfigured)
wire ao486_pll_locked;

// PLL reconfig Avalon interface (core_avl_* — the only reconfig path on Agilex 5)
wire [8:0]  pll_avl_address;
wire        pll_avl_write;
wire [7:0]  pll_avl_writedata;
wire        pll_avl_read;
wire [7:0]  pll_avl_readdata;

wire ao486_pll_clk0_unused;  // outclk_0 no longer used as ao486_clk (mux provides it)
ao486_pll u_ao486_pll (
    .refclk               (CLOCK2_50),
    .outclk_0             (ao486_pll_clk0_unused),
    .outclk_1             (ao486_clk_uart1),
    .outclk_2             (ao486_clk_mpu),
    .outclk_3             (ao486_clk_uart2),
    .outclk_4             (ao486_clk_vga),
    .locked               (ao486_pll_locked),
    .rst                  (ninit_done),
    .core_avl_clk         (CLOCK2_50),
    .core_avl_address     (pll_avl_address),
    .core_avl_write       (pll_avl_write),
    .core_avl_writedata   (pll_avl_writedata),
    .core_avl_read        (pll_avl_read),
    .core_avl_readdata    (pll_avl_readdata)
);

// ============================================================================
// CPU speed control — selectable system clock via glitchless mux
// ============================================================================
wire [2:0]  cpu_speed_req_bridge;
wire        cpu_speed_req_toggle_bridge;

// Tie off ao486_pll Avalon interface (diagnostic only, no FSM driving it)
assign pll_avl_address   = 9'd0;
assign pll_avl_write     = 1'b0;
assign pll_avl_writedata = 8'd0;
assign pll_avl_read      = 1'b0;

// ---- CPU clock PLL (4 preset frequencies from 900 MHz VCO) ----
wire cpu_clk_90, cpu_clk_56, cpu_clk_30, cpu_clk_15;
wire cpu_clk_pll_locked;
cpu_clk_pll u_cpu_clk_pll (
    .refclk   (CLOCK2_50),
    .rst      (ninit_done),
    .locked   (cpu_clk_pll_locked),
    .outclk_0 (cpu_clk_90),     // 90 MHz (Turbo)
    .outclk_1 (cpu_clk_56),     // 56.25 MHz (Fast)
    .outclk_2 (cpu_clk_30),     // 30 MHz (Medium)
    .outclk_3 (cpu_clk_15)      // 15 MHz (Slow)
);

// ---- Glitchless 4:1 clock mux (vendor primitives) ----
wire [1:0] cpu_clk_sel;
glitchless_clkmux u_cpu_clkmux (
    .reset_n (~ninit_done),
    .sel     (cpu_clk_sel),
    .clk0    (cpu_clk_90),
    .clk1    (cpu_clk_56),
    .clk2    (cpu_clk_30),
    .clk3    (cpu_clk_15),
    .clk_out (ao486_clk)
);

// ---- Speed preset manager (runs on CLOCK2_50, NOT ao486_clk) ----
wire [2:0]  speed_ack_50;
wire        reconfig_busy_50;
wire [27:0] cur_clock_rate_50;
wire        cur_l1_disable;
wire        cur_l2_disable;
wire        speed_change_reset;

cpu_speed_ctrl u_speed_ctrl (
    .clk_stable         (CLOCK2_50),
    .reset_n            (~ninit_done),
    .speed_req          (cpu_speed_req_bridge),
    .speed_req_toggle   (cpu_speed_req_toggle_bridge),
    .speed_ack          (speed_ack_50),
    .reconfig_busy      (reconfig_busy_50),
    .cur_clock_rate     (cur_clock_rate_50),
    .clk_sel            (cpu_clk_sel),
    .cur_l1_disable     (cur_l1_disable),
    .cur_l2_disable     (cur_l2_disable),
    .speed_change_reset (speed_change_reset)
);

// ---- CDC: CLOCK2_50 → sys_clk (2-stage synchronizers for HPS bridge readback) ----
(* preserve *) reg [2:0]  speed_ack_sys1 = 3'd0, speed_ack_sys2 = 3'd0;
(* preserve *) reg        reconfig_busy_sys1 = 1'b0, reconfig_busy_sys2 = 1'b0;
(* preserve *) reg        pll_locked_sys1 = 1'b0, pll_locked_sys2 = 1'b0;
(* preserve *) reg [27:0] clock_rate_sys1 = 28'd90_000_000, clock_rate_sys2 = 28'd90_000_000;

always_ff @(posedge sys_clk) begin
    speed_ack_sys1     <= speed_ack_50;
    speed_ack_sys2     <= speed_ack_sys1;
    reconfig_busy_sys1 <= reconfig_busy_50;
    reconfig_busy_sys2 <= reconfig_busy_sys1;
    pll_locked_sys1    <= ao486_pll_locked & cpu_clk_pll_locked;
    pll_locked_sys2    <= pll_locked_sys1;
    clock_rate_sys1    <= cur_clock_rate_50;
    clock_rate_sys2    <= clock_rate_sys1;
end

// Synchronized signals for bridge readback
wire [2:0]  cpu_speed_ack      = speed_ack_sys2;
wire        cpu_reconfig_busy  = reconfig_busy_sys2;
wire        cpu_pll_locked_sys = pll_locked_sys2;
wire [27:0] cpu_clock_rate_sys = clock_rate_sys2;

logic [1:0] sys_rst_sync;
always_ff @(posedge sys_clk or posedge ninit_done) begin
    if (ninit_done)
        sys_rst_sync <= 2'b00;
    else
        sys_rst_sync <= {sys_rst_sync[0], sys_pll_locked};
end
wire sys_reset_n = sys_rst_sync[1];

// vid_clk domain reset (async assert from ninit_done, sync deassert on vid_clk)
logic [1:0] vid_rst_sync;
always_ff @(posedge vid_clk or posedge ninit_done) begin
    if (ninit_done)
        vid_rst_sync <= 2'b00;
    else
        vid_rst_sync <= {vid_rst_sync[0], sys_pll_locked};
end
wire vid_reset_n = vid_rst_sync[1];

logic [1:0] aud_rst_sync;
always_ff @(posedge audio_mclk or posedge ninit_done) begin
    if (ninit_done)
        aud_rst_sync <= 2'b00;
    else
        aud_rst_sync <= {aud_rst_sync[0], audio_pll_locked};
end
wire audio_reset_n = aud_rst_sync[1];

logic [1:0] i2c_rst_sync;
always_ff @(posedge CLOCK2_50 or posedge ninit_done) begin
    if (ninit_done)
        i2c_rst_sync <= 2'b00;
    else
        i2c_rst_sync <= {i2c_rst_sync[0], 1'b1};
end
wire i2c_reset_n = i2c_rst_sync[1];

// ============================================================================
// HPS system (Platform Designer / qsys_top)
// ============================================================================

wire [2:0] fpga_led_pio;
wire [3:0] fpga_dipsw_pio;
wire [1:0] fpga_debounced_buttons;
wire [3:0] fpga_button_pio;

assign fpga_dipsw_pio  = SW;
assign fpga_button_pio = {2'b11, fpga_debounced_buttons};

wire         h2f_reset_reset;
wire [3:0]   h2f_axi_awid;
wire [37:0]  h2f_axi_awaddr;
wire [7:0]   h2f_axi_awlen;
wire [2:0]   h2f_axi_awsize;
wire [1:0]   h2f_axi_awburst;
wire         h2f_axi_awlock;
wire [3:0]   h2f_axi_awcache;
wire [2:0]   h2f_axi_awprot;
wire         h2f_axi_awvalid;
wire         h2f_axi_awready;
wire [127:0] h2f_axi_wdata;
wire [15:0]  h2f_axi_wstrb;
wire         h2f_axi_wlast;
wire         h2f_axi_wvalid;
wire         h2f_axi_wready;
wire [3:0]   h2f_axi_bid;
wire [1:0]   h2f_axi_bresp;
wire         h2f_axi_bvalid;
wire         h2f_axi_bready;
wire [3:0]   h2f_axi_arid;
wire [37:0]  h2f_axi_araddr;
wire [7:0]   h2f_axi_arlen;
wire [2:0]   h2f_axi_arsize;
wire [1:0]   h2f_axi_arburst;
wire         h2f_axi_arlock;
wire [3:0]   h2f_axi_arcache;
wire [2:0]   h2f_axi_arprot;
wire         h2f_axi_arvalid;
wire         h2f_axi_arready;
wire [3:0]   h2f_axi_rid;
wire [127:0] h2f_axi_rdata;
wire [1:0]   h2f_axi_rresp;
wire         h2f_axi_rlast;
wire         h2f_axi_rvalid;
wire         h2f_axi_rready;

qsys_top soc_inst (
    .clk_100_clk                               (sys_clk),
    .reset_reset_n                             (reset_n),
    .ninit_done_ninit_done                     (ninit_done),

    .led_pio_external_connection_in_port       (fpga_led_pio),
    .led_pio_external_connection_out_port      (fpga_led_pio),
    .dipsw_pio_external_connection_export      (fpga_dipsw_pio),
    .button_pio_external_connection_export     (fpga_button_pio),

    .hps_io_hps_osc_clk                        (HPS_CLK_25),
    .hps_io_emac0_tx_clk                       (HPS_ENET_TX_CLK),
    .hps_io_emac0_rx_clk                       (HPS_ENET_RX_CLK),
    .hps_io_emac0_tx_ctl                       (HPS_ENET_TX_CTL),
    .hps_io_emac0_rx_ctl                       (HPS_ENET_RX_CTL),
    .hps_io_emac0_txd0                         (HPS_ENET_TX_DATA[0]),
    .hps_io_emac0_txd1                         (HPS_ENET_TX_DATA[1]),
    .hps_io_emac0_txd2                         (HPS_ENET_TX_DATA[2]),
    .hps_io_emac0_txd3                         (HPS_ENET_TX_DATA[3]),
    .hps_io_emac0_rxd0                         (HPS_ENET_RX_DATA[0]),
    .hps_io_emac0_rxd1                         (HPS_ENET_RX_DATA[1]),
    .hps_io_emac0_rxd2                         (HPS_ENET_RX_DATA[2]),
    .hps_io_emac0_rxd3                         (HPS_ENET_RX_DATA[3]),
    .hps_io_mdio0_mdio                         (HPS_ENET_MDIO),
    .hps_io_mdio0_mdc                          (HPS_ENET_MDC),
    .hps_io_sdmmc_cclk                         (HPS_SD_CLK),
    .hps_io_sdmmc_cmd                          (HPS_SD_CMD),
    .hps_io_sdmmc_data0                        (HPS_SD_DATA[0]),
    .hps_io_sdmmc_data1                        (HPS_SD_DATA[1]),
    .hps_io_sdmmc_data2                        (HPS_SD_DATA[2]),
    .hps_io_sdmmc_data3                        (HPS_SD_DATA[3]),
    .hps_io_uart1_rx                           (HPS_UART_RX),
    .hps_io_uart1_tx                           (HPS_UART_TX),
    .hps_io_usb0_clk                           (HPS_USB_CLK),
    .hps_io_usb0_stp                           (HPS_USB_STP),
    .hps_io_usb0_dir                           (HPS_USB_DIR),
    .hps_io_usb0_nxt                           (HPS_USB_NXT),
    .hps_io_usb0_data0                         (HPS_USB_DATA[0]),
    .hps_io_usb0_data1                         (HPS_USB_DATA[1]),
    .hps_io_usb0_data2                         (HPS_USB_DATA[2]),
    .hps_io_usb0_data3                         (HPS_USB_DATA[3]),
    .hps_io_usb0_data4                         (HPS_USB_DATA[4]),
    .hps_io_usb0_data5                         (HPS_USB_DATA[5]),
    .hps_io_usb0_data6                         (HPS_USB_DATA[6]),
    .hps_io_usb0_data7                         (HPS_USB_DATA[7]),
    .hps_io_i2c1_sda                           (HPS_I2C_SDA),
    .hps_io_i2c1_scl                           (HPS_I2C_SCL),
    .hps_io_gpio28                             (HPS_GSENSOR_INT),
    .hps_io_gpio34                             (HPS_GSENSOR_I2C_EN),
    .hps_io_gpio40                             (HPS_KEY),
    .hps_io_gpio41                             (HPS_LED),

    .h2f_reset_reset                           (h2f_reset_reset),

    .subsys_hps_hps2fpga_awid                  (h2f_axi_awid),
    .subsys_hps_hps2fpga_awaddr                (h2f_axi_awaddr),
    .subsys_hps_hps2fpga_awlen                 (h2f_axi_awlen),
    .subsys_hps_hps2fpga_awsize                (h2f_axi_awsize),
    .subsys_hps_hps2fpga_awburst               (h2f_axi_awburst),
    .subsys_hps_hps2fpga_awlock                (h2f_axi_awlock),
    .subsys_hps_hps2fpga_awcache               (h2f_axi_awcache),
    .subsys_hps_hps2fpga_awprot                (h2f_axi_awprot),
    .subsys_hps_hps2fpga_awvalid               (h2f_axi_awvalid),
    .subsys_hps_hps2fpga_awready               (h2f_axi_awready),
    .subsys_hps_hps2fpga_wdata                 (h2f_axi_wdata),
    .subsys_hps_hps2fpga_wstrb                 (h2f_axi_wstrb),
    .subsys_hps_hps2fpga_wlast                 (h2f_axi_wlast),
    .subsys_hps_hps2fpga_wvalid                (h2f_axi_wvalid),
    .subsys_hps_hps2fpga_wready                (h2f_axi_wready),
    .subsys_hps_hps2fpga_bid                   (h2f_axi_bid),
    .subsys_hps_hps2fpga_bresp                 (h2f_axi_bresp),
    .subsys_hps_hps2fpga_bvalid                (h2f_axi_bvalid),
    .subsys_hps_hps2fpga_bready                (h2f_axi_bready),
    .subsys_hps_hps2fpga_arid                  (h2f_axi_arid),
    .subsys_hps_hps2fpga_araddr                (h2f_axi_araddr),
    .subsys_hps_hps2fpga_arlen                 (h2f_axi_arlen),
    .subsys_hps_hps2fpga_arsize                (h2f_axi_arsize),
    .subsys_hps_hps2fpga_arburst               (h2f_axi_arburst),
    .subsys_hps_hps2fpga_arlock                (h2f_axi_arlock),
    .subsys_hps_hps2fpga_arcache               (h2f_axi_arcache),
    .subsys_hps_hps2fpga_arprot                (h2f_axi_arprot),
    .subsys_hps_hps2fpga_arvalid               (h2f_axi_arvalid),
    .subsys_hps_hps2fpga_arready               (h2f_axi_arready),
    .subsys_hps_hps2fpga_rid                   (h2f_axi_rid),
    .subsys_hps_hps2fpga_rdata                 (h2f_axi_rdata),
    .subsys_hps_hps2fpga_rresp                 (h2f_axi_rresp),
    .subsys_hps_hps2fpga_rlast                 (h2f_axi_rlast),
    .subsys_hps_hps2fpga_rvalid                (h2f_axi_rvalid),
    .subsys_hps_hps2fpga_rready                (h2f_axi_rready),

    .f2h_irq1_in_irq                           (32'd0),

    .subsys_hps_h2f_warm_reset_handshake_reset_req (),
    .subsys_hps_h2f_warm_reset_handshake_reset_ack (1'b0),

    // FPGA-to-SDRAM AXI4 bridge — idled (ao486 uses FPGA LPDDR4B instead)
    .f2sdram_araddr                            (32'd0),
    .f2sdram_arburst                           (2'b01),
    .f2sdram_arcache                           (4'd0),
    .f2sdram_arid                              (5'd0),
    .f2sdram_arlen                             (8'd0),
    .f2sdram_arlock                            (1'b0),
    .f2sdram_arprot                            (3'd0),
    .f2sdram_arqos                             (4'd0),
    .f2sdram_arready                           (),
    .f2sdram_arsize                            (3'd0),
    .f2sdram_arvalid                           (1'b0),
    .f2sdram_awaddr                            (32'd0),
    .f2sdram_awburst                           (2'b01),
    .f2sdram_awcache                           (4'd0),
    .f2sdram_awid                              (5'd0),
    .f2sdram_awlen                             (8'd0),
    .f2sdram_awlock                            (1'b0),
    .f2sdram_awprot                            (3'd0),
    .f2sdram_awqos                             (4'd0),
    .f2sdram_awready                           (),
    .f2sdram_awsize                            (3'd0),
    .f2sdram_awvalid                           (1'b0),
    .f2sdram_bid                               (),
    .f2sdram_bready                            (1'b1),
    .f2sdram_bresp                             (),
    .f2sdram_bvalid                            (),
    .f2sdram_rdata                             (),
    .f2sdram_rid                               (),
    .f2sdram_rlast                             (),
    .f2sdram_rready                            (1'b1),
    .f2sdram_rresp                             (),
    .f2sdram_rvalid                            (),
    .f2sdram_wdata                             (256'd0),
    .f2sdram_wlast                             (1'b0),
    .f2sdram_wready                            (),
    .f2sdram_wstrb                             (32'd0),
    .f2sdram_wvalid                            (1'b0),
    .f2sdram_aruser                            (8'd0),
    .f2sdram_awuser                            (8'd0),
    .f2sdram_wuser                             (8'd0),
    .f2sdram_buser                             (),
    .f2sdram_arregion                          (4'd0),
    .f2sdram_ruser                             (),
    .f2sdram_awregion                          (4'd0),

    .emif_hps_emif_mem_0_mem_cs                (LPDDR4A_CS_n),
    .emif_hps_emif_mem_0_mem_ca                (LPDDR4A_CA),
    .emif_hps_emif_mem_0_mem_cke               (LPDDR4A_CKE),
    .emif_hps_emif_mem_0_mem_dq                (LPDDR4A_DQ),
    .emif_hps_emif_mem_0_mem_dqs_t             (LPDDR4A_DQS),
    .emif_hps_emif_mem_0_mem_dqs_c             (LPDDR4A_DQS_n),
    .emif_hps_emif_mem_0_mem_dmi               (LPDDR4A_DM),
    .emif_hps_emif_mem_ck_0_mem_ck_t           (LPDDR4A_CK),
    .emif_hps_emif_mem_ck_0_mem_ck_c           (LPDDR4A_CK_n),
    .emif_hps_emif_mem_reset_n_mem_reset_n     (LPDDR4A_RESET_n),
    .emif_hps_emif_oct_0_oct_rzqin             (LPDDR4A_RZQ),
    .emif_hps_emif_ref_clk_0_clk               (LPDDR4A_REFCLK_p)
);

debounce debounce_inst (
    .clk      (sys_clk),
    .reset_n  (sys_reset_n),
    .data_in  (KEY),
    .data_out (fpga_debounced_buttons)
);
defparam debounce_inst.WIDTH         = 2;
defparam debounce_inst.POLARITY      = "LOW";
defparam debounce_inst.TIMEOUT       = 10000;
defparam debounce_inst.TIMEOUT_WIDTH = 32;

// ============================================================================
// FPGA LPDDR4B EMIF — dedicated memory for ao486 core
// ============================================================================

wire        emif_clk;           // ~310 MHz EMIF user clock
wire        emif_reset_n;       // EMIF calibration-ready reset
wire        emif_pll_locked;

// EMIF AXI4 slave port wires (after mux)
wire [29:0] emif_axi_awaddr;
wire [1:0]  emif_axi_awburst;
wire [6:0]  emif_axi_awid;
wire [7:0]  emif_axi_awlen;
wire [2:0]  emif_axi_awsize;
wire        emif_axi_awvalid;
wire        emif_axi_awready;
wire [13:0] emif_axi_awuser;
wire [2:0]  emif_axi_awprot;
wire [255:0] emif_axi_wdata;
wire [31:0] emif_axi_wstrb;
wire        emif_axi_wlast;
wire        emif_axi_wvalid;
wire        emif_axi_wready;
wire [6:0]  emif_axi_bid;
wire [1:0]  emif_axi_bresp;
wire        emif_axi_bvalid;
wire        emif_axi_bready;
wire [29:0] emif_axi_araddr;
wire [1:0]  emif_axi_arburst;
wire [6:0]  emif_axi_arid;
wire [7:0]  emif_axi_arlen;
wire [2:0]  emif_axi_arsize;
wire        emif_axi_arvalid;
wire        emif_axi_arready;
wire [13:0] emif_axi_aruser;
wire [2:0]  emif_axi_arprot;
wire [6:0]  emif_axi_rid;
wire [255:0] emif_axi_rdata;
wire [1:0]  emif_axi_rresp;
wire        emif_axi_rlast;
wire        emif_axi_rvalid;
wire        emif_axi_rready;

EMIF_Qsys u_emif_lpddr4b (
    // IOPLL reference clock and control
    .iopll_refclk_clk                         (CLOCK2_50),
    .iopll_reset_reset                        (ninit_done),
    .iopll_locked_export                      (emif_pll_locked),
    .iopll_outclk_axi4_lite_clk              (),   // AXI4-Lite clock (unused)

    // Reset
    .reset_reset_n                            (~ninit_done),

    // 310 MHz user clock output
    .clock_310m_out_clk_clk                   (emif_clk),

    // Calibration-ready reset
    .emif_lpddr4b_s0_axi4_ctrl_ready_reset_n (emif_reset_n),

    // AXI4 slave — main data port
    .emif_lpddr4b_s0_axi4_awaddr             (emif_axi_awaddr),
    .emif_lpddr4b_s0_axi4_awburst            (emif_axi_awburst),
    .emif_lpddr4b_s0_axi4_awid               (emif_axi_awid),
    .emif_lpddr4b_s0_axi4_awlen              (emif_axi_awlen),
    .emif_lpddr4b_s0_axi4_awsize             (emif_axi_awsize),
    .emif_lpddr4b_s0_axi4_awvalid            (emif_axi_awvalid),
    .emif_lpddr4b_s0_axi4_awready            (emif_axi_awready),
    .emif_lpddr4b_s0_axi4_awuser             (emif_axi_awuser),
    .emif_lpddr4b_s0_axi4_awprot             (emif_axi_awprot),
    .emif_lpddr4b_s0_axi4_awlock             (1'b0),
    .emif_lpddr4b_s0_axi4_awqos              (4'd0),
    .emif_lpddr4b_s0_axi4_wdata              (emif_axi_wdata),
    .emif_lpddr4b_s0_axi4_wstrb              (emif_axi_wstrb),
    .emif_lpddr4b_s0_axi4_wlast              (emif_axi_wlast),
    .emif_lpddr4b_s0_axi4_wvalid             (emif_axi_wvalid),
    .emif_lpddr4b_s0_axi4_wready             (emif_axi_wready),
    .emif_lpddr4b_s0_axi4_bid                (emif_axi_bid),
    .emif_lpddr4b_s0_axi4_bresp              (emif_axi_bresp),
    .emif_lpddr4b_s0_axi4_bvalid             (emif_axi_bvalid),
    .emif_lpddr4b_s0_axi4_bready             (emif_axi_bready),
    .emif_lpddr4b_s0_axi4_araddr             (emif_axi_araddr),
    .emif_lpddr4b_s0_axi4_arburst            (emif_axi_arburst),
    .emif_lpddr4b_s0_axi4_arid               (emif_axi_arid),
    .emif_lpddr4b_s0_axi4_arlen              (emif_axi_arlen),
    .emif_lpddr4b_s0_axi4_arsize             (emif_axi_arsize),
    .emif_lpddr4b_s0_axi4_arvalid            (emif_axi_arvalid),
    .emif_lpddr4b_s0_axi4_arready            (emif_axi_arready),
    .emif_lpddr4b_s0_axi4_aruser             (emif_axi_aruser),
    .emif_lpddr4b_s0_axi4_arprot             (emif_axi_arprot),
    .emif_lpddr4b_s0_axi4_arlock             (1'b0),
    .emif_lpddr4b_s0_axi4_arqos              (4'd0),
    .emif_lpddr4b_s0_axi4_rid                (emif_axi_rid),
    .emif_lpddr4b_s0_axi4_rdata              (emif_axi_rdata),
    .emif_lpddr4b_s0_axi4_rresp              (emif_axi_rresp),
    .emif_lpddr4b_s0_axi4_rlast              (emif_axi_rlast),
    .emif_lpddr4b_s0_axi4_rvalid             (emif_axi_rvalid),
    .emif_lpddr4b_s0_axi4_rready             (emif_axi_rready),

    // AXI4-Lite — calibration/status (tie off)
    .emif_lpddr4b_s0_axi4lite_clock_clk      (emif_clk),
    .emif_lpddr4b_s0_axi4lite_reset_n_reset_n(emif_reset_n),
    .emif_lpddr4b_s0_axi4lite_awaddr         (27'd0),
    .emif_lpddr4b_s0_axi4lite_awprot         (3'd0),
    .emif_lpddr4b_s0_axi4lite_awvalid        (1'b0),
    .emif_lpddr4b_s0_axi4lite_awready        (),
    .emif_lpddr4b_s0_axi4lite_araddr         (27'd0),
    .emif_lpddr4b_s0_axi4lite_arprot         (3'd0),
    .emif_lpddr4b_s0_axi4lite_arvalid        (1'b0),
    .emif_lpddr4b_s0_axi4lite_arready        (),
    .emif_lpddr4b_s0_axi4lite_wdata          (32'd0),
    .emif_lpddr4b_s0_axi4lite_wstrb          (4'd0),
    .emif_lpddr4b_s0_axi4lite_wvalid         (1'b0),
    .emif_lpddr4b_s0_axi4lite_wready         (),
    .emif_lpddr4b_s0_axi4lite_bready         (1'b1),
    .emif_lpddr4b_s0_axi4lite_bresp          (),
    .emif_lpddr4b_s0_axi4lite_bvalid         (),
    .emif_lpddr4b_s0_axi4lite_rready         (1'b1),
    .emif_lpddr4b_s0_axi4lite_rdata          (),
    .emif_lpddr4b_s0_axi4lite_rresp          (),
    .emif_lpddr4b_s0_axi4lite_rvalid         (),

    // LPDDR4B memory pins
    .emif_lpddr4b_mem_mem_cs                  (LPDDR4B_CS_n),
    .emif_lpddr4b_mem_mem_ca                  (LPDDR4B_CA),
    .emif_lpddr4b_mem_mem_cke                 (LPDDR4B_CKE),
    .emif_lpddr4b_mem_mem_dq                  (LPDDR4B_DQ),
    .emif_lpddr4b_mem_mem_dqs_t               (LPDDR4B_DQS),
    .emif_lpddr4b_mem_mem_dqs_c               (LPDDR4B_DQS_n),
    .emif_lpddr4b_mem_mem_dmi                 (LPDDR4B_DM),
    .emif_lpddr4b_mem_ck_mem_ck_t             (LPDDR4B_CK),
    .emif_lpddr4b_mem_ck_mem_ck_c             (LPDDR4B_CK_n),
    .emif_lpddr4b_mem_reset_n_mem_reset_n     (LPDDR4B_RESET_n),
    .emif_lpddr4b_oct_oct_rzqin               (LPDDR4B_RZQ),
    .emif_lpddr4b_ref_clk_clk                (LPDDR4B_REFCLK_p)
);

// ============================================================================
// LPDDR4B loader — HPS writes BIOS data through register interface
// ============================================================================

wire        loader_wr_toggle;
wire        loader_rd_toggle;
wire [29:0] loader_addr;
wire [31:0] loader_wdata;
wire        loader_busy;
wire        loader_done_toggle;
wire        loader_rd_done_toggle;
wire [31:0] loader_rdata;
wire [3:0]  loader_debug;

// Loader AXI4 master wires (to mux port A)
wire [29:0] ldr_axi_awaddr;
wire [1:0]  ldr_axi_awburst;
wire [6:0]  ldr_axi_awid;
wire [7:0]  ldr_axi_awlen;
wire [2:0]  ldr_axi_awsize;
wire        ldr_axi_awvalid;
wire        ldr_axi_awready;
wire [255:0] ldr_axi_wdata;
wire [31:0] ldr_axi_wstrb;
wire        ldr_axi_wlast;
wire        ldr_axi_wvalid;
wire        ldr_axi_wready;
wire [6:0]  ldr_axi_bid;
wire [1:0]  ldr_axi_bresp;
wire        ldr_axi_bvalid;
wire        ldr_axi_bready;
wire [29:0] ldr_axi_araddr;
wire [1:0]  ldr_axi_arburst;
wire [6:0]  ldr_axi_arid;
wire [7:0]  ldr_axi_arlen;
wire [2:0]  ldr_axi_arsize;
wire        ldr_axi_arvalid;
wire        ldr_axi_arready;
wire [6:0]  ldr_axi_rid;
wire [255:0] ldr_axi_rdata;
wire [1:0]  ldr_axi_rresp;
wire        ldr_axi_rlast;
wire        ldr_axi_rvalid;
wire        ldr_axi_rready;

lpddr4b_loader u_lpddr4b_loader (
    .emif_clk         (emif_clk),
    .emif_rst         (~emif_reset_n),
    .loader_wr_pulse  (loader_wr_toggle),
    .loader_rd_pulse  (loader_rd_toggle),
    .loader_addr      (loader_addr),
    .loader_wdata     (loader_wdata),
    .loader_busy      (loader_busy),
    .loader_done_toggle (loader_done_toggle),
    .loader_rd_done_toggle (loader_rd_done_toggle),
    .loader_rdata     (loader_rdata),
    .loader_debug     (loader_debug),
    .m_axi_awaddr     (ldr_axi_awaddr),
    .m_axi_awburst    (ldr_axi_awburst),
    .m_axi_awid       (ldr_axi_awid),
    .m_axi_awlen      (ldr_axi_awlen),
    .m_axi_awsize     (ldr_axi_awsize),
    .m_axi_awvalid    (ldr_axi_awvalid),
    .m_axi_awuser     (),
    .m_axi_awprot     (),
    .m_axi_awready    (ldr_axi_awready),
    .m_axi_wdata      (ldr_axi_wdata),
    .m_axi_wstrb      (ldr_axi_wstrb),
    .m_axi_wlast      (ldr_axi_wlast),
    .m_axi_wvalid     (ldr_axi_wvalid),
    .m_axi_wready     (ldr_axi_wready),
    .m_axi_bid        (ldr_axi_bid),
    .m_axi_bresp      (ldr_axi_bresp),
    .m_axi_bvalid     (ldr_axi_bvalid),
    .m_axi_bready     (ldr_axi_bready),
    .m_axi_araddr     (ldr_axi_araddr),
    .m_axi_arburst    (ldr_axi_arburst),
    .m_axi_arid       (ldr_axi_arid),
    .m_axi_arlen      (ldr_axi_arlen),
    .m_axi_arsize     (ldr_axi_arsize),
    .m_axi_arvalid    (ldr_axi_arvalid),
    .m_axi_aruser     (),
    .m_axi_arprot     (),
    .m_axi_arready    (ldr_axi_arready),
    .m_axi_rid        (ldr_axi_rid),
    .m_axi_rdata      (ldr_axi_rdata),
    .m_axi_rresp      (ldr_axi_rresp),
    .m_axi_rlast      (ldr_axi_rlast),
    .m_axi_rvalid     (ldr_axi_rvalid),
    .m_axi_rready     (ldr_axi_rready)
);

// ============================================================================
// ddram_axi_bridge — ao486 L2 cache → AXI arbiter port 0
// ============================================================================

wire [29:0] core_axi_awaddr;
wire [1:0]  core_axi_awburst;
wire [6:0]  core_axi_awid;
wire [7:0]  core_axi_awlen;
wire [2:0]  core_axi_awsize;
wire        core_axi_awvalid;
wire        core_axi_awready;
wire [255:0] core_axi_wdata;
wire [31:0] core_axi_wstrb;
wire        core_axi_wlast;
wire        core_axi_wvalid;
wire        core_axi_wready;
wire [6:0]  core_axi_bid;
wire [1:0]  core_axi_bresp;
wire        core_axi_bvalid;
wire        core_axi_bready;
wire [29:0] core_axi_araddr;
wire [1:0]  core_axi_arburst;
wire [6:0]  core_axi_arid;
wire [7:0]  core_axi_arlen;
wire [2:0]  core_axi_arsize;
wire        core_axi_arvalid;
wire        core_axi_arready;
wire [6:0]  core_axi_rid;
wire [255:0] core_axi_rdata;
wire [1:0]  core_axi_rresp;
wire        core_axi_rlast;
wire        core_axi_rvalid;
wire        core_axi_rready;

// VGA framebuffer AXI signals → AXI arbiter port 1
wire [29:0] fb_axi_awaddr;
wire [1:0]  fb_axi_awburst;
wire [6:0]  fb_axi_awid;
wire [7:0]  fb_axi_awlen;
wire [2:0]  fb_axi_awsize;
wire        fb_axi_awvalid;
wire        fb_axi_awready;
wire [255:0] fb_axi_wdata;
wire [31:0] fb_axi_wstrb;
wire        fb_axi_wlast;
wire        fb_axi_wvalid;
wire        fb_axi_wready;
wire [6:0]  fb_axi_bid;
wire [1:0]  fb_axi_bresp;
wire        fb_axi_bvalid;
wire        fb_axi_bready;
wire [29:0] fb_axi_araddr;
wire [1:0]  fb_axi_arburst;
wire [6:0]  fb_axi_arid;
wire [7:0]  fb_axi_arlen;
wire [2:0]  fb_axi_arsize;
wire        fb_axi_arvalid;
wire        fb_axi_arready;
wire [6:0]  fb_axi_rid;
wire [255:0] fb_axi_rdata;
wire [1:0]  fb_axi_rresp;
wire        fb_axi_rlast;
wire        fb_axi_rvalid;
wire        fb_axi_rready;

// Arbiter output → EMIF mux port B
wire [29:0] arb_axi_awaddr;
wire [1:0]  arb_axi_awburst;
wire [6:0]  arb_axi_awid;
wire [7:0]  arb_axi_awlen;
wire [2:0]  arb_axi_awsize;
wire        arb_axi_awvalid;
wire        arb_axi_awready;
wire [255:0] arb_axi_wdata;
wire [31:0] arb_axi_wstrb;
wire        arb_axi_wlast;
wire        arb_axi_wvalid;
wire        arb_axi_wready;
wire [6:0]  arb_axi_bid;
wire [1:0]  arb_axi_bresp;
wire        arb_axi_bvalid;
wire        arb_axi_bready;
wire [29:0] arb_axi_araddr;
wire [1:0]  arb_axi_arburst;
wire [6:0]  arb_axi_arid;
wire [7:0]  arb_axi_arlen;
wire [2:0]  arb_axi_arsize;
wire        arb_axi_arvalid;
wire        arb_axi_arready;
wire [6:0]  arb_axi_rid;
wire [255:0] arb_axi_rdata;
wire [1:0]  arb_axi_rresp;
wire        arb_axi_rlast;
wire        arb_axi_rvalid;
wire        arb_axi_rready;

wire [31:0] bridge_dbg_req_count;
wire [31:0] bridge_dbg_done_count;
wire [2:0]  bridge_dbg_axi_state;
wire        ao486_reset;
wire [1:0]  ao486_fdd_request;
logic [2:0] ao486_rst_sync;

ddram_axi_bridge u_ddram_bridge (
    .ddram_clk        (ao486_clk),
    .ddram_rst        (ao486_reset),
    .axi_clk          (emif_clk),
    .axi_rst          (~emif_reset_n),
    .ddram_rd         (ddram_rd),
    .ddram_we         (ddram_we),
    .ddram_addr       (ddram_addr),
    .ddram_burstcnt   (ddram_burstcnt),
    .ddram_din        (ddram_din),
    .ddram_be         (ddram_be),
    .ddram_busy       (ddram_busy),
    .ddram_dout       (ddram_dout),
    .ddram_dout_ready (ddram_dout_ready),
    .m_axi_araddr     (core_axi_araddr),
    .m_axi_arburst    (core_axi_arburst),
    .m_axi_arcache    (),
    .m_axi_arid       (core_axi_arid),
    .m_axi_arlen      (core_axi_arlen),
    .m_axi_arlock     (),
    .m_axi_arprot     (),
    .m_axi_arqos      (),
    .m_axi_arsize     (core_axi_arsize),
    .m_axi_arvalid    (core_axi_arvalid),
    .m_axi_arready    (core_axi_arready),
    .m_axi_awaddr     (core_axi_awaddr),
    .m_axi_awburst    (core_axi_awburst),
    .m_axi_awcache    (),
    .m_axi_awid       (core_axi_awid),
    .m_axi_awlen      (core_axi_awlen),
    .m_axi_awlock     (),
    .m_axi_awprot     (),
    .m_axi_awqos      (),
    .m_axi_awsize     (core_axi_awsize),
    .m_axi_awvalid    (core_axi_awvalid),
    .m_axi_awready    (core_axi_awready),
    .m_axi_wdata      (core_axi_wdata),
    .m_axi_wlast      (core_axi_wlast),
    .m_axi_wstrb      (core_axi_wstrb),
    .m_axi_wvalid     (core_axi_wvalid),
    .m_axi_wready     (core_axi_wready),
    .m_axi_bid        (core_axi_bid),
    .m_axi_bresp      (core_axi_bresp),
    .m_axi_bvalid     (core_axi_bvalid),
    .m_axi_bready     (core_axi_bready),
    .m_axi_rdata      (core_axi_rdata),
    .m_axi_rid        (core_axi_rid),
    .m_axi_rlast      (core_axi_rlast),
    .m_axi_rresp      (core_axi_rresp),
    .m_axi_rvalid     (core_axi_rvalid),
    .m_axi_rready     (core_axi_rready),
    .dbg_req_count    (bridge_dbg_req_count),
    .dbg_done_count   (bridge_dbg_done_count),
    .dbg_axi_state    (bridge_dbg_axi_state)
);

// ============================================================================
// AXI arbiter — CPU + VGA framebuffer → shared EMIF port B
// ============================================================================

// Synchronize ao486_reset into emif_clk domain for arbiter core_rst
reg [2:0] ao486_rst_emif_sync = 3'b111;
always_ff @(posedge emif_clk) begin
    if (~emif_reset_n)
        ao486_rst_emif_sync <= 3'b111;
    else
        ao486_rst_emif_sync <= {ao486_rst_emif_sync[1:0], ao486_reset};
end
wire ao486_rst_emif = ao486_rst_emif_sync[2];

wire [1:0] arb_dbg_wr_grant;
wire [1:0] arb_dbg_rd_grant;

axi_fb_arbiter u_axi_fb_arb (
    .clk         (emif_clk),
    .rst         (~emif_reset_n),
    .core_rst    (ao486_rst_emif),
    // Port 0: CPU (higher priority)
    .s0_awaddr   (core_axi_awaddr),
    .s0_awburst  (core_axi_awburst),
    .s0_awid     (core_axi_awid),
    .s0_awlen    (core_axi_awlen),
    .s0_awsize   (core_axi_awsize),
    .s0_awvalid  (core_axi_awvalid),
    .s0_awready  (core_axi_awready),
    .s0_wdata    (core_axi_wdata),
    .s0_wstrb    (core_axi_wstrb),
    .s0_wlast    (core_axi_wlast),
    .s0_wvalid   (core_axi_wvalid),
    .s0_wready   (core_axi_wready),
    .s0_bid      (core_axi_bid),
    .s0_bresp    (core_axi_bresp),
    .s0_bvalid   (core_axi_bvalid),
    .s0_bready   (core_axi_bready),
    .s0_araddr   (core_axi_araddr),
    .s0_arburst  (core_axi_arburst),
    .s0_arid     (core_axi_arid),
    .s0_arlen    (core_axi_arlen),
    .s0_arsize   (core_axi_arsize),
    .s0_arvalid  (core_axi_arvalid),
    .s0_arready  (core_axi_arready),
    .s0_rid      (core_axi_rid),
    .s0_rdata    (core_axi_rdata),
    .s0_rresp    (core_axi_rresp),
    .s0_rlast    (core_axi_rlast),
    .s0_rvalid   (core_axi_rvalid),
    .s0_rready   (core_axi_rready),
    // Port 1: VGA framebuffer (lower priority)
    .s1_awaddr   (fb_axi_awaddr),
    .s1_awburst  (fb_axi_awburst),
    .s1_awid     (fb_axi_awid),
    .s1_awlen    (fb_axi_awlen),
    .s1_awsize   (fb_axi_awsize),
    .s1_awvalid  (fb_axi_awvalid),
    .s1_awready  (fb_axi_awready),
    .s1_wdata    (fb_axi_wdata),
    .s1_wstrb    (fb_axi_wstrb),
    .s1_wlast    (fb_axi_wlast),
    .s1_wvalid   (fb_axi_wvalid),
    .s1_wready   (fb_axi_wready),
    .s1_bid      (fb_axi_bid),
    .s1_bresp    (fb_axi_bresp),
    .s1_bvalid   (fb_axi_bvalid),
    .s1_bready   (fb_axi_bready),
    .s1_araddr   (fb_axi_araddr),
    .s1_arburst  (fb_axi_arburst),
    .s1_arid     (fb_axi_arid),
    .s1_arlen    (fb_axi_arlen),
    .s1_arsize   (fb_axi_arsize),
    .s1_arvalid  (fb_axi_arvalid),
    .s1_arready  (fb_axi_arready),
    .s1_rid      (fb_axi_rid),
    .s1_rdata    (fb_axi_rdata),
    .s1_rresp    (fb_axi_rresp),
    .s1_rlast    (fb_axi_rlast),
    .s1_rvalid   (fb_axi_rvalid),
    .s1_rready   (fb_axi_rready),
    // Output to EMIF mux port B
    .m_awaddr    (arb_axi_awaddr),
    .m_awburst   (arb_axi_awburst),
    .m_awid      (arb_axi_awid),
    .m_awlen     (arb_axi_awlen),
    .m_awsize    (arb_axi_awsize),
    .m_awvalid   (arb_axi_awvalid),
    .m_awready   (arb_axi_awready),
    .m_wdata     (arb_axi_wdata),
    .m_wstrb     (arb_axi_wstrb),
    .m_wlast     (arb_axi_wlast),
    .m_wvalid    (arb_axi_wvalid),
    .m_wready    (arb_axi_wready),
    .m_bid       (arb_axi_bid),
    .m_bresp     (arb_axi_bresp),
    .m_bvalid    (arb_axi_bvalid),
    .m_bready    (arb_axi_bready),
    .m_araddr    (arb_axi_araddr),
    .m_arburst   (arb_axi_arburst),
    .m_arid      (arb_axi_arid),
    .m_arlen     (arb_axi_arlen),
    .m_arsize    (arb_axi_arsize),
    .m_arvalid   (arb_axi_arvalid),
    .m_arready   (arb_axi_arready),
    .m_rid       (arb_axi_rid),
    .m_rdata     (arb_axi_rdata),
    .m_rresp     (arb_axi_rresp),
    .m_rlast     (arb_axi_rlast),
    .m_rvalid    (arb_axi_rvalid),
    .m_rready    (arb_axi_rready),
    .dbg_wr_grant(arb_dbg_wr_grant),
    .dbg_rd_grant(arb_dbg_rd_grant)
);

// ============================================================================
// EMIF AXI mux — loader during boot, ao486+VGA during runtime
// ============================================================================

// Synchronize rom_loaded to emif_clk domain for mux select
logic [1:0] rom_loaded_emif_sync;
always_ff @(posedge emif_clk or negedge emif_reset_n) begin
    if (!emif_reset_n)
        rom_loaded_emif_sync <= 2'b00;
    else
        rom_loaded_emif_sync <= {rom_loaded_emif_sync[0], ao486_rom_loaded};
end
wire emif_mux_sel = rom_loaded_emif_sync[1]; // 0=loader, 1=ao486

emif_axi_mux u_emif_mux (
    .clk        (emif_clk),
    .rst_n      (emif_reset_n),
    .sel        (emif_mux_sel),
    // Port A: loader
    .a_awaddr   (ldr_axi_awaddr),
    .a_awburst  (ldr_axi_awburst),
    .a_awid     (ldr_axi_awid),
    .a_awlen    (ldr_axi_awlen),
    .a_awsize   (ldr_axi_awsize),
    .a_awvalid  (ldr_axi_awvalid),
    .a_awready  (ldr_axi_awready),
    .a_wdata    (ldr_axi_wdata),
    .a_wstrb    (ldr_axi_wstrb),
    .a_wlast    (ldr_axi_wlast),
    .a_wvalid   (ldr_axi_wvalid),
    .a_wready   (ldr_axi_wready),
    .a_bid      (ldr_axi_bid),
    .a_bresp    (ldr_axi_bresp),
    .a_bvalid   (ldr_axi_bvalid),
    .a_bready   (ldr_axi_bready),
    .a_araddr   (ldr_axi_araddr),
    .a_arburst  (ldr_axi_arburst),
    .a_arid     (ldr_axi_arid),
    .a_arlen    (ldr_axi_arlen),
    .a_arsize   (ldr_axi_arsize),
    .a_arvalid  (ldr_axi_arvalid),
    .a_arready  (ldr_axi_arready),
    .a_rid      (ldr_axi_rid),
    .a_rdata    (ldr_axi_rdata),
    .a_rresp    (ldr_axi_rresp),
    .a_rlast    (ldr_axi_rlast),
    .a_rvalid   (ldr_axi_rvalid),
    .a_rready   (ldr_axi_rready),
    // Port B: ao486 + VGA framebuffer (via arbiter)
    .b_awaddr   (arb_axi_awaddr),
    .b_awburst  (arb_axi_awburst),
    .b_awid     (arb_axi_awid),
    .b_awlen    (arb_axi_awlen),
    .b_awsize   (arb_axi_awsize),
    .b_awvalid  (arb_axi_awvalid),
    .b_awready  (arb_axi_awready),
    .b_wdata    (arb_axi_wdata),
    .b_wstrb    (arb_axi_wstrb),
    .b_wlast    (arb_axi_wlast),
    .b_wvalid   (arb_axi_wvalid),
    .b_wready   (arb_axi_wready),
    .b_bid      (arb_axi_bid),
    .b_bresp    (arb_axi_bresp),
    .b_bvalid   (arb_axi_bvalid),
    .b_bready   (arb_axi_bready),
    .b_araddr   (arb_axi_araddr),
    .b_arburst  (arb_axi_arburst),
    .b_arid     (arb_axi_arid),
    .b_arlen    (arb_axi_arlen),
    .b_arsize   (arb_axi_arsize),
    .b_arvalid  (arb_axi_arvalid),
    .b_arready  (arb_axi_arready),
    .b_rid      (arb_axi_rid),
    .b_rdata    (arb_axi_rdata),
    .b_rresp    (arb_axi_rresp),
    .b_rlast    (arb_axi_rlast),
    .b_rvalid   (arb_axi_rvalid),
    .b_rready   (arb_axi_rready),
    // EMIF slave
    .m_awaddr   (emif_axi_awaddr),
    .m_awburst  (emif_axi_awburst),
    .m_awid     (emif_axi_awid),
    .m_awlen    (emif_axi_awlen),
    .m_awsize   (emif_axi_awsize),
    .m_awvalid  (emif_axi_awvalid),
    .m_awready  (emif_axi_awready),
    .m_wdata    (emif_axi_wdata),
    .m_wstrb    (emif_axi_wstrb),
    .m_wlast    (emif_axi_wlast),
    .m_wvalid   (emif_axi_wvalid),
    .m_wready   (emif_axi_wready),
    .m_bid      (emif_axi_bid),
    .m_bresp    (emif_axi_bresp),
    .m_bvalid   (emif_axi_bvalid),
    .m_bready   (emif_axi_bready),
    .m_araddr   (emif_axi_araddr),
    .m_arburst  (emif_axi_arburst),
    .m_arid     (emif_axi_arid),
    .m_arlen    (emif_axi_arlen),
    .m_arsize   (emif_axi_arsize),
    .m_arvalid  (emif_axi_arvalid),
    .m_arready  (emif_axi_arready),
    .m_rid      (emif_axi_rid),
    .m_rdata    (emif_axi_rdata),
    .m_rresp    (emif_axi_rresp),
    .m_rlast    (emif_axi_rlast),
    .m_rvalid   (emif_axi_rvalid),
    .m_rready   (emif_axi_rready)
);

// EMIF AXI user/prot signals — directly assigned (not through mux)
assign emif_axi_awuser = 14'd0;
assign emif_axi_awprot = 3'b010;
assign emif_axi_aruser = 14'd0;
assign emif_axi_arprot = 3'b010;

// ============================================================================
// ao486 HPS bridge scaffold
// ============================================================================

wire        ao486_core_reset;
wire        ao486_rom_loaded;
wire        ao486_video_enable;
wire        ao486_audio_enable;
wire [1:0]  ao486_boot_mode;
wire [5:0]  ao486_bootcfg;
wire        ao486_lpddr_enable;
wire        ao486_lpddr_layout_valid;
wire        ao486_bios_present;
wire        ao486_vgabios_present;
wire        ao486_bootblob_present;
wire [63:0] ao486_lpddr_base;
wire [31:0] ao486_lpddr_size;
wire [31:0] ao486_lowmem_offset;
wire [31:0] ao486_lowmem_size;
wire [31:0] ao486_himem_offset;
wire [31:0] ao486_himem_size;
wire [31:0] ao486_bios_offset;
wire [31:0] ao486_bios_size;
wire [31:0] ao486_vgabios_offset;
wire [31:0] ao486_vgabios_size;
wire [31:0] ao486_bootblob_offset;
wire [31:0] ao486_bootblob_size;
wire        ao486_mem_descriptors_ok;
wire        ao486_mem_frontend_ready;
wire        ao486_mem_bridge_exposed;
wire        ao486_mem_service_ready;
wire [31:0] ao486_mem_status;
wire [31:0] ao486_mem_error_code;
wire [31:0] ao486_mem_service_status;
wire [31:0] ao486_mem_request_count;
wire [31:0] ao486_mem_completion_count;
wire [31:0] ao486_mem_service_error_count;
wire [63:0] ao486_lowmem_abs_base;
wire [63:0] ao486_himem_abs_base;
wire [63:0] ao486_bios_abs_base;
wire [63:0] ao486_vgabios_abs_base;
wire [63:0] ao486_bootblob_abs_base;
wire        ao486_mem_req_valid = 1'b0;
wire        ao486_mem_req_write = 1'b0;
wire [31:0] ao486_mem_req_addr = 32'd0;
wire [31:0] ao486_mem_req_wdata = 32'd0;
wire [3:0]  ao486_mem_req_byteenable = 4'd0;
wire        ao486_mem_resp_ready = 1'b1;
wire        ao486_mem_req_ready;
wire        ao486_mem_resp_valid;
wire [31:0] ao486_mem_resp_rdata;
wire        ao486_mem_resp_error;
wire [31:0] bridge_joy0;
wire [31:0] bridge_joy1;
wire [31:0] bridge_joy0_raw;
wire        bridge_ps2_kbd_wr;
wire [7:0]  bridge_ps2_kbd_wdata;
wire        bridge_ps2_kbd_full;
wire        bridge_ps2_mouse_wr;
wire [7:0]  bridge_ps2_mouse_wdata;
wire        bridge_ps2_mouse_full;

logic [31:0] ao486_frame_counter;
logic [31:0] ao486_audio_counter;

wire hdmi_ready;

// ========================================================================
// DS2 Wired Controller (shared platform module in retroDE_splash)
// Exposes a DualShock 2 on GPIO_0 JP1 as:
//   1. Read-only platform registers at bridge offsets 0x0F0/0x0F4
//      (same layout as Atari/NES cores — OSD and input stack share code)
//   2. Digital joystick input into ao486_sys.joystick_dig_1, remapped from
//      the RetroDE joy bitmap to the MiSTer joystick bitmap that soc/joystick.v
//      expects. Enables gameport (I/O 0x200-0x207) joystick support in DOS
//      games. Single-pad: joystick_dis[1] is always held so P2 is inactive.
//
// NOTE: ao486 sys_clk = 148.5 MHz (not 85.9 MHz like NES/Atari). The SPI
// divider inside ds2_controller derives the 125 kHz DS2 clock from this.
// ========================================================================
wire [31:0] ds2_buttons;
wire        ds2_connected;
wire        ds2_error;

ds2_controller #(
    .CLK_HZ (148_500_000)
) u_ds2 (
    .clk           (sys_clk),
    .reset_n       (sys_reset_n),
    .ds2_clk       (GPIO_0_DS2_CLK),
    .ds2_cmd       (GPIO_0_DS2_CMD),
    .ds2_data      (GPIO_0_DS2_DATA),
    .ds2_attn      (GPIO_0_DS2_ATTN),
    .ds2_buttons   (ds2_buttons),
    .ds2_connected (ds2_connected),
    .ds2_error     (ds2_error)
);

// Remap RetroDE joy bitmap to MiSTer joystick dig_1 bitmap.
//
//   RetroDE bit → MiSTer bit      (semantic)
//   -----------------------------------------
//   0 RIGHT     → 0  RIGHT
//   1 LEFT      → 1  LEFT
//   2 DOWN      → 2  DOWN
//   3 UP        → 3  UP
//   4 START     → 8  START
//   5 SELECT    → 9  SEL
//   6 Y (Square)→ 7  BUT4
//   7 B (Cross) → 4  BUT1   (primary fire — thumb-closest button)
//   8 X (Tri)   → 6  BUT3
//   9 A (Circle)→ 5  BUT2   (secondary fire)
//   10 L (L1)   → 11 L1
//   11 R (R1)   → 10 R1
//
// Buttons are active-high in both bitmaps; no inversion needed.
// R2/L2 (MiSTer bits 12/13) are unused — DS2 doesn't expose them separately.
wire [13:0] ao486_joy1_dig;
assign ao486_joy1_dig[0]  = ds2_buttons[0];   // RIGHT
assign ao486_joy1_dig[1]  = ds2_buttons[1];   // LEFT
assign ao486_joy1_dig[2]  = ds2_buttons[2];   // DOWN
assign ao486_joy1_dig[3]  = ds2_buttons[3];   // UP
assign ao486_joy1_dig[4]  = ds2_buttons[7];   // BUT1 ← Cross  (primary fire)
assign ao486_joy1_dig[5]  = ds2_buttons[9];   // BUT2 ← Circle
assign ao486_joy1_dig[6]  = ds2_buttons[8];   // BUT3 ← Triangle
assign ao486_joy1_dig[7]  = ds2_buttons[6];   // BUT4 ← Square
assign ao486_joy1_dig[8]  = ds2_buttons[4];   // START
assign ao486_joy1_dig[9]  = ds2_buttons[5];   // SEL
assign ao486_joy1_dig[10] = ds2_buttons[11];  // R1
assign ao486_joy1_dig[11] = ds2_buttons[10];  // L1
assign ao486_joy1_dig[12] = 1'b0;             // R2 (unused)
assign ao486_joy1_dig[13] = 1'b0;             // L2 (unused)

// joystick_dis: [0]=disable P1, [1]=disable P2. Disable P1 when no DS2 is
// plugged in so games see the idle/neutral readout instead of random floating
// values. P2 is always disabled — the core only has one GPIO_0 DS2 port.
wire [1:0] ao486_joy_dis = {1'b1, ~ds2_connected};

ao486_hps_bridge u_hps_bridge (
    .clk              (sys_clk),
    .reset_n          (sys_reset_n),
    .h2f_reset        (h2f_reset_reset),

    .s_axi_awid       (h2f_axi_awid),
    .s_axi_awaddr     (h2f_axi_awaddr),
    .s_axi_awlen      (h2f_axi_awlen),
    .s_axi_awsize     (h2f_axi_awsize),
    .s_axi_awburst    (h2f_axi_awburst),
    .s_axi_awlock     (h2f_axi_awlock),
    .s_axi_awcache    (h2f_axi_awcache),
    .s_axi_awprot     (h2f_axi_awprot),
    .s_axi_awvalid    (h2f_axi_awvalid),
    .s_axi_awready    (h2f_axi_awready),
    .s_axi_wdata      (h2f_axi_wdata),
    .s_axi_wstrb      (h2f_axi_wstrb),
    .s_axi_wlast      (h2f_axi_wlast),
    .s_axi_wvalid     (h2f_axi_wvalid),
    .s_axi_wready     (h2f_axi_wready),
    .s_axi_bid        (h2f_axi_bid),
    .s_axi_bresp      (h2f_axi_bresp),
    .s_axi_bvalid     (h2f_axi_bvalid),
    .s_axi_bready     (h2f_axi_bready),
    .s_axi_arid       (h2f_axi_arid),
    .s_axi_araddr     (h2f_axi_araddr),
    .s_axi_arlen      (h2f_axi_arlen),
    .s_axi_arsize     (h2f_axi_arsize),
    .s_axi_arburst    (h2f_axi_arburst),
    .s_axi_arlock     (h2f_axi_arlock),
    .s_axi_arcache    (h2f_axi_arcache),
    .s_axi_arprot     (h2f_axi_arprot),
    .s_axi_arvalid    (h2f_axi_arvalid),
    .s_axi_arready    (h2f_axi_arready),
    .s_axi_rid        (h2f_axi_rid),
    .s_axi_rdata      (h2f_axi_rdata),
    .s_axi_rresp      (h2f_axi_rresp),
    .s_axi_rlast      (h2f_axi_rlast),
    .s_axi_rvalid     (h2f_axi_rvalid),
    .s_axi_rready     (h2f_axi_rready),

    .core_reset       (ao486_core_reset),
    .rom_loaded       (ao486_rom_loaded),
    .video_enable     (ao486_video_enable),
    .audio_enable     (ao486_audio_enable),
    .boot_mode        (ao486_boot_mode),
    .bootcfg          (ao486_bootcfg),
    .lpddr_enable     (ao486_lpddr_enable),
    .lpddr_layout_valid (ao486_lpddr_layout_valid),
    .bios_present     (ao486_bios_present),
    .vgabios_present  (ao486_vgabios_present),
    .bootblob_present (ao486_bootblob_present),
    .lpddr_base       (ao486_lpddr_base),
    .lpddr_size       (ao486_lpddr_size),
    .lowmem_offset    (ao486_lowmem_offset),
    .lowmem_size      (ao486_lowmem_size),
    .himem_offset     (ao486_himem_offset),
    .himem_size       (ao486_himem_size),
    .bios_offset      (ao486_bios_offset),
    .bios_size        (ao486_bios_size),
    .vgabios_offset   (ao486_vgabios_offset),
    .vgabios_size     (ao486_vgabios_size),
    .bootblob_offset  (ao486_bootblob_offset),
    .bootblob_size    (ao486_bootblob_size),
    .joy0_buttons     (bridge_joy0),
    .joy1_buttons     (bridge_joy1),
    .joy0_osd_buttons (bridge_joy0_raw),
    .ps2_kbd_wr       (bridge_ps2_kbd_wr),
    .ps2_kbd_wdata    (bridge_ps2_kbd_wdata),
    .ps2_kbd_full     (bridge_ps2_kbd_full),
    .ps2_mouse_wr     (bridge_ps2_mouse_wr),
    .ps2_mouse_wdata  (bridge_ps2_mouse_wdata),
    .ps2_mouse_full   (bridge_ps2_mouse_full),

    .ps2_mouse_dbg_cmd_count  (ps2_mouse_dbg_cmd_count_s2),
    .ps2_mouse_dbg_resp_count (ps2_mouse_dbg_resp_count_s2),
    .ps2_mouse_dbg_last_cmd   (ps2_mouse_dbg_last_cmd_s2),
    .ps2_mouse_dbg_clk_alive  (ps2_mouse_dbg_clk_alive_s2),
    .ps2_mouse_dbg_reset      (ps2_mouse_dbg_reset_s2),
    .ps2_mouse_dbg_sys_hb     (sys_heartbeat),

    .pll_locked       (sys_pll_locked & audio_pll_locked & ao486_pll_locked & cpu_clk_pll_locked),
    .hdmi_ready       (hdmi_ready),
    .frame_counter    (ao486_frame_counter),
    .audio_counter    (ao486_audio_counter),
    .mem_status       (ao486_mem_status),
    .mem_error_code   (ao486_mem_error_code),
    .mem_service_status (ao486_mem_service_status),
    .mem_request_count (ao486_mem_request_count),
    .mem_completion_count (ao486_mem_completion_count),
    .mem_service_error_count (ao486_mem_service_error_count),
    .lowmem_abs_base  (ao486_lowmem_abs_base),
    .himem_abs_base   (ao486_himem_abs_base),
    .bios_abs_base    (ao486_bios_abs_base),
    .vgabios_abs_base (ao486_vgabios_abs_base),
    .bootblob_abs_base (ao486_bootblob_abs_base),

    .loader_wr_toggle (loader_wr_toggle),
    .loader_rd_toggle (loader_rd_toggle),
    .loader_addr      (loader_addr),
    .loader_wdata     (loader_wdata),
    .loader_done_toggle (loader_done_toggle),
    .loader_rd_done_toggle (loader_rd_done_toggle),
    .loader_rdata     (loader_rdata),
    .emif_cal_done    (emif_reset_n),
    .loader_debug     (loader_debug),
    .bridge_req_count (bridge_dbg_req_count),
    .bridge_done_count(bridge_dbg_done_count),
    .bridge_axi_state (bridge_dbg_axi_state),
    .ao486_rst_deasserted (ao486_rst_sync[2]),
    .cpu_first_rd_seen    (cpu_first_rd_seen),
    .ddram_busy_raw       (ddram_busy),
    .cpu_rd_count         (cpu_rd_count),
    .cpu_we_count         (cpu_we_count),
    .cpu_first_rd_addr    ({7'd0, cpu_first_rd_addr}),
    .cpu_pipeline_state   ({6'd0, dbg_prefetchfifo_used, dbg_prefetch_length,
                            dbg_icacheread_do, dbg_pr_reset, dbg_tlbcode_do, dbg_tlbcoderequest_do,
                            dbg_prefetch_state, dbg_icache_state, dbg_l1_state, dbg_avalon_state}),
    .cpu_prefetch_detail  (dbg_prefetch_detail),
	    .vga_capture_debug   (dbg_vga_capture),
	    .scaler_state_debug  (dbg_scaler_state),
	    .vga_engine_debug    (dbg_vga_state_raw),
	    .fdd_debug           (dbg_fdd_state_raw),
	    .dma_debug           (dbg_dma_state_raw),
	    .dma_cur_debug       (dbg_dma_cur_raw),
	    .dma_base_debug      (dbg_dma_base_raw),
		    .dma_cfg_debug       (dbg_dma_cfg_raw),
		    .dma_trace0_debug    (dbg_dma_trace0_raw),
		    .dma_trace1_debug    (dbg_dma_trace1_raw),
		    .dma_trace2_debug    (dbg_dma_trace2_raw),
		    .dma_trace3_debug    (dbg_dma_trace3_raw),
		    .dma1_debug          (dbg_dma1_state_raw),
		    .dma1_cur_debug      (dbg_dma1_cur_raw),
		    .dma1_base_debug     (dbg_dma1_base_raw),
		    .dma1_cfg_debug      (dbg_dma1_cfg_raw),
		    .dsp_state_debug     (dbg_dsp_state_raw),
		    .dsp_dma_debug       (dbg_dsp_dma_raw),
		    .arb_wr_grant        (arb_dbg_wr_grant),
    .arb_rd_grant        (arb_dbg_rd_grant),
    .smc_debug           (smc_debug),
    .smc_dbg_clear       (smc_dbg_clear),
    .ud_decoder_debug    (dbg_ud_decoder),
    .ud_dbg_clear        (dbg_ud_clear),
    .branch_04f0_debug   (dbg_branch_to_04f0),
    .last_branch_debug   (dbg_last_branch),
    .branch_dbg_clear    (dbg_branch_clear),
    .exc_last_debug      (dbg_exc_last),
    .exc_dbg_clear       (dbg_exc_clear),
    .video_mode_req      (video_mode_bridge),
    .cpu_speed_req       (cpu_speed_req_bridge),
    .cpu_speed_req_toggle(cpu_speed_req_toggle_bridge),
    // PLL raw interface kept for bring-up diagnostics (outputs unconnected — no FSM)
    .pll_raw_addr        (),
    .pll_raw_wr_mode     (),
    .pll_raw_wr_data     (),
    .pll_raw_wr_trigger  (),
    .pll_raw_rd_trigger  (),
    .pll_stream_0        (32'd0),
    .pll_stream_1        (32'd0),
    .pll_stream_2        (32'd0),
    .pll_stream_3        (32'd0),
    .pll_dbg_wr_info     (32'd0),
    .pll_dbg_wr_data_lo  (32'd0),
    .pll_dbg_wr_data_hi  (32'd0),
    .cpu_speed_ack       (cpu_speed_ack),        // CDC'd to sys_clk
    .cpu_reconfig_busy   (cpu_reconfig_busy),    // CDC'd to sys_clk
    .cpu_pll_locked      (cpu_pll_locked_sys),   // CDC'd to sys_clk
    .cpu_clock_rate      (cpu_clock_rate_sys),   // CDC'd to sys_clk

    // Management CDC interface
    .mgmt_wr_toggle      (ide_mgmt_wr_toggle),
    .mgmt_rd_toggle      (ide_mgmt_rd_toggle),
    .mgmt_addr_out       (ide_mgmt_addr_out),
    .mgmt_wdata_out      (ide_mgmt_wdata_out),
    .mgmt_done_toggle    (ide_mgmt_done_toggle),
    .mgmt_rd_done_toggle (ide_mgmt_rd_done_toggle),
    .mgmt_rdata_in       (ide_mgmt_rdata_out),
    .fdd_request         (ao486_fdd_request),
    .ide0_request        (ao486_ide0_request),
    .ide1_request        (ao486_ide1_request),

    // OSD tile RAM and config
    .tile_wr_addr        (osd_tile_wr_addr),
    .tile_wr_data        (osd_tile_wr_data),
    .tile_wr_en          (osd_tile_wr_en),
    .osd_ctrl_out        (osd_ctrl_reg),
    .osd_cfg0_out        (osd_cfg0_reg),
    .osd_cfg1_out        (osd_cfg1_reg),
    .osd_active          (osd_active),
    .osd_cursor_row      (osd_cursor_row),
    .osd_act_select      (osd_act_select),
    .osd_act_back        (osd_act_back),
    .osd_act_scroll_down (osd_act_scroll_down),
    .osd_act_scroll_up   (osd_act_scroll_up),

    // DS2 wired controller (read-only platform registers at 0x0F0/0x0F4)
    .ds2_buttons         (ds2_buttons),
    .ds2_connected       (ds2_connected),
    .ds2_error           (ds2_error)
);

ao486_memory_frontend u_mem_frontend (
    .clk              (sys_clk),
    .reset_n          (sys_reset_n),
    .enable           (ao486_lpddr_enable),
    .layout_valid     (ao486_lpddr_layout_valid),
    .bridge_exposed   (ao486_mem_bridge_exposed),
    .bios_present     (ao486_bios_present),
    .vgabios_present  (ao486_vgabios_present),
    .bootblob_present (ao486_bootblob_present),
    .lpddr_base       (ao486_lpddr_base),
    .lpddr_size       (ao486_lpddr_size),
    .lowmem_offset    (ao486_lowmem_offset),
    .lowmem_size      (ao486_lowmem_size),
    .himem_offset     (ao486_himem_offset),
    .himem_size       (ao486_himem_size),
    .bios_offset      (ao486_bios_offset),
    .bios_size        (ao486_bios_size),
    .vgabios_offset   (ao486_vgabios_offset),
    .vgabios_size     (ao486_vgabios_size),
    .bootblob_offset  (ao486_bootblob_offset),
    .bootblob_size    (ao486_bootblob_size),
    .descriptors_ok   (ao486_mem_descriptors_ok),
    .frontend_ready   (ao486_mem_frontend_ready),
    .status_word      (ao486_mem_status),
    .error_code       (ao486_mem_error_code),
    .lowmem_abs_base  (ao486_lowmem_abs_base),
    .himem_abs_base   (ao486_himem_abs_base),
    .bios_abs_base    (ao486_bios_abs_base),
    .vgabios_abs_base (ao486_vgabios_abs_base),
    .bootblob_abs_base (ao486_bootblob_abs_base)
);

ao486_memory_service #(
    .BRIDGE_EXPOSED (1'b1)
) u_mem_service (
    .clk              (sys_clk),
    .reset_n          (sys_reset_n),
    .descriptors_ok   (ao486_mem_descriptors_ok),
    .frontend_ready   (ao486_mem_frontend_ready),
    .req_valid        (ao486_mem_req_valid),
    .req_write        (ao486_mem_req_write),
    .req_addr         (ao486_mem_req_addr),
    .req_wdata        (ao486_mem_req_wdata),
    .req_byteenable   (ao486_mem_req_byteenable),
    .resp_ready       (ao486_mem_resp_ready),
    .req_ready        (ao486_mem_req_ready),
    .resp_valid       (ao486_mem_resp_valid),
    .resp_rdata       (ao486_mem_resp_rdata),
    .resp_error       (ao486_mem_resp_error),
    .bridge_exposed   (ao486_mem_bridge_exposed),
    .service_ready    (ao486_mem_service_ready),
    .service_status   (ao486_mem_service_status),
    .request_count    (ao486_mem_request_count),
    .completion_count (ao486_mem_completion_count),
    .error_count      (ao486_mem_service_error_count)
);

// ============================================================================
// ao486 system — reset synchronizer for ao486 clock domain
// ============================================================================

always_ff @(posedge ao486_clk or posedge ninit_done) begin
    if (ninit_done)
        ao486_rst_sync <= 3'b000;
    else
        ao486_rst_sync <= {ao486_rst_sync[1:0], ao486_pll_locked & cpu_clk_pll_locked & ~ao486_core_reset & ao486_rom_loaded & ~speed_change_reset};
end
assign ao486_reset = ~ao486_rst_sync[2];

// VGA reset — now on ao486_clk (same as system), resets with system
// including speed changes (VGA re-inits during BIOS POST at new speed)
wire ao486_vga_reset = ao486_reset;

// Signal Tap heartbeat — verifies ao486_clk is running and Signal Tap is sampling
(* preserve *) reg [7:0] stp_heartbeat;
always_ff @(posedge ao486_clk or posedge ao486_reset)
    if (ao486_reset) stp_heartbeat <= 8'd0;
    else             stp_heartbeat <= stp_heartbeat + 8'd1;

// CPU pipeline debug state (ao486_clk domain, read cross-domain by HPS)
wire [2:0] dbg_avalon_state;
wire [2:0] dbg_l1_state;
wire       dbg_icache_state;
wire [1:0] dbg_prefetch_state;
wire       dbg_tlbcoderequest_do;
wire       dbg_tlbcode_do;
wire       dbg_pr_reset;
wire       dbg_icacheread_do;
wire [4:0] dbg_prefetch_length;
wire [4:0] dbg_prefetchfifo_used;
wire [31:0] dbg_prefetch_detail;
wire [31:0] dbg_ud_decoder;
wire        dbg_ud_clear;
wire [31:0] dbg_branch_to_04f0;
wire [31:0] dbg_last_branch;
wire        dbg_branch_clear;
wire [31:0] dbg_exc_last;
wire        dbg_exc_clear;
wire [31:0] smc_debug;
wire        smc_dbg_clear;
wire [31:0] dbg_fdd_state_raw;
wire [31:0] dbg_dma_state_raw;
wire [31:0] dbg_dma_cur_raw;
wire [31:0] dbg_dma_base_raw;
wire [31:0] dbg_dma_cfg_raw;
wire [31:0] dbg_dma_trace0_raw;
wire [31:0] dbg_dma_trace1_raw;
wire [31:0] dbg_dma_trace2_raw;
wire [31:0] dbg_dma_trace3_raw;
wire [31:0] dbg_dma1_state_raw;
wire [31:0] dbg_dma1_cur_raw;
wire [31:0] dbg_dma1_base_raw;
wire [31:0] dbg_dma1_cfg_raw;
wire [31:0] dbg_dsp_state_raw;
wire [31:0] dbg_dsp_dma_raw;

// DISPI SVGA signals (system.v → ao486_video_source.sv)
wire        dispi_to_scaler_enabled;
wire [10:0] dispi_to_scaler_xres;
wire [10:0] dispi_to_scaler_yres;
wire [20:0] dispi_to_scaler_stride;
wire        dispi_to_scaler_source_changed;

// CPU activity counters (ao486_clk domain, read cross-domain by HPS for diagnostics)
logic [31:0] cpu_rd_count;
logic [31:0] cpu_we_count;
logic [24:0] cpu_first_rd_addr;
logic        cpu_first_rd_seen;

always_ff @(posedge ao486_clk or posedge ao486_reset) begin
    if (ao486_reset) begin
        cpu_rd_count      <= 32'd0;
        cpu_we_count      <= 32'd0;
        cpu_first_rd_addr <= 25'd0;
        cpu_first_rd_seen <= 1'b0;
    end else begin
        if (ddram_rd) begin
            cpu_rd_count <= cpu_rd_count + 1;
            if (!cpu_first_rd_seen) begin
                cpu_first_rd_addr <= ddram_addr;
                cpu_first_rd_seen <= 1'b1;
            end
        end
        if (ddram_we)
            cpu_we_count <= cpu_we_count + 1;
    end
end

// ============================================================================
// ao486 system — DDRAM interface (directly from system.v / L2 cache)
// ============================================================================

wire        ddram_clk;
wire        ddram_busy;
wire [7:0]  ddram_burstcnt;
wire [24:0] ddram_addr;
wire [63:0] ddram_dout;
wire        ddram_dout_ready;
wire        ddram_rd;
wire [63:0] ddram_din;
wire [7:0]  ddram_be;
wire        ddram_we;

// ddram_busy, ddram_dout, ddram_dout_ready driven by ddram_axi_bridge

// ============================================================================
// ao486 system — VGA output wires
// ============================================================================

wire        ao486_vga_ce;
wire        ao486_vga_blank_n;
wire        ao486_vga_hsync;
wire        ao486_vga_vsync;
wire [7:0]  ao486_vga_r;
wire [7:0]  ao486_vga_g;
wire [7:0]  ao486_vga_b;
wire [7:0]  ao486_vga_pal_a;
wire [17:0] ao486_vga_pal_d;
wire        ao486_vga_pal_we;
wire [19:0] ao486_vga_start_addr;
wire [8:0]  ao486_vga_width;
wire [10:0] ao486_vga_height;
wire [3:0]  ao486_vga_flags;
wire [8:0]  ao486_vga_stride;
wire        ao486_vga_off;
// ============================================================================
// ao486 system — audio output wires
// ============================================================================

wire [15:0] ao486_sb_l, ao486_sb_r;
wire [15:0] ao486_opl_l, ao486_opl_r;
wire        ao486_speaker_out;
wire [4:0]  ao486_vol_l, ao486_vol_r;
wire [4:0]  ao486_vol_cd_l, ao486_vol_cd_r;
wire [4:0]  ao486_vol_midi_l, ao486_vol_midi_r;
wire [4:0]  ao486_vol_line_l, ao486_vol_line_r;
wire [1:0]  ao486_vol_spk;
wire [4:0]  ao486_vol_en;

// ============================================================================
// ao486 system — peripheral stubs
// ============================================================================

wire [2:0]  ao486_ide0_request, ao486_ide1_request;
wire        ao486_ps2_kbclk_out, ao486_ps2_kbdat_out;
wire        ao486_ps2_mouseclk_out, ao486_ps2_mousedat_out;
wire        ao486_ps2_reset_n;
wire [7:0]  ao486_syscfg;
wire        ao486_uart1_tx, ao486_uart1_rts_n, ao486_uart1_dtr_n;
wire        ao486_uart2_tx, ao486_uart2_rts_n, ao486_uart2_dtr_n;
wire        ao486_mpu_tx;
wire [15:0] ao486_mgmt_readdata;

// Management CDC interconnect (bridge ↔ ide_mgmt_cdc ↔ system.v)
wire        ide_mgmt_wr_toggle, ide_mgmt_rd_toggle;
wire [15:0] ide_mgmt_addr_out, ide_mgmt_wdata_out;
wire        ide_mgmt_done_toggle, ide_mgmt_rd_done_toggle;
wire [15:0] ide_mgmt_rdata_out;
wire [15:0] ide_mgmt_address, ide_mgmt_writedata;
wire        ide_mgmt_write, ide_mgmt_read;

wire        ps2_kbd_async_wr_full;
wire        ps2_kbd_async_rd_empty;
wire [7:0]  ps2_kbd_async_rd_data;
wire        ps2_kbd_tx_fifo_empty;
wire        ps2_kbd_tx_fifo_full;
wire [7:0]  ps2_kbd_tx_fifo_q;
wire [8:0]  ps2_kbd_host_data;
wire        ps2_kbd_dev_tx_empty;
wire        ps2_kbd_clk_in_to_core;
wire        ps2_kbd_dat_in_to_core;
wire        ps2_kbd_reset;

logic       ps2_kbd_async_rd;
logic       ps2_kbd_dev_we;
logic       ps2_kbd_dev_wait_busy;
logic       ps2_kbd_tx_fifo_wr;
logic       ps2_kbd_host_rd;
logic [7:0] ps2_kbd_tx_fifo_data;
logic [11:0] ps2_clk_div_count;  // PS/2 clock divider: 3750 counts → 12kHz at 90MHz (matches MiSTer's 12kHz)
logic       ps2_clk_kbd;
logic [1:0] ps2_kbd_resp_count;
logic [7:0] ps2_kbd_resp0;
logic [7:0] ps2_kbd_resp1;
logic [7:0] ps2_kbd_resp2;
logic       ps2_kbd_scan_enabled;
logic       ps2_kbd_led_cmd_pending;
logic       ps2_kbd_scanset_cmd_pending;
logic       ps2_kbd_typematic_cmd_pending;

// PS/2 Mouse device signals (mirrors keyboard pattern)
wire        ps2_mouse_async_wr_full;
wire        ps2_mouse_async_rd_empty;
wire [7:0]  ps2_mouse_async_rd_data;
wire        ps2_mouse_tx_fifo_empty;
wire        ps2_mouse_tx_fifo_full;
wire [7:0]  ps2_mouse_tx_fifo_q;
wire [8:0]  ps2_mouse_host_data;
wire        ps2_mouse_dev_tx_empty;
wire        ps2_mouse_clk_in_to_core;
wire        ps2_mouse_dat_in_to_core;
wire        ps2_mouse_reset;

logic       ps2_mouse_async_rd;
logic       ps2_mouse_dev_we;
logic       ps2_mouse_dev_wait_busy;
logic       ps2_mouse_tx_fifo_wr;
logic       ps2_mouse_host_rd;
logic [7:0] ps2_mouse_tx_fifo_data;
logic       ps2_clk_mouse;
logic [2:0] ps2_mouse_resp_count;
logic [7:0] ps2_mouse_resp0;
logic [7:0] ps2_mouse_resp1;
logic [7:0] ps2_mouse_resp2;
logic [7:0] ps2_mouse_resp3;
logic       ps2_mouse_stream_enabled;
logic       ps2_mouse_sample_rate_pending;
logic       ps2_mouse_resolution_pending;
logic       ps2_mouse_wrap_pending;

// PS/2 mouse debug counters (ao486_clk domain, readable via HPS bridge at 0x058)
logic [7:0] ps2_mouse_dbg_cmd_count;   // Commands received from host
logic [7:0] ps2_mouse_dbg_resp_count;  // Response bytes fed to ps2_device
logic [7:0] ps2_mouse_dbg_last_cmd;    // Last command byte received
logic [7:0] ps2_mouse_dbg_clk_alive;   // Increments on ps2_clk divider rollover (liveness)

// Synchronized copies in sys_clk domain for HPS bridge reads
(* preserve *) logic [7:0] ps2_mouse_dbg_cmd_count_s1, ps2_mouse_dbg_cmd_count_s2;
(* preserve *) logic [7:0] ps2_mouse_dbg_resp_count_s1, ps2_mouse_dbg_resp_count_s2;
(* preserve *) logic [7:0] ps2_mouse_dbg_last_cmd_s1, ps2_mouse_dbg_last_cmd_s2;
(* preserve *) logic [7:0] ps2_mouse_dbg_clk_alive_s1, ps2_mouse_dbg_clk_alive_s2;
(* preserve *) logic       ps2_mouse_dbg_reset_s1, ps2_mouse_dbg_reset_s2;

// sys_clk heartbeat — proves bridge read path works (no CDC)
(* preserve *) logic [7:0] sys_heartbeat;

always_ff @(posedge sys_clk) begin
    ps2_mouse_dbg_cmd_count_s1  <= ps2_mouse_dbg_cmd_count;
    ps2_mouse_dbg_cmd_count_s2  <= ps2_mouse_dbg_cmd_count_s1;
    ps2_mouse_dbg_resp_count_s1 <= ps2_mouse_dbg_resp_count;
    ps2_mouse_dbg_resp_count_s2 <= ps2_mouse_dbg_resp_count_s1;
    ps2_mouse_dbg_last_cmd_s1   <= ps2_mouse_dbg_last_cmd;
    ps2_mouse_dbg_last_cmd_s2   <= ps2_mouse_dbg_last_cmd_s1;
    ps2_mouse_dbg_clk_alive_s1  <= ps2_mouse_dbg_clk_alive;
    ps2_mouse_dbg_clk_alive_s2  <= ps2_mouse_dbg_clk_alive_s1;
    ps2_mouse_dbg_reset_s1      <= ps2_mouse_reset;
    ps2_mouse_dbg_reset_s2      <= ps2_mouse_dbg_reset_s1;
    sys_heartbeat                <= sys_heartbeat + 8'd1;
end

// ============================================================================
// Management CDC — crosses sys_clk → ao486_clk for the system.v mgmt bus
// ============================================================================

ide_mgmt_cdc u_ide_mgmt_cdc (
    .ao486_clk          (ao486_clk),
    .ao486_rst          (ao486_reset),

    // From HPS bridge (sys_clk domain)
    .mgmt_wr_toggle     (ide_mgmt_wr_toggle),
    .mgmt_rd_toggle     (ide_mgmt_rd_toggle),
    .mgmt_addr_in       (ide_mgmt_addr_out),
    .mgmt_wdata_in      (ide_mgmt_wdata_out),

    // Back to HPS bridge (synced in bridge)
    .mgmt_done_toggle   (ide_mgmt_done_toggle),
    .mgmt_rd_done_toggle(ide_mgmt_rd_done_toggle),
    .mgmt_rdata_out     (ide_mgmt_rdata_out),

    // To/from system.v management bus (ao486_clk domain)
    .mgmt_address       (ide_mgmt_address),
    .mgmt_write         (ide_mgmt_write),
    .mgmt_writedata     (ide_mgmt_writedata),
    .mgmt_read          (ide_mgmt_read),
    .mgmt_readdata      (ao486_mgmt_readdata)
);

assign bridge_ps2_kbd_full = ps2_kbd_async_wr_full;
assign ps2_kbd_reset = ao486_reset || !ao486_ps2_reset_n;

afifo #(
    .LGFIFO(5),
    .WIDTH(8),
    .OPT_REGISTER_READS(1'b0)
) u_ps2_kbd_async_fifo (
    .i_wclk       (sys_clk),
    .i_wr_reset_n (sys_reset_n && !h2f_reset_reset),
    .i_wr         (bridge_ps2_kbd_wr),
    .i_wr_data    (bridge_ps2_kbd_wdata),
    .o_wr_full    (ps2_kbd_async_wr_full),
    .i_rclk       (ao486_clk),
    .i_rd_reset_n (!ps2_kbd_reset),
    .i_rd         (ps2_kbd_async_rd),
    .o_rd_data    (ps2_kbd_async_rd_data),
    .o_rd_empty   (ps2_kbd_async_rd_empty)
);

simple_fifo #(
    .width (8),
    .widthu(5)
) u_ps2_kbd_tx_fifo (
    .clk   (ao486_clk),
    .rst_n (!ps2_kbd_reset),
    .sclr  (1'b0),
    .rdreq (ps2_kbd_dev_we),
    .wrreq (ps2_kbd_tx_fifo_wr),
    .data  (ps2_kbd_tx_fifo_data),
    .empty (ps2_kbd_tx_fifo_empty),
    .full  (ps2_kbd_tx_fifo_full),
    .q     (ps2_kbd_tx_fifo_q),
    .usedw ()
);

ps2_device u_ps2_kbd_device (
    .clk_sys     (ao486_clk),
    .reset_n     (!ps2_kbd_reset),
    .wdata       (ps2_kbd_tx_fifo_q),
    .we          (ps2_kbd_dev_we),
    .ps2_clk     (ps2_clk_kbd),
    .ps2_clk_out (ps2_kbd_clk_in_to_core),
    .ps2_dat_out (ps2_kbd_dat_in_to_core),
    .tx_empty    (ps2_kbd_dev_tx_empty),
    .ps2_clk_in  (ao486_ps2_kbclk_out),
    .ps2_dat_in  (ao486_ps2_kbdat_out),
    .rdata       (ps2_kbd_host_data),
    .rd          (ps2_kbd_host_rd)
);

always_ff @(posedge ao486_clk or posedge ps2_kbd_reset) begin
    if (ps2_kbd_reset) begin
        ps2_kbd_async_rd            <= 1'b0;
        ps2_kbd_dev_we              <= 1'b0;
        ps2_kbd_dev_wait_busy       <= 1'b0;
        ps2_kbd_tx_fifo_wr          <= 1'b0;
        ps2_kbd_host_rd             <= 1'b0;
        ps2_kbd_tx_fifo_data        <= 8'd0;
        ps2_clk_div_count           <= 12'd0;
        ps2_clk_kbd                 <= 1'b0;
        ps2_kbd_resp_count          <= 2'd0;
        ps2_kbd_resp0               <= 8'd0;
        ps2_kbd_resp1               <= 8'd0;
        ps2_kbd_resp2               <= 8'd0;
        ps2_kbd_scan_enabled        <= 1'b1;
        ps2_kbd_led_cmd_pending     <= 1'b0;
        ps2_kbd_scanset_cmd_pending <= 1'b0;
        ps2_kbd_typematic_cmd_pending <= 1'b0;
    end else begin
        ps2_kbd_async_rd   <= 1'b0;
        ps2_kbd_dev_we     <= 1'b0;
        ps2_kbd_tx_fifo_wr <= 1'b0;
        ps2_kbd_host_rd    <= 1'b0;

        if (ps2_clk_div_count == 12'd3749) begin
            ps2_clk_div_count <= 12'd0;
            ps2_clk_kbd <= !ps2_clk_kbd;
        end else begin
            ps2_clk_div_count <= ps2_clk_div_count + 12'd1;
        end

        if (ps2_kbd_host_data[8]) begin
            ps2_kbd_host_rd <= 1'b1;

            if (ps2_kbd_led_cmd_pending) begin
                ps2_kbd_led_cmd_pending <= 1'b0;
                ps2_kbd_resp_count <= 2'd1;
                ps2_kbd_resp0 <= 8'hFA;
            end else if (ps2_kbd_scanset_cmd_pending) begin
                ps2_kbd_scanset_cmd_pending <= 1'b0;
                if (ps2_kbd_host_data[7:0] == 8'h00) begin
                    ps2_kbd_resp_count <= 2'd2;
                    ps2_kbd_resp0 <= 8'hFA;
                    ps2_kbd_resp1 <= 8'h02;
                end else begin
                    ps2_kbd_resp_count <= 2'd1;
                    ps2_kbd_resp0 <= 8'hFA;
                end
            end else if (ps2_kbd_typematic_cmd_pending) begin
                ps2_kbd_typematic_cmd_pending <= 1'b0;
                ps2_kbd_resp_count <= 2'd1;
                ps2_kbd_resp0 <= 8'hFA;
            end else begin
                case (ps2_kbd_host_data[7:0])
                    8'hED: begin
                        ps2_kbd_led_cmd_pending <= 1'b1;
                        ps2_kbd_resp_count <= 2'd1;
                        ps2_kbd_resp0 <= 8'hFA;
                    end
                    8'hEE: begin
                        ps2_kbd_resp_count <= 2'd1;
                        ps2_kbd_resp0 <= 8'hEE;
                    end
                    8'hF0: begin
                        ps2_kbd_scanset_cmd_pending <= 1'b1;
                        ps2_kbd_resp_count <= 2'd1;
                        ps2_kbd_resp0 <= 8'hFA;
                    end
                    8'hF2: begin
                        ps2_kbd_resp_count <= 2'd3;
                        ps2_kbd_resp0 <= 8'hFA;
                        ps2_kbd_resp1 <= 8'hAB;
                        ps2_kbd_resp2 <= 8'h83;
                    end
                    8'hF3: begin
                        ps2_kbd_typematic_cmd_pending <= 1'b1;
                        ps2_kbd_resp_count <= 2'd1;
                        ps2_kbd_resp0 <= 8'hFA;
                    end
                    8'hF4: begin
                        ps2_kbd_scan_enabled <= 1'b1;
                        ps2_kbd_resp_count <= 2'd1;
                        ps2_kbd_resp0 <= 8'hFA;
                    end
                    8'hF5: begin
                        ps2_kbd_scan_enabled <= 1'b0;
                        ps2_kbd_resp_count <= 2'd1;
                        ps2_kbd_resp0 <= 8'hFA;
                    end
                    8'hFF: begin
                        ps2_kbd_scan_enabled <= 1'b1;
                        ps2_kbd_led_cmd_pending <= 1'b0;
                        ps2_kbd_scanset_cmd_pending <= 1'b0;
                        ps2_kbd_typematic_cmd_pending <= 1'b0;
                        ps2_kbd_resp_count <= 2'd2;
                        ps2_kbd_resp0 <= 8'hFA;
                        ps2_kbd_resp1 <= 8'hAA;
                    end
                    default: begin
                        ps2_kbd_resp_count <= 2'd1;
                        ps2_kbd_resp0 <= 8'hFA;
                    end
                endcase
            end
        end else if (ps2_kbd_dev_wait_busy) begin
            if (!ps2_kbd_dev_tx_empty)
                ps2_kbd_dev_wait_busy <= 1'b0;
        end else if (ps2_kbd_resp_count != 2'd0 && !ps2_kbd_tx_fifo_full) begin
            ps2_kbd_tx_fifo_wr   <= 1'b1;
            ps2_kbd_tx_fifo_data <= ps2_kbd_resp0;
            ps2_kbd_resp0        <= ps2_kbd_resp1;
            ps2_kbd_resp1        <= ps2_kbd_resp2;
            ps2_kbd_resp2        <= 8'd0;
            ps2_kbd_resp_count   <= ps2_kbd_resp_count - 2'd1;
        end else if (ps2_kbd_dev_tx_empty && !ps2_kbd_tx_fifo_empty) begin
            ps2_kbd_dev_we       <= 1'b1;
            ps2_kbd_dev_wait_busy <= 1'b1;
        end else if (!ps2_kbd_async_rd_empty && !ps2_kbd_tx_fifo_full && ps2_kbd_scan_enabled && !ps2_kbd_async_rd) begin
            ps2_kbd_async_rd   <= 1'b1;
            ps2_kbd_tx_fifo_wr <= 1'b1;
            ps2_kbd_tx_fifo_data <= ps2_kbd_async_rd_data;
        end
    end
end

// ============================================================================
// PS/2 Mouse device — mirrors keyboard pattern with mouse protocol handler
// ============================================================================

assign bridge_ps2_mouse_full = ps2_mouse_async_wr_full;
assign ps2_mouse_reset = ao486_reset || !ao486_ps2_reset_n;

afifo #(
    .LGFIFO(5),
    .WIDTH(8),
    .OPT_REGISTER_READS(1'b0)
) u_ps2_mouse_async_fifo (
    .i_wclk       (sys_clk),
    .i_wr_reset_n (sys_reset_n && !h2f_reset_reset),
    .i_wr         (bridge_ps2_mouse_wr),
    .i_wr_data    (bridge_ps2_mouse_wdata),
    .o_wr_full    (ps2_mouse_async_wr_full),
    .i_rclk       (ao486_clk),
    .i_rd_reset_n (!ps2_mouse_reset),
    .i_rd         (ps2_mouse_async_rd),
    .o_rd_data    (ps2_mouse_async_rd_data),
    .o_rd_empty   (ps2_mouse_async_rd_empty)
);

simple_fifo #(
    .width (8),
    .widthu(5)
) u_ps2_mouse_tx_fifo (
    .clk   (ao486_clk),
    .rst_n (!ps2_mouse_reset),
    .sclr  (1'b0),
    .rdreq (ps2_mouse_dev_we),
    .wrreq (ps2_mouse_tx_fifo_wr),
    .data  (ps2_mouse_tx_fifo_data),
    .empty (ps2_mouse_tx_fifo_empty),
    .full  (ps2_mouse_tx_fifo_full),
    .q     (ps2_mouse_tx_fifo_q),
    .usedw ()
);

ps2_device u_ps2_mouse_device (
    .clk_sys     (ao486_clk),
    .reset_n     (!ps2_mouse_reset),
    .wdata       (ps2_mouse_tx_fifo_q),
    .we          (ps2_mouse_dev_we),
    .ps2_clk     (ps2_clk_mouse),
    .ps2_clk_out (ps2_mouse_clk_in_to_core),
    .ps2_dat_out (ps2_mouse_dat_in_to_core),
    .tx_empty    (ps2_mouse_dev_tx_empty),
    .ps2_clk_in  (ao486_ps2_mouseclk_out),
    .ps2_dat_in  (ao486_ps2_mousedat_out),
    .rdata       (ps2_mouse_host_data),
    .rd          (ps2_mouse_host_rd)
);

// Mouse protocol state machine — handles PS/2 mouse commands from the 8042
// controller (ps2.v) and responds with standard acknowledgements.
// Movement data can be injected from HPS via the async FIFO.
always_ff @(posedge ao486_clk or posedge ps2_mouse_reset) begin
    if (ps2_mouse_reset) begin
        ps2_mouse_async_rd              <= 1'b0;
        ps2_mouse_dev_we                <= 1'b0;
        ps2_mouse_dev_wait_busy         <= 1'b0;
        ps2_mouse_tx_fifo_wr            <= 1'b0;
        ps2_mouse_host_rd               <= 1'b0;
        ps2_mouse_tx_fifo_data          <= 8'd0;
        ps2_clk_mouse                   <= 1'b0;
        ps2_mouse_resp_count            <= 3'd0;
        ps2_mouse_resp0                 <= 8'd0;
        ps2_mouse_resp1                 <= 8'd0;
        ps2_mouse_resp2                 <= 8'd0;
        ps2_mouse_resp3                 <= 8'd0;
        ps2_mouse_stream_enabled        <= 1'b0;
        ps2_mouse_sample_rate_pending   <= 1'b0;
        ps2_mouse_resolution_pending    <= 1'b0;
        ps2_mouse_wrap_pending          <= 1'b0;
        ps2_mouse_dbg_cmd_count         <= 8'd0;
        ps2_mouse_dbg_resp_count        <= 8'd0;
        ps2_mouse_dbg_last_cmd          <= 8'd0;
        ps2_mouse_dbg_clk_alive         <= 8'd0;
    end else begin
        ps2_mouse_async_rd   <= 1'b0;
        ps2_mouse_dev_we     <= 1'b0;
        ps2_mouse_tx_fifo_wr <= 1'b0;
        ps2_mouse_host_rd    <= 1'b0;

        // Mouse PS/2 clock: toggle in sync with keyboard's divider.
        // ps2_clk_div_count is incremented by the keyboard block; we just
        // sample the terminal count to get the same ~12kHz rate (MiSTer-compatible).
        if (ps2_clk_div_count == 12'd3749) begin
            ps2_clk_mouse <= !ps2_clk_mouse;
            ps2_mouse_dbg_clk_alive <= ps2_mouse_dbg_clk_alive + 8'd1;
        end

        // --- Command reception from host (ps2.v via ps2_device rdata) ---
        if (ps2_mouse_host_data[8]) begin
            ps2_mouse_host_rd <= 1'b1;
            ps2_mouse_dbg_cmd_count <= ps2_mouse_dbg_cmd_count + 8'd1;
            ps2_mouse_dbg_last_cmd  <= ps2_mouse_host_data[7:0];

            if (ps2_mouse_sample_rate_pending) begin
                ps2_mouse_sample_rate_pending <= 1'b0;
                ps2_mouse_resp_count <= 3'd1;
                ps2_mouse_resp0 <= 8'hFA;
            end else if (ps2_mouse_resolution_pending) begin
                ps2_mouse_resolution_pending <= 1'b0;
                ps2_mouse_resp_count <= 3'd1;
                ps2_mouse_resp0 <= 8'hFA;
            end else if (ps2_mouse_wrap_pending) begin
                if (ps2_mouse_host_data[7:0] == 8'hFF) begin
                    ps2_mouse_wrap_pending <= 1'b0;
                    ps2_mouse_stream_enabled <= 1'b0;
                    ps2_mouse_resp_count <= 3'd3;
                    ps2_mouse_resp0 <= 8'hFA;
                    ps2_mouse_resp1 <= 8'hAA;
                    ps2_mouse_resp2 <= 8'h00;
                end else if (ps2_mouse_host_data[7:0] == 8'hEC) begin
                    ps2_mouse_wrap_pending <= 1'b0;
                    ps2_mouse_resp_count <= 3'd1;
                    ps2_mouse_resp0 <= 8'hFA;
                end else begin
                    ps2_mouse_resp_count <= 3'd1;
                    ps2_mouse_resp0 <= ps2_mouse_host_data[7:0];
                end
            end else begin
                case (ps2_mouse_host_data[7:0])
                    8'hFF: begin  // Reset
                        ps2_mouse_stream_enabled <= 1'b0;
                        ps2_mouse_sample_rate_pending <= 1'b0;
                        ps2_mouse_resolution_pending <= 1'b0;
                        ps2_mouse_wrap_pending <= 1'b0;
                        ps2_mouse_resp_count <= 3'd3;
                        ps2_mouse_resp0 <= 8'hFA;  // ACK
                        ps2_mouse_resp1 <= 8'hAA;  // Self-test passed
                        ps2_mouse_resp2 <= 8'h00;  // Mouse ID (standard PS/2)
                    end
                    8'hF6: begin  // Set Defaults
                        ps2_mouse_stream_enabled <= 1'b0;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hF5: begin  // Disable Data Reporting
                        ps2_mouse_stream_enabled <= 1'b0;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hF4: begin  // Enable Data Reporting
                        ps2_mouse_stream_enabled <= 1'b1;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hF3: begin  // Set Sample Rate (next byte is rate)
                        ps2_mouse_sample_rate_pending <= 1'b1;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hF2: begin  // Get Device ID
                        ps2_mouse_resp_count <= 3'd2;
                        ps2_mouse_resp0 <= 8'hFA;
                        ps2_mouse_resp1 <= 8'h00;
                    end
                    8'hF0: begin  // Set Remote Mode
                        ps2_mouse_stream_enabled <= 1'b0;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hEE: begin  // Set Wrap Mode
                        ps2_mouse_wrap_pending <= 1'b1;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hEC: begin  // Reset Wrap Mode
                        ps2_mouse_wrap_pending <= 1'b0;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hEB: begin  // Read Data (ACK + 3-byte movement packet)
                        ps2_mouse_resp_count <= 3'd4;
                        ps2_mouse_resp0 <= 8'hFA;
                        ps2_mouse_resp1 <= 8'h08;  // status: bit3=1 (always set), no buttons
                        ps2_mouse_resp2 <= 8'h00;  // dx=0
                        ps2_mouse_resp3 <= 8'h00;  // dy=0
                    end
                    8'hE9: begin  // Status Request (ACK + 3 status bytes)
                        ps2_mouse_resp_count <= 3'd4;
                        ps2_mouse_resp0 <= 8'hFA;
                        ps2_mouse_resp1 <= {5'b00_0_00, ps2_mouse_stream_enabled, 2'b00};
                        ps2_mouse_resp2 <= 8'h02;  // resolution (2 = 4 counts/mm)
                        ps2_mouse_resp3 <= 8'h64;  // sample rate (100)
                    end
                    8'hE8: begin  // Set Resolution (next byte is resolution)
                        ps2_mouse_resolution_pending <= 1'b1;
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hE7: begin  // Set Scaling 2:1
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    8'hE6: begin  // Set Scaling 1:1
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                    default: begin
                        ps2_mouse_resp_count <= 3'd1;
                        ps2_mouse_resp0 <= 8'hFA;
                    end
                endcase
            end
        end else if (ps2_mouse_dev_wait_busy) begin
            if (!ps2_mouse_dev_tx_empty)
                ps2_mouse_dev_wait_busy <= 1'b0;
        end else if (ps2_mouse_resp_count != 3'd0 && !ps2_mouse_tx_fifo_full) begin
            // Shift out response bytes
            ps2_mouse_tx_fifo_wr   <= 1'b1;
            ps2_mouse_tx_fifo_data <= ps2_mouse_resp0;
            ps2_mouse_resp0        <= ps2_mouse_resp1;
            ps2_mouse_resp1        <= ps2_mouse_resp2;
            ps2_mouse_resp2        <= ps2_mouse_resp3;
            ps2_mouse_resp3        <= 8'd0;
            ps2_mouse_resp_count   <= ps2_mouse_resp_count - 3'd1;
        end else if (ps2_mouse_dev_tx_empty && !ps2_mouse_tx_fifo_empty) begin
            ps2_mouse_dev_we            <= 1'b1;
            ps2_mouse_dev_wait_busy     <= 1'b1;
            ps2_mouse_dbg_resp_count    <= ps2_mouse_dbg_resp_count + 8'd1;
        end else if (!ps2_mouse_async_rd_empty && !ps2_mouse_tx_fifo_full && ps2_mouse_stream_enabled && !ps2_mouse_async_rd) begin
            // Inject HPS mouse movement data when stream mode is enabled
            ps2_mouse_async_rd   <= 1'b1;
            ps2_mouse_tx_fifo_wr <= 1'b1;
            ps2_mouse_tx_fifo_data <= ps2_mouse_async_rd_data;
        end
    end
end

// ============================================================================
// ao486 system instantiation
// ============================================================================

// CDC: CLOCK2_50 → ao486_clk for clock_rate and cache policy
// These only change during speed_change_reset (ao486 in reset), so
// a single register stage provides metastability margin.
(* preserve *) reg [27:0] clock_rate_ao486 = 28'd90_000_000;
(* preserve *) reg        l1_disable_ao486 = 1'b0;
(* preserve *) reg        l2_disable_ao486 = 1'b0;
always_ff @(posedge ao486_clk) begin
    clock_rate_ao486 <= cur_clock_rate_50;
    l1_disable_ao486 <= cur_l1_disable;
    l2_disable_ao486 <= cur_l2_disable;
end

system ao486_sys (
    .reset              (ao486_reset),
    .clk_sys            (ao486_clk),
    .clock_rate         (clock_rate_ao486),

    .l1_disable         (l1_disable_ao486),
    .l2_disable         (l2_disable_ao486),

    // Disk requests (directly stubbed from HPS side for now)
    .fdd_request        (ao486_fdd_request),
    .ide0_request       (ao486_ide0_request),
    .ide1_request       (ao486_ide1_request),
    .floppy_wp          (2'b00),

    // Joystick — stubbed
    // Joystick — DS2 wired controller routed in via the platform DS2 port.
    // Mode 0 = 2-button standard PC gameport (IBM PC/XT/AT joystick),
    // timed=0 = IBM time-formula measurement (most compatible with DOS games).
    // Only P1 is active; P2 disabled (one DS2 port on the hardware).
    .joystick_dis       (ao486_joy_dis),
    .joystick_dig_1     (ao486_joy1_dig),
    .joystick_dig_2     (14'd0),
    .joystick_ana_1     (16'h0000),
    .joystick_ana_2     (16'h0000),
    .joystick_mode      (2'b00),
    .joystick_timed     (2'b00),

    // Management interface — driven by ide_mgmt_cdc (HPS → ao486_clk)
    .mgmt_address       (ide_mgmt_address),
    .mgmt_read          (ide_mgmt_read),
    .mgmt_readdata      (ao486_mgmt_readdata),
    .mgmt_write         (ide_mgmt_write),
    .mgmt_writedata     (ide_mgmt_writedata),

    // PS/2 keyboard + mouse (driven by ps2_device emulators)
    .ps2_kbclk_in       (ps2_kbd_clk_in_to_core),
    .ps2_kbdat_in       (ps2_kbd_dat_in_to_core),
    .ps2_kbclk_out      (ao486_ps2_kbclk_out),
    .ps2_kbdat_out      (ao486_ps2_kbdat_out),
    .ps2_mouseclk_in    (ps2_mouse_clk_in_to_core),
    .ps2_mousedat_in    (ps2_mouse_dat_in_to_core),
    .ps2_mouseclk_out   (ao486_ps2_mouseclk_out),
    .ps2_mousedat_out   (ao486_ps2_mousedat_out),
    .ps2_reset_n        (ao486_ps2_reset_n),

    // Boot config
    .bootcfg            (ao486_bootcfg),
    .uma_ram            (1'b0),
    .syscfg             (ao486_syscfg),

    // UART1 — stubbed
    .clk_uart1          (ao486_clk_uart1),
    .uart1_rx           (1'b1),
    .uart1_tx           (ao486_uart1_tx),
    .uart1_cts_n        (1'b0),
    .uart1_dcd_n        (1'b1),
    .uart1_dsr_n        (1'b1),
    .uart1_rts_n        (ao486_uart1_rts_n),
    .uart1_dtr_n        (ao486_uart1_dtr_n),

    // UART2 — stubbed
    .clk_uart2          (ao486_clk_uart2),
    .uart2_rx           (1'b1),
    .uart2_tx           (ao486_uart2_tx),
    .uart2_cts_n        (1'b0),
    .uart2_dcd_n        (1'b1),
    .uart2_dsr_n        (1'b1),
    .uart2_rts_n        (ao486_uart2_rts_n),
    .uart2_dtr_n        (ao486_uart2_dtr_n),

    // MPU/MIDI — stubbed
    .clk_mpu            (ao486_clk_mpu),
    .mpu_rx             (1'b1),
    .mpu_tx             (ao486_mpu_tx),

    // Sound
    .clk_audio          (audio_mclk),
    .sample_sb_l        (ao486_sb_l),
    .sample_sb_r        (ao486_sb_r),
    .sample_opl_l       (ao486_opl_l),
    .sample_opl_r       (ao486_opl_r),
    .sound_fm_mode      (1'b1),         // OPL3 mode
    .sound_cms_en       (1'b0),
    .speaker_out        (ao486_speaker_out),
    .vol_l              (ao486_vol_l),
    .vol_r              (ao486_vol_r),
    .vol_cd_l           (ao486_vol_cd_l),
    .vol_cd_r           (ao486_vol_cd_r),
    .vol_midi_l         (ao486_vol_midi_l),
    .vol_midi_r         (ao486_vol_midi_r),
    .vol_line_l         (ao486_vol_line_l),
    .vol_line_r         (ao486_vol_line_r),
    .vol_spk            (ao486_vol_spk),
    .vol_en             (ao486_vol_en),

    // VGA
    .clk_vga            (ao486_clk),           // same as clk_sys — no cross-clock issue
    .clock_rate_vga     (clock_rate_ao486),    // matches actual system clock
    .video_ce           (ao486_vga_ce),
    .video_blank_n      (ao486_vga_blank_n),
    .video_hsync        (ao486_vga_hsync),
    .video_vsync        (ao486_vga_vsync),
    .video_r            (ao486_vga_r),
    .video_g            (ao486_vga_g),
    .video_b            (ao486_vga_b),
    .video_f60          (1'b1),
    .video_pal_a        (ao486_vga_pal_a),
    .video_pal_d        (ao486_vga_pal_d),
    .video_pal_we       (ao486_vga_pal_we),
    .video_start_addr   (ao486_vga_start_addr),
    .video_width        (ao486_vga_width),
    .video_height       (ao486_vga_height),
    .video_flags        (ao486_vga_flags),
    .video_stride       (ao486_vga_stride),
    .video_off          (ao486_vga_off),
    .video_fb_en        (1'b0),
    .video_lores        (1'b1),
    .video_border       (1'b0),

    .dbg_vga_state      (dbg_vga_state_raw),
    .dbg_fdd_state      (dbg_fdd_state_raw),
    .dbg_dma_state      (dbg_dma_state_raw),
    .dbg_dma_cur        (dbg_dma_cur_raw),
    .dbg_dma_base       (dbg_dma_base_raw),
    .dbg_dma_cfg        (dbg_dma_cfg_raw),
    .dbg_dma_trace0     (dbg_dma_trace0_raw),
    .dbg_dma_trace1     (dbg_dma_trace1_raw),
    .dbg_dma_trace2     (dbg_dma_trace2_raw),
    .dbg_dma_trace3     (dbg_dma_trace3_raw),
    .dbg_dma1_state     (dbg_dma1_state_raw),
    .dbg_dma1_cur       (dbg_dma1_cur_raw),
    .dbg_dma1_base      (dbg_dma1_base_raw),
    .dbg_dma1_cfg       (dbg_dma1_cfg_raw),
    .dbg_dsp_state      (dbg_dsp_state_raw),
    .dbg_dsp_dma        (dbg_dsp_dma_raw),

    // DISPI SVGA outputs
    .dispi_out_enabled        (dispi_to_scaler_enabled),
    .dispi_out_xres           (dispi_to_scaler_xres),
    .dispi_out_yres           (dispi_to_scaler_yres),
    .dispi_out_stride         (dispi_to_scaler_stride),
    .dispi_out_source_changed (dispi_to_scaler_source_changed),

    // DDRAM — memory interface (stubbed, bridge TBD)
    .DDRAM_CLK          (ddram_clk),
    .DDRAM_BUSY         (ddram_busy),
    .DDRAM_BURSTCNT     (ddram_burstcnt),
    .DDRAM_ADDR         (ddram_addr),
    .DDRAM_DOUT         (ddram_dout),
    .DDRAM_DOUT_READY   (ddram_dout_ready),
    .DDRAM_RD           (ddram_rd),
    .DDRAM_DIN          (ddram_din),
    .DDRAM_BE           (ddram_be),
    .DDRAM_WE           (ddram_we),

    .dbg_avalon_state       (dbg_avalon_state),
    .dbg_l1_state           (dbg_l1_state),
    .dbg_icache_state       (dbg_icache_state),
    .dbg_prefetch_state     (dbg_prefetch_state),
    .dbg_tlbcoderequest_do  (dbg_tlbcoderequest_do),
    .dbg_tlbcode_do         (dbg_tlbcode_do),
    .dbg_pr_reset           (dbg_pr_reset),
    .dbg_icacheread_do      (dbg_icacheread_do),
    .dbg_prefetch_length    (dbg_prefetch_length),
    .dbg_prefetchfifo_used  (dbg_prefetchfifo_used),
    .dbg_prefetch_detail    (dbg_prefetch_detail),
    .dbg_ud_decoder         (dbg_ud_decoder),
    .dbg_ud_clear           (dbg_ud_clear),
    .dbg_branch_to_04f0     (dbg_branch_to_04f0),
    .dbg_last_branch        (dbg_last_branch),
    .dbg_branch_clear       (dbg_branch_clear),
    .dbg_exc_last           (dbg_exc_last),
    .dbg_exc_clear          (dbg_exc_clear),
    .smc_dbg_clear          (smc_dbg_clear),
    .smc_debug              (smc_debug)
);

// ============================================================================
// Stubbed video path
// ============================================================================

wire       vid_hsync;
wire       vid_vsync;
wire       vid_de;
wire       frame_start;
wire [11:0] vid_x;
wire [11:0] vid_y;

// ---- Output mode LUT ----
// Selects timing and scaling constants for video_timing + video_backend.
// Video output mode from HPS bridge register
wire [1:0] video_mode_bridge;

// Dedicated reset synchronizer for CLOCK2_50 domain.
// sys_pll_locked is used as the reset source — asserts asynchronously,
// deasserts synchronously in the CLOCK2_50 domain.
reg [1:0] clk50_rst_sync = 2'b00;
wire      clk50_reset_n = clk50_rst_sync[1];
always_ff @(posedge CLOCK2_50 or negedge sys_pll_locked) begin
    if (!sys_pll_locked)
        clk50_rst_sync <= 2'b00;
    else
        clk50_rst_sync <= {clk50_rst_sync[0], 1'b1};
end

// ---- Mode switch sequencer (runs on stable CLOCK2_50, not muxed sys_clk) ----
// Fixes per Codex:
//   1. FSM runs on CLOCK2_50, not the clock it's switching
//   2. Edge detection compares against applied mode (output_mode), not prev-sample
//   3. Mode config LUT loads BEFORE the reload pulse fires (separate cycle)
//
// Sequence: IDLE → APPLY_CFG → SWITCH_CLK → SETTLE → RELOAD → DONE → IDLE

localparam MSW_IDLE       = 3'd0;
localparam MSW_APPLY_CFG  = 3'd1;  // load mode LUT with new output_mode
localparam MSW_SWITCH_CLK = 3'd2;  // switch clock mux
localparam MSW_SETTLE     = 3'd3;  // wait for clock to stabilize
localparam MSW_RELOAD     = 3'd4;  // pulse mode_changed to video_timing
localparam MSW_DONE       = 3'd5;

reg [2:0]  msw_state = MSW_IDLE;
reg [7:0]  msw_settle_cnt = 8'd0;
reg [1:0]  output_mode = 2'd1;       // applied mode (drives LUT + clock mux)
reg        vid_clk_sel_r = 1'b0;     // 0=1080p, 1=720p
// mode_switch_req: CDC'd pulse from CLOCK2_50 → vid_clk for video_timing reload
reg        msw_reload_50 = 1'b0;     // toggle in CLOCK2_50 domain
reg [1:0]  msw_reload_sync = 2'b0;   // sync to vid_clk
reg        msw_reload_prev = 1'b0;

assign vid_clk_sel = vid_clk_sel_r;

// CDC: reload toggle from CLOCK2_50 → vid_clk
always_ff @(posedge vid_clk or negedge vid_reset_n) begin
    if (!vid_reset_n) begin
        msw_reload_sync <= 2'b0;
        msw_reload_prev <= 1'b0;
    end else begin
        msw_reload_sync <= {msw_reload_sync[0], msw_reload_50};
        msw_reload_prev <= msw_reload_sync[1];
    end
end
wire mode_startup_pulse = (msw_reload_sync[1] != msw_reload_prev);

// Delayed pulse: mode_changed fires ONE cycle after mode_startup_pulse,
// so the mode config LUT has already loaded the new values before
// video_timing samples them.
reg mode_changed_delayed = 1'b0;
always_ff @(posedge vid_clk or negedge vid_reset_n) begin
    if (!vid_reset_n)
        mode_changed_delayed <= 1'b0;
    else
        mode_changed_delayed <= mode_startup_pulse;
end

// Startup detection (CLOCK2_50 domain)
reg [2:0] msw_init_sr = 3'b000;
wire      msw_startup = (msw_init_sr == 3'b011);

// CDC: video_mode_bridge is in sys_clk domain, sync to CLOCK2_50
reg [1:0] vmode_sync1 = 2'd1, vmode_sync2 = 2'd1;
always_ff @(posedge CLOCK2_50) begin
    vmode_sync1 <= video_mode_bridge;
    vmode_sync2 <= vmode_sync1;
end

always_ff @(posedge CLOCK2_50 or negedge clk50_reset_n) begin
    if (!clk50_reset_n) begin
        msw_state      <= MSW_IDLE;
        msw_settle_cnt <= 8'd0;
        output_mode    <= 2'd1;
        vid_clk_sel_r  <= 1'b0;
        msw_reload_50  <= 1'b0;
        msw_init_sr    <= 3'b000;
    end else begin
        // Startup shift register (3-bit for longer delay at 50 MHz)
        if (msw_init_sr != 3'b111)
            msw_init_sr <= {msw_init_sr[1:0], 1'b1};

        case (msw_state)
            MSW_IDLE: begin
                if (msw_startup || (vmode_sync2 != output_mode)) begin
                    // New mode requested (startup or live change)
                    // Latch the new mode
                    output_mode   <= vmode_sync2;
                    msw_state     <= MSW_APPLY_CFG;
                end
            end

            MSW_APPLY_CFG: begin
                // output_mode is now updated — the mode LUT (always_ff on
                // sys_clk) will pick up the new value on its next edge.
                // Wait one cycle for LUT to propagate, then switch clock.
                msw_state <= MSW_SWITCH_CLK;
            end

            MSW_SWITCH_CLK: begin
                // Switch the clock mux to match the new mode
                vid_clk_sel_r  <= (output_mode == 2'd0) ? 1'b1 : 1'b0;
                msw_settle_cnt <= 8'd0;
                msw_state      <= MSW_SETTLE;
            end

            MSW_SETTLE: begin
                // Wait for glitchless clock mux to settle
                // 200 cycles at 50 MHz = 4 µs, plenty for the mux
                msw_settle_cnt <= msw_settle_cnt + 8'd1;
                if (msw_settle_cnt == 8'd199)
                    msw_state <= MSW_RELOAD;
            end

            MSW_RELOAD: begin
                // Toggle reload signal (CDC'd to sys_clk → mode_startup_pulse)
                msw_reload_50 <= ~msw_reload_50;
                msw_state     <= MSW_DONE;
            end

            MSW_DONE: begin
                msw_state <= MSW_IDLE;
            end

            default: msw_state <= MSW_IDLE;
        endcase
    end
end

// CDC: output_mode (CLOCK2_50) → vid_clk for mode LUT consumption.
// output_mode is stable for 200+ cycles before mode_startup_pulse fires.
(* preserve *) reg [1:0] output_mode_vid1 = 2'd1, output_mode_sys = 2'd1;
always_ff @(posedge vid_clk or negedge vid_reset_n) begin
    if (!vid_reset_n) begin
        output_mode_vid1 <= 2'd1;
        output_mode_sys  <= 2'd1;
    end else begin
        output_mode_vid1 <= output_mode;
        output_mode_sys  <= output_mode_vid1;
    end
end

// Timing parameters (to video_timing) — preserve prevents retiming into consumer paths
(* preserve *) reg [11:0] mode_h_active, mode_h_front, mode_h_sync, mode_h_back;
(* preserve *) reg [11:0] mode_v_active, mode_v_front, mode_v_sync, mode_v_back;
// Scaling parameters (to video_backend)
(* preserve *) reg [11:0] mode_h_offset, mode_h_active_r;
(* preserve *) reg [17:0] mode_h_recip, mode_v_recip;
(* preserve *) reg [11:0] mode_v_active_m1;
(* preserve *) reg [7:0]  mode_v_text_snap;
(* preserve *) reg [7:0]  mode_v_text_tscale;
(* preserve *) reg        mode_h_text_nn;

// Registered mode config bundle — loaded on mode_startup_pulse (startup + live switch),
// then stable for the entire runtime. Keeps mode selection off the
// live pixel pipeline. Phase 6C will reload on live mode switch.
always_ff @(posedge vid_clk or negedge vid_reset_n) begin
    if (!vid_reset_n || mode_startup_pulse) begin
        case (output_mode_sys)
            2'd0: begin // 720p (CEA-861)
                mode_h_active   <= 12'd1280;  mode_v_active   <= 12'd720;
                mode_h_front    <= 12'd110;   mode_v_front    <= 12'd5;
                mode_h_sync     <= 12'd40;    mode_v_sync     <= 12'd5;
                mode_h_back     <= 12'd220;   mode_v_back     <= 12'd20;
                mode_h_offset   <= 12'd160;
                mode_h_active_r <= 12'd1120;
                mode_h_recip    <= 18'd69905;
                mode_v_recip    <= 18'd93207;
                mode_v_active_m1<= 12'd719;
                mode_v_text_snap  <= 8'd43;
                mode_v_text_tscale<= 8'd48;
                mode_h_text_nn    <= 1'b0;
            end
            2'd1: begin // 1080p (CEA-861)
                mode_h_active   <= 12'd1920;  mode_v_active   <= 12'd1080;
                mode_h_front    <= 12'd88;    mode_v_front    <= 12'd4;
                mode_h_sync     <= 12'd44;    mode_v_sync     <= 12'd5;
                mode_h_back     <= 12'd148;   mode_v_back     <= 12'd36;
                mode_h_offset   <= 12'd240;
                mode_h_active_r <= 12'd1680;
                mode_h_recip    <= 18'd46603;
                mode_v_recip    <= 18'd62138;
                mode_v_active_m1<= 12'd1079;
                mode_v_text_snap  <= 8'd43;
                mode_v_text_tscale<= 8'd48;
                mode_h_text_nn    <= 1'b1;
            end
            2'd2: begin // 1600x1200 (VESA DMT)
                mode_h_active   <= 12'd1600;  mode_v_active   <= 12'd1200;
                mode_h_front    <= 12'd64;    mode_v_front    <= 12'd1;
                mode_h_sync     <= 12'd192;   mode_v_sync     <= 12'd3;
                mode_h_back     <= 12'd304;   mode_v_back     <= 12'd46;
                mode_h_offset   <= 12'd0;
                mode_h_active_r <= 12'd1600;
                mode_h_recip    <= 18'd41943;
                mode_v_recip    <= 18'd55924;
                mode_v_active_m1<= 12'd1199;
                mode_v_text_snap  <= 8'd85;
                mode_v_text_tscale<= 8'd95;
                mode_h_text_nn    <= 1'b0;
            end
            2'd3: begin // 1920x1440 (CVT-RB, experimental)
                mode_h_active   <= 12'd1920;  mode_v_active   <= 12'd1440;
                mode_h_front    <= 12'd48;    mode_v_front    <= 12'd3;
                mode_h_sync     <= 12'd32;    mode_v_sync     <= 12'd4;
                mode_h_back     <= 12'd80;    mode_v_back     <= 12'd33;
                mode_h_offset   <= 12'd240;
                mode_h_active_r <= 12'd1680;
                mode_h_recip    <= 18'd46603;
                mode_v_recip    <= 18'd46603;
                mode_v_active_m1<= 12'd1439;
                mode_v_text_snap  <= 8'd99;
                mode_v_text_tscale<= 8'd141;
                mode_h_text_nn    <= 1'b1;
            end
        endcase
    end
end

video_timing u_video_timing (
    .clk           (vid_clk),
    .reset_n       (vid_reset_n),
    .h_active      (mode_h_active),
    .h_front       (mode_h_front),
    .h_sync        (mode_h_sync),
    .h_back        (mode_h_back),
    .v_active      (mode_v_active),
    .v_front       (mode_v_front),
    .v_sync        (mode_v_sync),
    .v_back        (mode_v_back),
    .mode_changed  (mode_changed_delayed),  // 1 cycle after LUT loads, so timing sees new values
    .hsync         (vid_hsync),
    .vsync         (vid_vsync),
    .de            (vid_de),
    .pixel_x       (vid_x),
    .pixel_y       (vid_y),
    .frame_start   (frame_start)
);

// CDC: frame_start (vid_clk) → sys_clk for diagnostic counter
reg [1:0] frame_start_sync = 2'b0;
reg       frame_start_prev = 1'b0;
always_ff @(posedge sys_clk) begin
    frame_start_sync <= {frame_start_sync[0], frame_start};
    frame_start_prev <= frame_start_sync[1];
end
wire frame_start_sys = frame_start_sync[1] & ~frame_start_prev;

always_ff @(posedge sys_clk or negedge sys_reset_n) begin
    if (!sys_reset_n)
        ao486_frame_counter <= 32'd0;
    else if (frame_start_sys)
        ao486_frame_counter <= ao486_frame_counter + 32'd1;
end

// ---- Video output pipeline: source adapter + shared backend ----
wire [23:0] hdmi_pixel;
wire [31:0] dbg_vga_capture;
wire [31:0] dbg_scaler_state;
wire [31:0] dbg_vga_state_raw;

// CDC'd resets for video modules (vga_rst → vid_clk, vga_rst → axi_clk)
reg [1:0] vid_vga_rst_hdmi_sync = 2'b11;
reg [1:0] vid_vga_rst_axi_sync  = 2'b11;
always_ff @(posedge vid_clk or posedge ao486_vga_reset) begin
    if (ao486_vga_reset)
        vid_vga_rst_hdmi_sync <= 2'b11;
    else
        vid_vga_rst_hdmi_sync <= {vid_vga_rst_hdmi_sync[0], 1'b0};
end
always_ff @(posedge emif_clk or posedge ao486_vga_reset) begin
    if (ao486_vga_reset)
        vid_vga_rst_axi_sync <= 2'b11;
    else
        vid_vga_rst_axi_sync <= {vid_vga_rst_axi_sync[0], 1'b0};
end
wire vid_hdmi_rst = vid_vga_rst_hdmi_sync[1];
wire vid_axi_rst  = ~emif_reset_n || vid_vga_rst_axi_sync[1];

// Source descriptor bus (ao486_video_source → video_backend)
wire [10:0] vid_src_width;
wire [10:0] vid_src_height;
wire [20:0] vid_src_stride;
wire [29:0] vid_src_fb_base;
wire [1:0]  vid_src_scale_policy;
wire        vid_src_valid;
wire        vid_src_changed;

ao486_video_source #(
    .FB_BASE (30'h03F0_0000)
) u_video_source (
    // VGA input (ao486_clk domain)
    .vga_clk    (ao486_clk),
    .vga_rst    (ao486_vga_reset),
    .vga_ce     (ao486_vga_ce),
    .vga_r      (ao486_vga_r),
    .vga_g      (ao486_vga_g),
    .vga_b      (ao486_vga_b),
    .vga_hsync  (ao486_vga_hsync),
    .vga_vsync  (ao486_vga_vsync),
    .vga_blank_n(ao486_vga_blank_n),
    // CDC clock targets (hdmi_clk is now the muxed vid_clk)
    .hdmi_clk   (vid_clk),
    .hdmi_rst   (vid_hdmi_rst),
    .axi_clk    (emif_clk),
    .axi_rst    (vid_axi_rst),
    // AXI4 write channel
    .m_axi_awaddr  (fb_axi_awaddr),
    .m_axi_awburst (fb_axi_awburst),
    .m_axi_awid    (fb_axi_awid),
    .m_axi_awlen   (fb_axi_awlen),
    .m_axi_awsize  (fb_axi_awsize),
    .m_axi_awvalid (fb_axi_awvalid),
    .m_axi_awready (fb_axi_awready),
    .m_axi_wdata   (fb_axi_wdata),
    .m_axi_wstrb   (fb_axi_wstrb),
    .m_axi_wlast   (fb_axi_wlast),
    .m_axi_wvalid  (fb_axi_wvalid),
    .m_axi_wready  (fb_axi_wready),
    .m_axi_bid     (fb_axi_bid),
    .m_axi_bresp   (fb_axi_bresp),
    .m_axi_bvalid  (fb_axi_bvalid),
    .m_axi_bready  (fb_axi_bready),
    // DISPI SVGA source
    .dispi_enabled        (dispi_to_scaler_enabled),
    .dispi_xres           (dispi_to_scaler_xres),
    .dispi_yres           (dispi_to_scaler_yres),
    .dispi_stride         (dispi_to_scaler_stride),
    .dispi_source_changed (dispi_to_scaler_source_changed),
    // Source descriptor output
    .src_width        (vid_src_width),
    .src_height       (vid_src_height),
    .src_stride       (vid_src_stride),
    .src_fb_base      (vid_src_fb_base),
    .src_scale_policy (vid_src_scale_policy),
    .src_valid        (vid_src_valid),
    .src_changed      (vid_src_changed),
    // Debug
    .dbg_vga_capture  (dbg_vga_capture)
);

video_backend #(
    .FB_BASE_INIT (30'h0400_0000)  // FB_BASE + FB_SIZE (initial read frame = frame B)
) u_video_backend (
    // HDMI display (vid_clk domain — muxed pixel clock)
    .hdmi_clk   (vid_clk),
    .hdmi_rst   (vid_hdmi_rst),
    .pixel_x    (vid_x),
    .pixel_y    (vid_y),
    .de         (vid_de),
    .hdmi_rgb   (hdmi_pixel),
    // AXI4 read channel
    .axi_clk    (emif_clk),
    .axi_rst    (vid_axi_rst),
    .m_axi_araddr  (fb_axi_araddr),
    .m_axi_arburst (fb_axi_arburst),
    .m_axi_arid    (fb_axi_arid),
    .m_axi_arlen   (fb_axi_arlen),
    .m_axi_arsize  (fb_axi_arsize),
    .m_axi_arvalid (fb_axi_arvalid),
    .m_axi_arready (fb_axi_arready),
    .m_axi_rid     (fb_axi_rid),
    .m_axi_rdata   (fb_axi_rdata),
    .m_axi_rresp   (fb_axi_rresp),
    .m_axi_rlast   (fb_axi_rlast),
    .m_axi_rvalid  (fb_axi_rvalid),
    .m_axi_rready  (fb_axi_rready),
    // Source descriptor
    .src_width        (vid_src_width),
    .src_height       (vid_src_height),
    .src_stride       (vid_src_stride),
    .src_fb_base      (vid_src_fb_base),
    .src_scale_policy (vid_src_scale_policy),
    .src_valid        (vid_src_valid),
    .src_changed      (vid_src_changed),
    // Output mode scaling constants (from mode LUT)
    .mode_h_offset    (mode_h_offset),
    .mode_h_active_r  (mode_h_active_r),
    .mode_h_recip     (mode_h_recip),
    .mode_v_recip     (mode_v_recip),
    .mode_v_active_m1 (mode_v_active_m1),
    .mode_v_text_snap   (mode_v_text_snap),
    .mode_v_text_tscale (mode_v_text_tscale),
    .mode_h_text_nn     (mode_h_text_nn),
    // Debug
    .dbg_scaler_state (dbg_scaler_state)
);

// ============================================================================
// OSD — On-Screen Display overlay
// ============================================================================
// All OSD logic runs in sys_clk domain (74.25 MHz pixel clock).
// No CDC needed — bridge, FSM, BRAM, and overlay are all sys_clk.

// Bridge ↔ OSD wires
wire [9:0]  osd_tile_wr_addr;
wire [31:0] osd_tile_wr_data;
wire        osd_tile_wr_en;
wire [31:0] osd_ctrl_reg;
wire [31:0] osd_cfg0_reg;
wire [31:0] osd_cfg1_reg;
wire        osd_active;
wire [4:0]  osd_cursor_row;
wire        osd_act_select;
wire        osd_act_back;
wire        osd_act_scroll_down;
wire        osd_act_scroll_up;

// OSD configuration decode
wire        osd_enable_cfg = osd_ctrl_reg[0];
wire        osd_force_open = osd_ctrl_reg[2];
wire        osd_force_close = osd_ctrl_reg[3];
wire [5:0]  osd_cols  = osd_cfg0_reg[5:0];
wire [2:0]  osd_scale_raw = {1'b0, osd_cfg0_reg[7:6]} + 3'd2; // 0→2, 1→3, 2→4, 3→5(clamped)
wire [4:0]  osd_rows  = osd_cfg0_reg[12:8];
wire [7:0]  osd_x_chars = osd_cfg0_reg[23:16];
wire [7:0]  osd_y_chars = osd_cfg0_reg[31:24];
wire [4:0]  osd_first_row = osd_cfg1_reg[4:0];
wire [4:0]  osd_last_row  = osd_cfg1_reg[12:8];
wire [7:0]  osd_highlight_attr = osd_cfg1_reg[23:16];

// Character BRAM: 1024 × 32-bit (stores 2048 × 16-bit cells, 2 per word)
// Port A: bridge writes (sys_clk domain)
// Port B: overlay reads (vid_clk domain) — true dual-clock dual-port
wire [10:0] osd_char_rd_addr;  // from overlay: {row[4:0], col[5:0]}
wire [15:0] osd_char_rd_data;  // to overlay: {attr[7:0], char_code[7:0]}

wire [31:0] osd_bram_rd_b;
// 2-stage halfword select: matches altsyncram port-B latency
// (address_reg_b=CLOCK1 + outdata_reg_b=CLOCK1 = 2-cycle read)
reg          osd_bram_rd_sel_d1;
reg          osd_bram_rd_sel_d2;

altsyncram #(
    .address_reg_b("CLOCK1"),
    .clock_enable_input_a("BYPASS"), .clock_enable_input_b("BYPASS"),
    .clock_enable_output_b("BYPASS"),
    .intended_device_family("Agilex"),
    .lpm_type("altsyncram"),
    .numwords_a(1024), .numwords_b(1024),
    .operation_mode("DUAL_PORT"),
    .outdata_aclr_b("NONE"), .outdata_reg_b("CLOCK1"),
    .power_up_uninitialized("FALSE"),
    .read_during_write_mode_mixed_ports("DONT_CARE"),
    .widthad_a(10), .widthad_b(10),
    .width_a(32), .width_b(32),
    .width_byteena_a(4)
) osd_tile_ram (
    .clock0     (sys_clk),                     // write port clock
    .clock1     (vid_clk),                     // read port clock
    .address_a  (osd_tile_wr_addr),
    .address_b  (osd_char_rd_addr[10:1]),
    .data_a     (osd_tile_wr_data),
    .data_b     (32'd0),
    .wren_a     (osd_tile_wr_en),
    .wren_b     (1'b0),
    .byteena_a  (4'b1111),
    .byteena_b  (1'b1),
    .rden_a     (1'b1),
    .rden_b     (1'b1),
    .q_a        (),
    .q_b        (osd_bram_rd_b),
    .eccstatus  (),
    .aclr0      (1'b0), .aclr1     (1'b0),
    .addressstall_a(1'b0), .addressstall_b(1'b0),
    .clocken0   (1'b1), .clocken1  (1'b1),
    .clocken2   (1'b1), .clocken3  (1'b1)
);

// Halfword select: 2-stage delay to match BRAM 2-cycle read latency
always_ff @(posedge vid_clk) begin
    osd_bram_rd_sel_d1 <= osd_char_rd_addr[0];
    osd_bram_rd_sel_d2 <= osd_bram_rd_sel_d1;
end

assign osd_char_rd_data = osd_bram_rd_sel_d2 ? osd_bram_rd_b[31:16] : osd_bram_rd_b[15:0];

// Font ROM
wire [10:0] osd_font_addr;
wire [7:0]  osd_font_data;

osd_font_rom u_osd_font (
    .clk  (vid_clk),
    .addr (osd_font_addr),
    .data (osd_font_data)
);

// OSD Menu FSM (button navigation)
osd_menu_fsm #(
    .CLK_FREQ_HZ (148_500_000)   // sys_clk is now fixed 148.5 MHz
) u_osd_fsm (
    .clk            (sys_clk),
    .reset_n        (sys_reset_n),
    .joy0_buttons   (bridge_joy0_raw),
    .osd_enable     (osd_enable_cfg),
    .force_open     (osd_force_open),
    .force_close    (osd_force_close),
    .menu_first_row (osd_first_row),
    .menu_last_row  (osd_last_row),
    .osd_active     (osd_active),
    .cursor_row     (osd_cursor_row),
    .act_select     (osd_act_select),
    .act_back       (osd_act_back),
    .act_scroll_down(osd_act_scroll_down),
    .act_scroll_up  (osd_act_scroll_up)
);

// OSD pixel position (in character units, 16px per char at 2× scale)
// Pixel position = x_chars * (8 * scale).
// cell_size: scale 2→16, 3→24, 4→32.  x_chars max 255, so max pixel = 255*32 = 8160 (fits 13 bits).
wire [4:0] osd_cell_size = {2'd0, osd_scale_raw} << 3;  // scale * 8
wire [12:0] osd_px_x_full = {5'd0, osd_x_chars} * {8'd0, osd_cell_size};
wire [12:0] osd_px_y_full = {5'd0, osd_y_chars} * {8'd0, osd_cell_size};
wire [11:0] osd_px_x = osd_px_x_full[11:0];
wire [11:0] osd_px_y = osd_px_y_full[11:0];

// OSD config CDC: sys_clk → vid_clk (quasi-static, 2-stage sync)
// These signals change only on OSD open/close/navigate — well below
// any metastability concern with a 2-flop synchronizer.
(* preserve *) reg        osd_active_v1 = 1'b0, osd_active_v = 1'b0;
(* preserve *) reg [11:0] osd_px_x_v1 = 12'd0,  osd_px_x_v = 12'd0;
(* preserve *) reg [11:0] osd_px_y_v1 = 12'd0,  osd_px_y_v = 12'd0;
(* preserve *) reg [5:0]  osd_cols_v1 = 6'd0,   osd_cols_v = 6'd0;
(* preserve *) reg [4:0]  osd_rows_v1 = 5'd0,   osd_rows_v = 5'd0;
(* preserve *) reg [4:0]  osd_cursor_row_v1 = 5'd0, osd_cursor_row_v = 5'd0;
(* preserve *) reg [7:0]  osd_highlight_v1 = 8'd0,  osd_highlight_v = 8'd0;
(* preserve *) reg [2:0]  osd_scale_v1 = 3'd2,    osd_scale_v = 3'd2;

always_ff @(posedge vid_clk) begin
    osd_active_v1     <= osd_active;
    osd_active_v      <= osd_active_v1;
    osd_px_x_v1       <= osd_px_x;
    osd_px_x_v        <= osd_px_x_v1;
    osd_px_y_v1       <= osd_px_y;
    osd_px_y_v        <= osd_px_y_v1;
    osd_cols_v1       <= osd_cols;
    osd_cols_v        <= osd_cols_v1;
    osd_rows_v1       <= osd_rows;
    osd_rows_v        <= osd_rows_v1;
    osd_cursor_row_v1 <= osd_cursor_row;
    osd_cursor_row_v  <= osd_cursor_row_v1;
    osd_highlight_v1  <= osd_highlight_attr;
    osd_highlight_v   <= osd_highlight_v1;
    osd_scale_v1      <= osd_scale_raw;
    osd_scale_v       <= osd_scale_v1;
end

// OSD Overlay renderer (vid_clk domain)
wire [7:0] osd_out_r, osd_out_g, osd_out_b;
wire       osd_out_de, osd_out_hs, osd_out_vs;

osd_overlay u_osd_overlay (
    .clk            (vid_clk),
    .reset_n        (vid_reset_n),
    .pixel_x        (vid_x),
    .pixel_y        (vid_y),
    .vid_r          (hdmi_pixel[23:16]),
    .vid_g          (hdmi_pixel[15:8]),
    .vid_b          (hdmi_pixel[7:0]),
    .vid_de         (vid_de),
    .vid_hsync      (vid_hsync),
    .vid_vsync      (vid_vsync),
    .osd_enable     (osd_active_v),
    .osd_global_transparent_bg (1'b0),
    .osd_x          (osd_px_x_v),
    .osd_y          (osd_px_y_v),
    .osd_cols       (osd_cols_v),
    .osd_rows       (osd_rows_v),
    .osd_scale      (osd_scale_v),
    .char_rd_addr   (osd_char_rd_addr),
    .char_rd_data   (osd_char_rd_data),
    .font_rd_addr   (osd_font_addr),
    .font_rd_data   (osd_font_data),
    .cursor_row     (osd_cursor_row_v),
    .cursor_attr    (osd_highlight_v),
    .cursor_enable  (osd_active_v),
    .out_r          (osd_out_r),
    .out_g          (osd_out_g),
    .out_b          (osd_out_b),
    .out_de         (osd_out_de),
    .out_hsync      (osd_out_hs),
    .out_vsync      (osd_out_vs)
);

// HDMI output — double-registered for 148.5 MHz I/O timing closure.
// Stage 1 absorbs OSD composite logic; stage 2 sits near I/O pads.
assign HDMI_TX_CLK = vid_clk;

// CDC: ao486_video_enable (sys_clk level) → vid_clk
(* preserve *) reg vid_enable_sync1 = 1'b0, vid_enable_sync2 = 1'b0;
always_ff @(posedge vid_clk) begin
    vid_enable_sync1 <= ao486_video_enable;
    vid_enable_sync2 <= vid_enable_sync1;
end

reg        hdmi_tx_hs_r1 = 1'b1, hdmi_tx_vs_r1 = 1'b1, hdmi_tx_de_r1 = 1'b0;
reg [23:0] hdmi_tx_d_r1  = 24'd0;
reg        hdmi_tx_hs_r2 = 1'b1, hdmi_tx_vs_r2 = 1'b1, hdmi_tx_de_r2 = 1'b0;
reg [23:0] hdmi_tx_d_r2  = 24'd0;
always_ff @(posedge vid_clk) begin
    // Stage 1: absorb OSD mux + video_enable gate
    hdmi_tx_hs_r1 <= osd_out_hs;
    hdmi_tx_vs_r1 <= osd_out_vs;
    hdmi_tx_de_r1 <= vid_enable_sync2 ? osd_out_de : 1'b0;
    hdmi_tx_d_r1  <= vid_enable_sync2 ? {osd_out_r, osd_out_g, osd_out_b} : 24'h000000;
    // Stage 2: pure register, fitter places near I/O pads
    hdmi_tx_hs_r2 <= hdmi_tx_hs_r1;
    hdmi_tx_vs_r2 <= hdmi_tx_vs_r1;
    hdmi_tx_de_r2 <= hdmi_tx_de_r1;
    hdmi_tx_d_r2  <= hdmi_tx_d_r1;
end
assign HDMI_TX_HS  = hdmi_tx_hs_r2;
assign HDMI_TX_VS  = hdmi_tx_vs_r2;
assign HDMI_TX_DE  = hdmi_tx_de_r2;
assign HDMI_TX_D   = hdmi_tx_d_r2;

I2C_HDMI_Config u_hdmi_i2c (
    .iCLK        (CLOCK2_50),
    .iRST_N      (i2c_reset_n),
    .I2C_SCLK    (HDMI_I2C_SCL),
    .I2C_SDAT    (HDMI_I2C_SDA),
    .HDMI_TX_INT (HDMI_TX_INT),
    .READY       (hdmi_ready)
);

// ============================================================================
// ao486 audio — mix Sound Blaster + OPL3 + PC speaker → I2S
// Both sample_sb and sample_opl are in clk_audio (12.288 MHz) domain.
// speaker_out is in ao486_clk domain — synchronize it first.
// ============================================================================

// Synchronize PC speaker from ao486_clk → audio_mclk
reg [1:0] spk_sync;
always_ff @(posedge audio_mclk or negedge audio_reset_n) begin
    if (!audio_reset_n)
        spk_sync <= 2'b00;
    else
        spk_sync <= {spk_sync[0], ao486_speaker_out};
end
wire spk_out = spk_sync[1];

// Mix SB + OPL3 with saturation (both are 16-bit signed, in audio_mclk domain)
wire signed [16:0] mix_l_raw = $signed(ao486_sb_l) + $signed(ao486_opl_l);
wire signed [16:0] mix_r_raw = $signed(ao486_sb_r) + $signed(ao486_opl_r);

// Add PC speaker as a moderate-amplitude square wave
wire signed [16:0] mix_l_spk = mix_l_raw + (spk_out ? 17'sd8192 : -17'sd8192);
wire signed [16:0] mix_r_spk = mix_r_raw + (spk_out ? 17'sd8192 : -17'sd8192);

// Saturate to 16-bit signed
wire [15:0] audio_mix_l = (mix_l_spk > 17'sd32767)  ? 16'h7FFF :
                          (mix_l_spk < -17'sd32768)  ? 16'h8000 :
                          mix_l_spk[15:0];
wire [15:0] audio_mix_r = (mix_r_spk > 17'sd32767)  ? 16'h7FFF :
                          (mix_r_spk < -17'sd32768)  ? 16'h8000 :
                          mix_r_spk[15:0];

wire audio_sample_tick;

i2s_tx u_i2s (
    .mclk         (audio_mclk),
    .reset_n      (audio_reset_n),
    .left_sample  (ao486_audio_enable ? audio_mix_l : 16'd0),
    .right_sample (ao486_audio_enable ? audio_mix_r : 16'd0),
    .sclk         (HDMI_SCLK),
    .lrclk        (HDMI_LRCLK),
    .i2s_data     (HDMI_I2S),
    .sample_tick  (audio_sample_tick)
);

assign HDMI_MCLK = audio_mclk;

always_ff @(posedge audio_mclk or negedge audio_reset_n) begin
    if (!audio_reset_n)
        ao486_audio_counter <= 32'd0;
    else if (audio_sample_tick)
        ao486_audio_counter <= ao486_audio_counter + 32'd1;
end

// ============================================================================
// LEDs
// ============================================================================

wire [7:0] led_status = {
    ~FAN_ALERT_n,
    ao486_rom_loaded,
    ao486_boot_mode[1],
    ao486_boot_mode[0],
    ao486_audio_enable,
    ao486_video_enable,
    hdmi_ready,
    sys_pll_locked & audio_pll_locked & ao486_pll_locked
};

assign LED = ~led_status;

endmodule
