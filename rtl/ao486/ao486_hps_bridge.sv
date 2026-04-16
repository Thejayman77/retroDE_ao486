// ============================================================================
// ao486_hps_bridge
// ============================================================================
// Minimal AXI4 slave scaffold for the ao486 RetroDE platform bring-up.
//
// Register map:
//   0x000-0x00F  Identity      (CORE_ID, ABI_VERSION, CORE_STATUS, CORE_CAPS)
//   0x010-0x01F  Control       (CORE_CTRL)
//   0x020-0x03F  Config        (CFG0, CFG1)
//   0x040-0x05F  Input         (INPUT_P1, INPUT_P2, INPUT_P1_RAW, KBD_DATA, KBD_STATUS, MOUSE_DATA, MOUSE_STATUS, MOUSE_DBG)
//   0x060-0x07F  Status        (video/config echo, LPDDR flags, frontend, service)
//   0x080-0x0BF  LPDDR layout  (arena + RAM/BIOS/blob descriptors)
//   0x0C0-0x0E7  LPDDR abs     (resolved absolute bases + frontend errors)
//   0x200-0x210  Disk mgmt     (MGMT_ADDR, MGMT_WDATA_TRIG, MGMT_STATUS, MGMT_RD_TRIG, MGMT_RDATA)
//   0x300-0x31F  Diagnostics   (frame/audio counters, frontend/service dbg)
//   0x320-0x384  Bridge/CPU    (AXI bridge counters, CPU reset/activity/pipeline/prefetch/VGA/FDD/DMA diag/arbiter/SMC/UD)
//   0x390-0x3AC  PLL raw       (PLL_RAW_ADDR, PLL_RAW_DATA, WR_TRIG, RD_TRIG, STREAM_0-3)
//   0x400-0x414  OSD           (OSD_CTRL, OSD_STATUS, OSD_TRIGGER, OSD_CFG0, OSD_CFG1)
//   0x1000-0x1FFF Tile RAM     (2048 x 16-bit character cells, 32-bit writes)
//
// This block intentionally does not implement disk, BIOS, or RAM staging yet.
// It gives the HPS a stable contract for status/config/reset plus the future
// LPDDR-backed memory layout consumed by the ao486 memory frontend.
// ============================================================================

module ao486_hps_bridge (
    input  logic         clk,
    input  logic         reset_n,
    input  logic         h2f_reset,

    input  logic [3:0]   s_axi_awid,
    input  logic [37:0]  s_axi_awaddr,
    input  logic [7:0]   s_axi_awlen,
    input  logic [2:0]   s_axi_awsize,
    input  logic [1:0]   s_axi_awburst,
    input  logic         s_axi_awlock,
    input  logic [3:0]   s_axi_awcache,
    input  logic [2:0]   s_axi_awprot,
    input  logic         s_axi_awvalid,
    output logic         s_axi_awready,

    input  logic [127:0] s_axi_wdata,
    input  logic [15:0]  s_axi_wstrb,
    input  logic         s_axi_wlast,
    input  logic         s_axi_wvalid,
    output logic         s_axi_wready,

    output logic [3:0]   s_axi_bid,
    output logic [1:0]   s_axi_bresp,
    output logic         s_axi_bvalid,
    input  logic         s_axi_bready,

    input  logic [3:0]   s_axi_arid,
    input  logic [37:0]  s_axi_araddr,
    input  logic [7:0]   s_axi_arlen,
    input  logic [2:0]   s_axi_arsize,
    input  logic [1:0]   s_axi_arburst,
    input  logic         s_axi_arlock,
    input  logic [3:0]   s_axi_arcache,
    input  logic [2:0]   s_axi_arprot,
    input  logic         s_axi_arvalid,
    output logic         s_axi_arready,

    output logic [3:0]   s_axi_rid,
    output logic [127:0] s_axi_rdata,
    output logic [1:0]   s_axi_rresp,
    output logic         s_axi_rlast,
    output logic         s_axi_rvalid,
    input  logic         s_axi_rready,

    output logic         core_reset,
    output logic         rom_loaded,
    output logic         video_enable,
    output logic         audio_enable,
    output logic [1:0]   boot_mode,
    output logic [5:0]   bootcfg,
    output logic         lpddr_enable,
    output logic         lpddr_layout_valid,
    output logic         bios_present,
    output logic         vgabios_present,
    output logic         bootblob_present,
    output logic [63:0]  lpddr_base,
    output logic [31:0]  lpddr_size,
    output logic [31:0]  lowmem_offset,
    output logic [31:0]  lowmem_size,
    output logic [31:0]  himem_offset,
    output logic [31:0]  himem_size,
    output logic [31:0]  bios_offset,
    output logic [31:0]  bios_size,
    output logic [31:0]  vgabios_offset,
    output logic [31:0]  vgabios_size,
    output logic [31:0]  bootblob_offset,
    output logic [31:0]  bootblob_size,

    // Video output mode (0=720p, 1=1080p, 2=1600x1200, 3=1920x1440)
    output logic [1:0]   video_mode_req,

    // CPU speed control
    output logic [2:0]   cpu_speed_req,
    output logic         cpu_speed_req_toggle,  // flips on each speed write (for CDC)
    input  logic [2:0]   cpu_speed_ack,
    input  logic         cpu_reconfig_busy,
    input  logic         cpu_pll_locked,
    input  logic [27:0]  cpu_clock_rate,

    // Raw PLL read/write interface
    output logic [8:0]   pll_raw_addr,
    output logic [1:0]   pll_raw_wr_mode,
    output logic [31:0]  pll_raw_wr_data,
    output logic         pll_raw_wr_trigger,
    output logic         pll_raw_rd_trigger,
    input  logic [31:0]  pll_stream_0,
    input  logic [31:0]  pll_stream_1,
    input  logic [31:0]  pll_stream_2,
    input  logic [31:0]  pll_stream_3,
    input  logic [31:0]  pll_dbg_wr_info,
    input  logic [31:0]  pll_dbg_wr_data_lo,
    input  logic [31:0]  pll_dbg_wr_data_hi,
    output logic [31:0]  joy0_buttons,
    output logic [31:0]  joy1_buttons,
    output logic [31:0]  joy0_osd_buttons,
    output logic         ps2_kbd_wr,
    output logic [7:0]   ps2_kbd_wdata,
    input  logic         ps2_kbd_full,
    output logic         ps2_mouse_wr,
    output logic [7:0]   ps2_mouse_wdata,
    input  logic         ps2_mouse_full,

    // PS/2 mouse debug (from ao486_clk domain — async but fine for debug reads)
    input  logic [7:0]   ps2_mouse_dbg_cmd_count,
    input  logic [7:0]   ps2_mouse_dbg_resp_count,
    input  logic [7:0]   ps2_mouse_dbg_last_cmd,
    input  logic [7:0]   ps2_mouse_dbg_clk_alive,
    input  logic         ps2_mouse_dbg_reset,
    input  logic [7:0]   ps2_mouse_dbg_sys_hb,

    input  logic         pll_locked,
    input  logic         hdmi_ready,
    input  logic [31:0]  frame_counter,
    input  logic [31:0]  audio_counter,
    input  logic [31:0]  mem_status,
    input  logic [31:0]  mem_error_code,
    input  logic [31:0]  mem_service_status,
    input  logic [31:0]  mem_request_count,
    input  logic [31:0]  mem_completion_count,
    input  logic [31:0]  mem_service_error_count,
    input  logic [63:0]  lowmem_abs_base,
    input  logic [63:0]  himem_abs_base,
    input  logic [63:0]  bios_abs_base,
    input  logic [63:0]  vgabios_abs_base,
    input  logic [63:0]  bootblob_abs_base,

    // LPDDR4B loader interface (directly to lpddr4b_loader via top level)
    output logic         loader_wr_toggle,  // toggles on each data write
    output logic         loader_rd_toggle,  // toggles on each read request
    output logic [29:0]  loader_addr,       // current write/read address
    output logic [31:0]  loader_wdata,      // data to write
    input  logic         loader_done_toggle, // toggles on write completion (emif_clk domain)
    input  logic         loader_rd_done_toggle, // toggles on read completion (emif_clk domain)
    input  logic [31:0]  loader_rdata,      // read data from EMIF (emif_clk domain, stable after rd_done)
    input  logic         emif_cal_done,     // EMIF calibration complete (async)
    input  logic [3:0]   loader_debug,      // {test_passed, state[2:0]} from emif_clk domain

    // Debug counters from ddram_axi_bridge (emif_clk domain)
    input  logic [31:0]  bridge_req_count,
    input  logic [31:0]  bridge_done_count,
    input  logic [2:0]   bridge_axi_state,
    input  logic         ao486_rst_deasserted,  // ao486_rst_sync[2], ao486_clk domain
    input  logic         cpu_first_rd_seen,     // any ddram_rd observed, ao486_clk domain
    input  logic         ddram_busy_raw,        // ddram_busy from bridge, ao486_clk domain
    input  logic [31:0]  cpu_rd_count,          // ddram_rd counter, ao486_clk domain (async)
    input  logic [31:0]  cpu_we_count,          // ddram_we counter, ao486_clk domain (async)
    input  logic [31:0]  cpu_first_rd_addr,     // first ddram_addr, ao486_clk domain (async)
    input  logic [31:0]  cpu_pipeline_state,    // see 0x33C decode for bit layout, ao486_clk domain
    input  logic [31:0]  cpu_prefetch_detail,   // see 0x340 decode for bit layout, ao486_clk domain
    input  logic [31:0]  vga_capture_debug,     // see 0x344 decode: {wr_width[9:0], wr_y[9:0], fb_wr_cnt[11:0]}
    input  logic [31:0]  scaler_state_debug,   // see 0x3D8 decode: scaler diagnostic counters + live state
    input  logic [31:0]  vga_engine_debug,      // see 0x348 decode: VGA timing engine sticky/live state
    input  logic [31:0]  fdd_debug,             // see 0x350 decode: floppy/FDC live state
    input  logic [31:0]  dma_debug,             // see 0x354 decode: slave DMA ch2 live state
    input  logic [31:0]  dma_cur_debug,         // see 0x358 decode: ch2 current address/count
    input  logic [31:0]  dma_base_debug,        // see 0x35C decode: ch2 base address/count
    input  logic [31:0]  dma_cfg_debug,         // see 0x360 decode: ch2 programming state
    input  logic [31:0]  dma_trace0_debug,      // see 0x364 decode: older DMA slave write trace
    input  logic [31:0]  dma_trace1_debug,      // see 0x368 decode: newest DMA slave write trace
    input  logic [31:0]  dma_trace2_debug,      // see 0x36C decode: mid DMA slave write trace
    input  logic [31:0]  dma_trace3_debug,      // see 0x370 decode: oldest DMA slave write trace
    input  logic [31:0]  dma1_debug,            // see 0x3C0 decode: slave DMA ch1 (SB) live state
    input  logic [31:0]  dma1_cur_debug,        // see 0x3C4 decode: ch1 current address/count
    input  logic [31:0]  dma1_base_debug,       // see 0x3C8 decode: ch1 base address/count
    input  logic [31:0]  dma1_cfg_debug,        // see 0x3CC decode: ch1 programming state
    input  logic [31:0]  dsp_state_debug,       // see 0x3D0 decode: SB DSP state flags
    input  logic [31:0]  dsp_dma_debug,         // see 0x3D4 decode: SB DSP DMA left + last cmd
    input  logic [31:0]  smc_debug,             // see 0x374 decode: SMC debug counter/detail, ao486_clk domain
    output logic         smc_dbg_clear,         // pulse high to clear SMC debug counters
    input  logic [31:0]  ud_decoder_debug,      // see 0x378 decode: decoder bytes captured on #UD
    output logic         ud_dbg_clear,          // pulse high to clear UD decoder capture
    input  logic [31:0]  branch_04f0_debug,     // see 0x380: {wr_eip[15:0], prefetch_eip[15:0]} when branch to 04F0
    input  logic [31:0]  last_branch_debug,     // see 0x384: last {wr_eip[15:0], prefetch_eip[15:0]} on any pr_reset
    output logic         branch_dbg_clear,      // pulse high to clear branch captures
    input  logic [31:0]  exc_last_debug,        // see 0x37C decode: last exception {vector[7:0], eip[23:0]}
    output logic         exc_dbg_clear,         // pulse high to clear exception capture
    input  logic [1:0]   arb_wr_grant,          // axi_fb_arbiter wr_grant (emif_clk domain)
    input  logic [1:0]   arb_rd_grant,          // axi_fb_arbiter rd_grant (emif_clk domain)

    // Management CDC interface (to ide_mgmt_cdc module)
    output logic         mgmt_wr_toggle,
    output logic         mgmt_rd_toggle,
    output logic [15:0]  mgmt_addr_out,
    output logic [15:0]  mgmt_wdata_out,
    input  logic         mgmt_done_toggle,      // ao486_clk domain
    input  logic         mgmt_rd_done_toggle,    // ao486_clk domain
    input  logic [15:0]  mgmt_rdata_in,          // ao486_clk domain, stable after rd_done

    // Disk request lines (ao486_clk domain, synced here)
    input  logic [1:0]   fdd_request,
    input  logic [2:0]   ide0_request,
    input  logic [2:0]   ide1_request,

    // OSD tile RAM write port (directly to character BRAM port A)
    output logic [9:0]   tile_wr_addr,    // word address (1024 × 32-bit)
    output logic [31:0]  tile_wr_data,    // {cell_odd[15:0], cell_even[15:0]}
    output logic         tile_wr_en,      // write enable (1-cycle pulse)

    // OSD configuration outputs (directly to top-level wiring)
    output logic [31:0]  osd_ctrl_out,    // OSD_CTRL register value
    output logic [31:0]  osd_cfg0_out,    // OSD_CFG0 register value
    output logic [31:0]  osd_cfg1_out,    // OSD_CFG1 register value

    // OSD FSM inputs (from osd_menu_fsm, sys_clk domain)
    input  logic         osd_active,      // FSM: OSD currently visible
    input  logic [4:0]   osd_cursor_row,  // FSM: current cursor position
    input  logic         osd_act_select,  // FSM: A button pulse
    input  logic         osd_act_back,    // FSM: B button pulse
    input  logic         osd_act_scroll_down, // FSM: cursor at bottom edge
    input  logic         osd_act_scroll_up,   // FSM: cursor at top edge

    // DS2 wired controller (read-only platform registers at 0x0F0/0x0F4)
    // Sampled on sys_clk directly from ds2_controller (single-clock domain).
    input  logic [31:0]  ds2_buttons,
    input  logic         ds2_connected,
    input  logic         ds2_error
);

    localparam logic [31:0] CORE_ID     = 32'h41343836; // "A486"
    localparam logic [31:0] ABI_VERSION = 32'h00000205;
    localparam logic [31:0] CORE_CAPS   = 32'h00000005; // input regs + LPDDR descriptor table

    logic [31:0] reg_core_ctrl;
    logic [31:0] reg_cfg0;
    logic [31:0] reg_cfg1;
    logic [1:0]  reg_video_mode = 2'd1;  // default: 1 = 1080p
    assign video_mode_req = reg_video_mode;

    logic [2:0]  reg_cpu_speed = 3'd0;  // default: index 0 = 90 MHz (Turbo)
    logic        reg_cpu_speed_toggle = 1'b0;
    logic        h2f_reset_prev = 1'b0;  // for edge detection on h2f_reset
    assign cpu_speed_req = reg_cpu_speed;
    assign cpu_speed_req_toggle = reg_cpu_speed_toggle;

    logic [10:0] reg_pll_raw_addr = 11'd0;  // [8:0]=addr, [10:9]=wr_mode
    logic [31:0] reg_pll_raw_data = 32'd0;
    logic        reg_pll_raw_wr_trig = 1'b0;
    logic        reg_pll_raw_rd_trig = 1'b0;
    assign pll_raw_addr       = reg_pll_raw_addr[8:0];
    assign pll_raw_wr_mode    = reg_pll_raw_addr[10:9];
    assign pll_raw_wr_data    = reg_pll_raw_data;
    assign pll_raw_wr_trigger = reg_pll_raw_wr_trig;
    assign pll_raw_rd_trigger = reg_pll_raw_rd_trig;

    logic [31:0] reg_input_p1;
    logic [31:0] reg_input_p2;
    logic [31:0] reg_input_p1_raw;
    logic [31:0] reg_lpddr_base_lo;
    logic [31:0] reg_lpddr_base_hi;
    logic [31:0] reg_lpddr_size;
    logic [31:0] reg_lowmem_offset;
    logic [31:0] reg_lowmem_size;
    logic [31:0] reg_himem_offset;
    logic [31:0] reg_himem_size;
    logic [31:0] reg_bios_offset;
    logic [31:0] reg_bios_size;
    logic [31:0] reg_vgabios_offset;
    logic [31:0] reg_vgabios_size;
    logic [31:0] reg_bootblob_offset;
    logic [31:0] reg_bootblob_size;

    // Loader registers (0x100-0x10C)
    logic [31:0] reg_loader_addr;      // 0x100: write address (auto-increments by 4)
    logic [29:0] reg_loader_addr_lat;  // latched pre-increment address for CDC to loader
    logic [31:0] reg_loader_status;    // 0x108: status (bit 0 = busy)
    logic        loader_suppress_sticky;  // bit 3 of 0x108: set when loader op ignored after rom_loaded

// OSD registers (0x400-0x414)
    logic [31:0] reg_osd_ctrl;         // 0x400: [0]=enable, [2]=force_open, [3]=force_close, [4]=input_lock
    logic [31:0] reg_osd_cfg0;         // 0x410: [5:0]=cols, [12:8]=rows, [23:16]=x_chars, [31:24]=y_chars
    logic [31:0] reg_osd_cfg1;         // 0x414: [4:0]=first_row, [12:8]=last_row, [23:16]=highlight_attr, [31:24]=normal_attr
    logic [31:0] reg_osd_trigger;      // 0x408: [4]=action_pending, [5]=back_pending, [12:8]=action_row

    assign osd_ctrl_out = reg_osd_ctrl;
    assign osd_cfg0_out = reg_osd_cfg0;
    assign osd_cfg1_out = reg_osd_cfg1;

// Disk management registers (0x200-0x210)
    logic [31:0] reg_mgmt_addr;        // 0x200: staging register for mgmt_address
    logic [15:0] reg_mgmt_rdata_lat;   // latched mgmt_readdata from last completed read

    logic [31:0] reg_loader_wdata;
    assign loader_addr  = reg_loader_addr_lat;
    assign loader_wdata = reg_loader_wdata;

    assign core_reset      = reg_core_ctrl[0];
    assign rom_loaded      = reg_core_ctrl[1];
    assign video_enable    = reg_cfg0[0];
    assign audio_enable    = reg_cfg0[1];
    assign boot_mode       = reg_cfg0[3:2];
    // bootcfg[5:0] = {extra[1:0], boot_device[1:0], floppy_cfg[1:0]}
    // CFG0 layout: [7:6]=extra, [5:4]=floppy_cfg, [3:2]=boot_mode, [1]=audio, [0]=video
    assign bootcfg         = {reg_cfg0[7:6], reg_cfg0[3:2], reg_cfg0[5:4]};
    assign lpddr_enable       = reg_cfg1[0];
    assign lpddr_layout_valid = reg_cfg1[1];
    assign bios_present       = reg_cfg1[2];
    assign vgabios_present    = reg_cfg1[3];
    assign bootblob_present   = reg_cfg1[4];
    assign lpddr_base         = {reg_lpddr_base_hi, reg_lpddr_base_lo};
    assign lpddr_size         = reg_lpddr_size;
    assign lowmem_offset      = reg_lowmem_offset;
    assign lowmem_size        = reg_lowmem_size;
    assign himem_offset       = reg_himem_offset;
    assign himem_size         = reg_himem_size;
    assign bios_offset        = reg_bios_offset;
    assign bios_size          = reg_bios_size;
    assign vgabios_offset     = reg_vgabios_offset;
    assign vgabios_size       = reg_vgabios_size;
    assign bootblob_offset    = reg_bootblob_offset;
    assign bootblob_size      = reg_bootblob_size;
    assign joy0_buttons    = reg_input_p1;
    assign joy1_buttons    = reg_input_p2;
    assign joy0_osd_buttons = reg_input_p1_raw;

    logic [1:0] pll_locked_sync;
    logic [1:0] hdmi_ready_sync;
    logic [1:0] loader_done_sync;
    logic [1:0] loader_rd_done_sync;
    logic [1:0] emif_cal_sync;
    logic [3:0] loader_debug_sync1, loader_debug_sync2;
    logic [31:0] loader_rdata_lat;  // latched when rd_done edge detected
    logic [1:0] rst_deasserted_sync;   // ao486_rst_sync[2] → HPS domain
    logic [1:0] first_rd_seen_sync;    // cpu_first_rd_seen → HPS domain
    logic [1:0] ddram_busy_sync;       // ddram_busy → HPS domain
    // Disk mgmt CDC sync chains
    logic [1:0] mgmt_done_sync;        // mgmt_done_toggle → HPS domain
    logic [1:0] mgmt_rd_done_sync;     // mgmt_rd_done_toggle → HPS domain
    logic [1:0] fdd_req_sync1, fdd_req_sync2;    // fdd_request → HPS domain
    logic [2:0] ide0_req_sync1, ide0_req_sync2;  // ide0_request → HPS domain
    logic [2:0] ide1_req_sync1, ide1_req_sync2;  // ide1_request → HPS domain

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            pll_locked_sync    <= 2'b00;
            hdmi_ready_sync    <= 2'b00;
            loader_done_sync   <= 2'b00;
            loader_rd_done_sync <= 2'b00;
            emif_cal_sync      <= 2'b00;
            loader_rdata_lat   <= 32'd0;
            rst_deasserted_sync <= 2'b00;
            first_rd_seen_sync  <= 2'b00;
            ddram_busy_sync     <= 2'b00;
            mgmt_done_sync      <= 2'b00;
            mgmt_rd_done_sync   <= 2'b00;
            fdd_req_sync1       <= 2'b0;
            fdd_req_sync2       <= 2'b0;
            ide0_req_sync1      <= 3'b0;
            ide0_req_sync2      <= 3'b0;
            ide1_req_sync1      <= 3'b0;
            ide1_req_sync2      <= 3'b0;
            reg_mgmt_rdata_lat  <= 16'd0;
        end else begin
            pll_locked_sync    <= {pll_locked_sync[0], pll_locked};
            hdmi_ready_sync    <= {hdmi_ready_sync[0], hdmi_ready};
            loader_done_sync   <= {loader_done_sync[0], loader_done_toggle};
            loader_rd_done_sync <= {loader_rd_done_sync[0], loader_rd_done_toggle};
            emif_cal_sync      <= {emif_cal_sync[0], emif_cal_done};
            loader_debug_sync1 <= loader_debug;
            loader_debug_sync2 <= loader_debug_sync1;
            rst_deasserted_sync <= {rst_deasserted_sync[0], ao486_rst_deasserted};
            first_rd_seen_sync  <= {first_rd_seen_sync[0], cpu_first_rd_seen};
            ddram_busy_sync     <= {ddram_busy_sync[0], ddram_busy_raw};
            // Disk mgmt CDC sync chains
            mgmt_done_sync      <= {mgmt_done_sync[0], mgmt_done_toggle};
            mgmt_rd_done_sync   <= {mgmt_rd_done_sync[0], mgmt_rd_done_toggle};
            fdd_req_sync1       <= fdd_request;
            fdd_req_sync2       <= fdd_req_sync1;
            ide0_req_sync1      <= ide0_request;
            ide0_req_sync2      <= ide0_req_sync1;
            ide1_req_sync1      <= ide1_request;
            ide1_req_sync2      <= ide1_req_sync1;
            // Latch read data when rd_done toggle edge detected
            if (loader_rd_done_sync[0] != loader_rd_done_sync[1])
                loader_rdata_lat <= loader_rdata;
            // Latch mgmt read data when mgmt rd_done toggle edge detected
            if (mgmt_rd_done_sync[0] != mgmt_rd_done_sync[1])
                reg_mgmt_rdata_lat <= mgmt_rdata_in;
        end
    end

    wire pll_locked_s    = pll_locked_sync[1];
    wire hdmi_ready_s    = hdmi_ready_sync[1];
    wire emif_cal_done_s = emif_cal_sync[1];
    // Pending = wr_toggle has been flipped but done_toggle hasn't caught up yet
    wire loader_pending    = (loader_wr_toggle != loader_done_sync[1]);
    wire loader_rd_pending = (loader_rd_toggle != loader_rd_done_sync[1]);

    // IDE mgmt pending flags
    wire mgmt_wr_pending = (mgmt_wr_toggle != mgmt_done_sync[1]);
    wire mgmt_rd_pending = (mgmt_rd_toggle != mgmt_rd_done_sync[1]);

    wire [31:0] core_status = {
        26'd0,
        lpddr_layout_valid,
        lpddr_enable,
        audio_enable,
        hdmi_ready_s,
        rom_loaded,
        1'b1
    };

    function automatic logic [31:0] extract_wdata(input logic [127:0] wdata, input logic [1:0] lane);
        case (lane)
            2'd0: extract_wdata = wdata[31:0];
            2'd1: extract_wdata = wdata[63:32];
            2'd2: extract_wdata = wdata[95:64];
            default: extract_wdata = wdata[127:96];
        endcase
    endfunction

    function automatic logic [127:0] place_rdata(input logic [31:0] rdata, input logic [1:0] lane);
        logic [127:0] tmp;
        begin
            tmp = 128'd0;
            case (lane)
                2'd0: tmp[31:0]    = rdata;
                2'd1: tmp[63:32]   = rdata;
                2'd2: tmp[95:64]   = rdata;
                default: tmp[127:96] = rdata;
            endcase
            place_rdata = tmp;
        end
    endfunction

    function automatic logic [15:0] expected_wstrb_for_lane(input logic [1:0] lane);
        case (lane)
            2'd0: expected_wstrb_for_lane = 16'h000F;
            2'd1: expected_wstrb_for_lane = 16'h00F0;
            2'd2: expected_wstrb_for_lane = 16'h0F00;
            default: expected_wstrb_for_lane = 16'hF000;
        endcase
    endfunction

    function automatic logic [31:0] decode_read_word(input logic [20:0] addr);
        begin
            if (addr[12]) begin
                // 0x1000-0x1FFF: Tile RAM reads (return 32-bit word = two cells)
                // Actual read data comes from BRAM port A — return 0 here,
                // the real tile read is handled in the top level via BRAM port A.
                decode_read_word = 32'd0;
            end else
            case (addr[10:0])
                // 0x000-0x0FF: Identity, control, config, status, LPDDR layout
                11'h000: decode_read_word = CORE_ID;
                11'h004: decode_read_word = ABI_VERSION;
                11'h008: decode_read_word = core_status;
                11'h00C: decode_read_word = CORE_CAPS;
                11'h010: decode_read_word = reg_core_ctrl;
                11'h020: decode_read_word = reg_cfg0;
                11'h024: decode_read_word = reg_cfg1;
                11'h028: decode_read_word = {22'd0, cpu_pll_locked, cpu_reconfig_busy, 1'b0, cpu_speed_ack, 1'b0, reg_cpu_speed};
                11'h02C: decode_read_word = {4'd0, cpu_clock_rate};
                11'h030: decode_read_word = {30'd0, reg_video_mode};
                11'h040: decode_read_word = reg_input_p1;
                11'h044: decode_read_word = reg_input_p2;
                11'h048: decode_read_word = reg_input_p1_raw;
                11'h050: decode_read_word = {30'd0, ps2_mouse_full, ps2_kbd_full};
                11'h054: decode_read_word = {31'd0, ps2_mouse_full};
                11'h058: decode_read_word = {ps2_mouse_dbg_sys_hb[2:0], ps2_mouse_dbg_reset, ps2_mouse_dbg_clk_alive[3:0], ps2_mouse_dbg_last_cmd, ps2_mouse_dbg_resp_count, ps2_mouse_dbg_cmd_count};
                11'h060: decode_read_word = {28'd0, video_enable, hdmi_ready_s, pll_locked_s, core_reset};
                11'h064: decode_read_word = {28'd0, boot_mode, audio_enable, video_enable};
                11'h068: decode_read_word = {27'd0, bootblob_present, vgabios_present, bios_present, lpddr_layout_valid, lpddr_enable};
                11'h06C: decode_read_word = mem_status;
                11'h070: decode_read_word = mem_service_status;
                11'h074: decode_read_word = mem_request_count;
                11'h078: decode_read_word = mem_completion_count;
                11'h07C: decode_read_word = mem_service_error_count;
                11'h080: decode_read_word = reg_lpddr_base_lo;
                11'h084: decode_read_word = reg_lpddr_base_hi;
                11'h088: decode_read_word = reg_lpddr_size;
                11'h090: decode_read_word = reg_lowmem_offset;
                11'h094: decode_read_word = reg_lowmem_size;
                11'h098: decode_read_word = reg_himem_offset;
                11'h09C: decode_read_word = reg_himem_size;
                11'h0A0: decode_read_word = reg_bios_offset;
                11'h0A4: decode_read_word = reg_bios_size;
                11'h0A8: decode_read_word = reg_vgabios_offset;
                11'h0AC: decode_read_word = reg_vgabios_size;
                11'h0B0: decode_read_word = reg_bootblob_offset;
                11'h0B4: decode_read_word = reg_bootblob_size;
                11'h0C0: decode_read_word = lowmem_abs_base[31:0];
                11'h0C4: decode_read_word = lowmem_abs_base[63:32];
                11'h0C8: decode_read_word = himem_abs_base[31:0];
                11'h0CC: decode_read_word = himem_abs_base[63:32];
                11'h0D0: decode_read_word = bios_abs_base[31:0];
                11'h0D4: decode_read_word = bios_abs_base[63:32];
                11'h0D8: decode_read_word = vgabios_abs_base[31:0];
                11'h0DC: decode_read_word = vgabios_abs_base[63:32];
                11'h0E0: decode_read_word = bootblob_abs_base[31:0];
                11'h0E4: decode_read_word = bootblob_abs_base[63:32];
                11'h0E8: decode_read_word = mem_error_code;
                // 0x0F0-0x0F4: DS2 wired controller (shared platform ABI)
                //   0x0F0 DS2_STATUS:  [0]=connected, [1]=error
                //   0x0F4 DS2_BUTTONS: RetroDE joy bitmap (active-high)
                11'h0F0: decode_read_word = {24'd0, 4'd0, 2'd0, ds2_error, ds2_connected};
                11'h0F4: decode_read_word = ds2_buttons;
                // 0x100-0x113: Loader registers
                11'h100: decode_read_word = reg_loader_addr;
                11'h104: decode_read_word = reg_loader_wdata;
                11'h108: decode_read_word = {24'd0, loader_debug_sync2, loader_suppress_sticky, loader_rd_pending, emif_cal_done_s, loader_pending};
                11'h110: decode_read_word = loader_rdata_lat;
                // 0x200-0x210: IDE management registers
                11'h200: decode_read_word = reg_mgmt_addr;
                11'h208: decode_read_word = {21'd0, fdd_req_sync2, ide1_req_sync2, ide0_req_sync2, 1'b0, mgmt_rd_pending, mgmt_wr_pending};
                11'h210: decode_read_word = {16'd0, reg_mgmt_rdata_lat};
                // 0x300-0x370: Diagnostics
                11'h300: decode_read_word = frame_counter;
                11'h304: decode_read_word = audio_counter;
                11'h308: decode_read_word = mem_status;
                11'h30C: decode_read_word = mem_error_code;
                11'h310: decode_read_word = mem_service_status;
                11'h314: decode_read_word = mem_request_count;
                11'h318: decode_read_word = mem_completion_count;
                11'h31C: decode_read_word = mem_service_error_count;
                11'h320: decode_read_word = bridge_req_count;
                11'h324: decode_read_word = bridge_done_count;
                11'h328: decode_read_word = {29'd0, bridge_axi_state};
                11'h32C: decode_read_word = {24'd0,
                            first_rd_seen_sync[1], ddram_busy_sync[1], 2'd0,
                            rst_deasserted_sync[1], pll_locked_s,
                            reg_core_ctrl[1], reg_core_ctrl[0]};
                11'h330: decode_read_word = cpu_rd_count;
                11'h334: decode_read_word = cpu_we_count;
                11'h338: decode_read_word = cpu_first_rd_addr;
                11'h33C: decode_read_word = cpu_pipeline_state;
                11'h340: decode_read_word = cpu_prefetch_detail;
                11'h344: decode_read_word = vga_capture_debug;
                11'h348: decode_read_word = vga_engine_debug;
                11'h34C: decode_read_word = {28'd0, arb_rd_grant, arb_wr_grant};
                11'h350: decode_read_word = fdd_debug;
                11'h354: decode_read_word = dma_debug;
                11'h358: decode_read_word = dma_cur_debug;
                11'h35C: decode_read_word = dma_base_debug;
                11'h360: decode_read_word = dma_cfg_debug;
                11'h364: decode_read_word = dma_trace0_debug;
                11'h368: decode_read_word = dma_trace1_debug;
                11'h36C: decode_read_word = dma_trace2_debug;
                11'h370: decode_read_word = dma_trace3_debug;
                11'h374: decode_read_word = smc_debug;
                11'h378: decode_read_word = ud_decoder_debug;
                11'h37C: decode_read_word = exc_last_debug;
                11'h380: decode_read_word = branch_04f0_debug;
                11'h384: decode_read_word = last_branch_debug;
                // 0x390-0x3AC: PLL raw read/write interface
                11'h390: decode_read_word = {21'd0, reg_pll_raw_addr};
                11'h394: decode_read_word = reg_pll_raw_data;
                11'h398: decode_read_word = 32'd0;  // WR trigger (write-only)
                11'h39C: decode_read_word = 32'd0;  // RD trigger (write-only)
                11'h3A0: decode_read_word = pll_stream_0;
                11'h3A4: decode_read_word = pll_stream_1;
                11'h3A8: decode_read_word = pll_stream_2;
                11'h3AC: decode_read_word = pll_stream_3;
                // 0x3B0-0x3B8: PLL write-path debug
                11'h3B0: decode_read_word = pll_dbg_wr_info;
                11'h3B4: decode_read_word = pll_dbg_wr_data_lo;
                11'h3B8: decode_read_word = pll_dbg_wr_data_hi;
                // 0x3C0-0x3CC: DMA channel 1 (Sound Blaster) debug
                11'h3C0: decode_read_word = dma1_debug;
                11'h3C4: decode_read_word = dma1_cur_debug;
                11'h3C8: decode_read_word = dma1_base_debug;
                11'h3CC: decode_read_word = dma1_cfg_debug;
                // 0x3D0-0x3D4: Sound Blaster DSP debug
                11'h3D0: decode_read_word = dsp_state_debug;
                11'h3D4: decode_read_word = dsp_dma_debug;
                // 0x3D8: Scaler diagnostic state
                11'h3D8: decode_read_word = scaler_state_debug;
                // 0x400-0x414: OSD registers
                11'h400: decode_read_word = reg_osd_ctrl;
                11'h404: decode_read_word = {19'd0, osd_cursor_row, 7'd0, osd_active};
                11'h408: decode_read_word = reg_osd_trigger;
                11'h410: decode_read_word = reg_osd_cfg0;
                11'h414: decode_read_word = reg_osd_cfg1;
                default: decode_read_word = 32'd0;
            endcase
        end
    endfunction

    typedef enum logic [1:0] {
        WR_IDLE,
        WR_WAIT_DATA,
        WR_RESP
    } wr_state_t;

    wr_state_t wr_state;
    logic [3:0]  wr_id;
    logic [20:0] wr_addr;
    logic [1:0]  wr_lane;
    logic        wr_unsupported_r;

    wire wr_unsupported = (s_axi_awlen != 8'd0) ||
                          (s_axi_awsize != 3'b010) ||
                          (s_axi_awburst != 2'b01) ||
                          s_axi_awlock;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            wr_state      <= WR_IDLE;
            wr_id         <= 4'd0;
            wr_addr       <= 21'd0;
            wr_lane       <= 2'd0;
            wr_unsupported_r <= 1'b0;
            s_axi_awready <= 1'b1;
            s_axi_wready  <= 1'b0;
            s_axi_bvalid  <= 1'b0;
            s_axi_bid     <= 4'd0;
            s_axi_bresp   <= 2'b00;

            reg_core_ctrl <= 32'd0;
            reg_cfg0      <= 32'h00000001;
            reg_cfg1      <= 32'd0;
            reg_input_p1  <= 32'd0;
            reg_input_p2  <= 32'd0;
            reg_input_p1_raw <= 32'd0;
            reg_lpddr_base_lo <= 32'd0;
            reg_lpddr_base_hi <= 32'd0;
            reg_lpddr_size    <= 32'd0;
            reg_lowmem_offset <= 32'd0;
            reg_lowmem_size   <= 32'd0;
            reg_himem_offset  <= 32'd0;
            reg_himem_size    <= 32'd0;
            reg_bios_offset   <= 32'd0;
            reg_bios_size     <= 32'd0;
            reg_vgabios_offset <= 32'd0;
            reg_vgabios_size   <= 32'd0;
            reg_bootblob_offset <= 32'd0;
            reg_bootblob_size   <= 32'd0;
            reg_loader_addr     <= 32'd0;
            reg_loader_addr_lat <= 30'd0;
            loader_wr_toggle       <= 1'b0;
            loader_rd_toggle       <= 1'b0;
            loader_suppress_sticky <= 1'b0;
            reg_mgmt_addr     <= 32'd0;
            // NOTE: mgmt_wr_toggle and mgmt_rd_toggle are intentionally NOT
            // reset here. Zeroing them breaks parity with the CDC-side ack
            // toggles (which are also preserved), causing permanent wr_pending.
            mgmt_addr_out     <= 16'd0;
            mgmt_wdata_out    <= 16'd0;
            ps2_kbd_wr        <= 1'b0;
            ps2_kbd_wdata     <= 8'd0;
            ps2_mouse_wr      <= 1'b0;
            ps2_mouse_wdata   <= 8'd0;
            reg_osd_ctrl      <= 32'd0;
            reg_osd_cfg0      <= 32'd0;
            reg_osd_cfg1      <= 32'd0;
            reg_osd_trigger   <= 32'd0;
            tile_wr_en        <= 1'b0;
            tile_wr_addr      <= 10'd0;
            tile_wr_data      <= 32'd0;
            smc_dbg_clear     <= 1'b0;
            ud_dbg_clear      <= 1'b0;
            exc_dbg_clear     <= 1'b0;
            branch_dbg_clear  <= 1'b0;
            reg_pll_raw_wr_trig <= 1'b0;
            reg_pll_raw_rd_trig <= 1'b0;
            h2f_reset_prev      <= 1'b0;
        end else begin
            ps2_kbd_wr   <= 1'b0;
            ps2_mouse_wr <= 1'b0;
            tile_wr_en   <= 1'b0;
            smc_dbg_clear <= 1'b0;
            ud_dbg_clear  <= 1'b0;
            exc_dbg_clear <= 1'b0;
            branch_dbg_clear <= 1'b0;
            reg_pll_raw_wr_trig <= 1'b0;
            reg_pll_raw_rd_trig <= 1'b0;
            h2f_reset_prev <= h2f_reset;

            // h2f_reset rising edge → flip speed toggle once (force turbo)
            if (h2f_reset && !h2f_reset_prev)
                reg_cpu_speed_toggle <= ~reg_cpu_speed_toggle;

            // OSD trigger capture: FSM sets pending bits, HPS clears via W1C
            if (osd_act_select) begin
                reg_osd_trigger[4]   <= 1'b1;
                reg_osd_trigger[12:8] <= osd_cursor_row;
            end
            if (osd_act_back)
                reg_osd_trigger[5] <= 1'b1;
            if (osd_act_scroll_down)
                reg_osd_trigger[6] <= 1'b1;
            if (osd_act_scroll_up)
                reg_osd_trigger[7] <= 1'b1;

            if (h2f_reset) begin
                reg_core_ctrl <= 32'd0;
                reg_cfg0      <= 32'h00000001;
                reg_cfg1      <= 32'd0;
                reg_input_p1  <= 32'd0;
                reg_input_p2  <= 32'd0;
                reg_input_p1_raw <= 32'd0;
                reg_lpddr_base_lo <= 32'd0;
                reg_lpddr_base_hi <= 32'd0;
                reg_lpddr_size    <= 32'd0;
                reg_lowmem_offset <= 32'd0;
                reg_lowmem_size   <= 32'd0;
                reg_himem_offset  <= 32'd0;
                reg_himem_size    <= 32'd0;
                reg_bios_offset   <= 32'd0;
                reg_bios_size     <= 32'd0;
                reg_vgabios_offset <= 32'd0;
                reg_vgabios_size   <= 32'd0;
                reg_bootblob_offset <= 32'd0;
                reg_bootblob_size   <= 32'd0;
                reg_loader_addr     <= 32'd0;
                reg_loader_addr_lat <= 30'd0;
                loader_wr_toggle       <= 1'b0;
                loader_rd_toggle       <= 1'b0;
                loader_suppress_sticky <= 1'b0;
                reg_mgmt_addr     <= 32'd0;
                // NOTE: mgmt_wr_toggle and mgmt_rd_toggle preserved (see above)
                mgmt_addr_out     <= 16'd0;
                mgmt_wdata_out    <= 16'd0;
                ps2_kbd_wr        <= 1'b0;
                ps2_kbd_wdata     <= 8'd0;
                ps2_mouse_wr      <= 1'b0;
                ps2_mouse_wdata   <= 8'd0;
                reg_osd_ctrl      <= 32'd0;
                reg_osd_cfg0      <= 32'd0;
                reg_osd_cfg1      <= 32'd0;
                reg_osd_trigger   <= 32'd0;
                reg_video_mode    <= 2'd1;   // default: 1080p
                reg_cpu_speed     <= 3'd0;   // default: Turbo (90 MHz)
                // NOTE: toggle NOT flipped here (h2f_reset is level, would oscillate).
                // Edge-detected h2f_reset rising flips it once — see h2f_reset_edge below.
                reg_pll_raw_addr    <= 11'd0;
                reg_pll_raw_data    <= 32'd0;
                reg_pll_raw_wr_trig <= 1'b0;
                reg_pll_raw_rd_trig <= 1'b0;
            end

            case (wr_state)
                WR_IDLE: begin
                    s_axi_awready <= 1'b1;
                    s_axi_wready  <= 1'b0;
                    if (s_axi_awvalid) begin
                        wr_id         <= s_axi_awid;
                        wr_addr       <= s_axi_awaddr[20:0];
                        wr_lane       <= s_axi_awaddr[3:2];
                        wr_unsupported_r <= wr_unsupported;
                        s_axi_awready <= 1'b0;
                        s_axi_wready  <= 1'b1;
                        wr_state      <= WR_WAIT_DATA;
                    end
                end

                WR_WAIT_DATA: begin
                    if (s_axi_wvalid) begin
                        s_axi_wready <= 1'b0;
                        s_axi_bid    <= wr_id;
                        s_axi_bresp  <= (wr_unsupported_r || (s_axi_wstrb != expected_wstrb_for_lane(wr_lane))) ? 2'b10 : 2'b00;
                        s_axi_bvalid <= 1'b1;

                        if (!wr_unsupported_r && (s_axi_wstrb == expected_wstrb_for_lane(wr_lane))) begin
                            if (wr_addr[12]) begin
                                // 0x1000-0x1FFF: Tile RAM (1024 × 32-bit words = 2048 × 16-bit cells)
                                tile_wr_addr <= wr_addr[11:2];
                                tile_wr_data <= extract_wdata(s_axi_wdata, wr_lane);
                                tile_wr_en   <= 1'b1;
                            end else begin
                            case (wr_addr[10:0])
                                11'h010: reg_core_ctrl <= extract_wdata(s_axi_wdata, wr_lane) & 32'h00000003;
                                11'h020: reg_cfg0      <= extract_wdata(s_axi_wdata, wr_lane) & 32'h000000FF;
                                11'h024: reg_cfg1      <= extract_wdata(s_axi_wdata, wr_lane) & 32'h0000001F;
                                11'h028: begin
                                    // Reject speed writes while transition in progress
                                    if (!cpu_reconfig_busy) begin
                                        reg_cpu_speed <= extract_wdata(s_axi_wdata, wr_lane) & 32'h00000007;
                                        reg_cpu_speed_toggle <= ~reg_cpu_speed_toggle;
                                    end
                                end
                                11'h030: reg_video_mode <= extract_wdata(s_axi_wdata, wr_lane) & 32'h00000003;
                                11'h040: reg_input_p1  <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h044: reg_input_p2  <= extract_wdata(s_axi_wdata, wr_lane);
                                // 0x390-0x39C: PLL raw read/write
                                11'h390: reg_pll_raw_addr <= extract_wdata(s_axi_wdata, wr_lane) & 32'h000007FF;
                                11'h394: reg_pll_raw_data <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h398: reg_pll_raw_wr_trig <= 1'b1;
                                11'h39C: reg_pll_raw_rd_trig <= 1'b1;
                                11'h048: reg_input_p1_raw <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h04C: begin
                                    if (!ps2_kbd_full) begin
                                        ps2_kbd_wdata <= extract_wdata(s_axi_wdata, wr_lane)[7:0];
                                        ps2_kbd_wr    <= 1'b1;
                                    end
                                end
                                11'h054: begin
                                    if (!ps2_mouse_full) begin
                                        ps2_mouse_wdata <= extract_wdata(s_axi_wdata, wr_lane)[7:0];
                                        ps2_mouse_wr    <= 1'b1;
                                    end
                                end
                                11'h080: reg_lpddr_base_lo <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h084: reg_lpddr_base_hi <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h088: reg_lpddr_size    <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h090: reg_lowmem_offset <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h094: reg_lowmem_size   <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h098: reg_himem_offset  <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h09C: reg_himem_size    <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h0A0: reg_bios_offset   <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h0A4: reg_bios_size     <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h0A8: reg_vgabios_offset <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h0AC: reg_vgabios_size   <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h0B0: reg_bootblob_offset <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h0B4: reg_bootblob_size   <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h100: begin
                                    reg_loader_addr     <= extract_wdata(s_axi_wdata, wr_lane);
                                    reg_loader_addr_lat <= extract_wdata(s_axi_wdata, wr_lane)[29:0];
                                end
                                11'h104: begin
                                    if (!rom_loaded) begin
                                        reg_loader_wdata    <= extract_wdata(s_axi_wdata, wr_lane);
                                        reg_loader_addr_lat <= reg_loader_addr[29:0];
                                        loader_wr_toggle    <= ~loader_wr_toggle;
                                        reg_loader_addr     <= reg_loader_addr + 32'd4;
                                    end else begin
                                        loader_suppress_sticky <= 1'b1;
                                    end
                                end
                                11'h10C: begin
                                    // Read trigger: always allowed (read-through arbiter
                                    // in emif_axi_mux handles runtime reads safely).
                                    // Writes remain gated by rom_loaded.
                                    reg_loader_addr_lat <= reg_loader_addr[29:0];
                                    loader_rd_toggle    <= ~loader_rd_toggle;
                                end
                                // 0x200-0x210: IDE management registers
                                11'h200: reg_mgmt_addr <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h204: begin
                                    if (!mgmt_wr_pending) begin
                                        mgmt_wdata_out   <= extract_wdata(s_axi_wdata, wr_lane)[15:0];
                                        mgmt_addr_out    <= reg_mgmt_addr[15:0];
                                        mgmt_wr_toggle   <= ~mgmt_wr_toggle;
                                    end
                                end
                                11'h20C: begin
                                    if (!mgmt_rd_pending) begin
                                        mgmt_addr_out    <= reg_mgmt_addr[15:0];
                                        mgmt_rd_toggle   <= ~mgmt_rd_toggle;
                                    end
                                end
                                // 0x400-0x414: OSD registers
                                11'h400: reg_osd_ctrl <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h408: begin
                                    // OSD_TRIGGER: W1C — writing 1 to a bit clears it
                                    reg_osd_trigger <= reg_osd_trigger & ~extract_wdata(s_axi_wdata, wr_lane);
                                end
                                11'h410: reg_osd_cfg0 <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h414: reg_osd_cfg1 <= extract_wdata(s_axi_wdata, wr_lane);
                                11'h374: smc_dbg_clear <= 1'b1;
                                11'h378: ud_dbg_clear  <= 1'b1;
                                11'h37C: exc_dbg_clear <= 1'b1;
                                11'h380: branch_dbg_clear <= 1'b1;
                                11'h384: branch_dbg_clear <= 1'b1;
                                default: begin end
                            endcase
                            end
                        end

                        wr_state <= WR_RESP;
                    end
                end

                WR_RESP: begin
                    if (s_axi_bready) begin
                        s_axi_bvalid  <= 1'b0;
                        s_axi_awready <= 1'b1;
                        wr_state      <= WR_IDLE;
                    end
                end

                default: begin
                    wr_state      <= WR_IDLE;
                    s_axi_awready <= 1'b1;
                    s_axi_wready  <= 1'b0;
                    s_axi_bvalid  <= 1'b0;
                end
            endcase

            // Read-to-clear: reading LOADER_STATUS clears sticky suppress bit
            // (loader_status_read is combinational from the read path, same clock)
            if (loader_status_read)
                loader_suppress_sticky <= 1'b0;
        end
    end

    typedef enum logic {
        RD_IDLE,
        RD_RESP
    } rd_state_t;

    rd_state_t rd_state;
    // Combinational: read of LOADER_STATUS detected (used by write block to clear sticky bit)
    wire loader_status_read = s_axi_arvalid && s_axi_arready && (s_axi_araddr[12:0] == 13'h108);

    wire rd_unsupported = (s_axi_arlen != 8'd0) ||
                          (s_axi_arsize != 3'b010) ||
                          (s_axi_arburst != 2'b01) ||
                          s_axi_arlock;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            rd_state      <= RD_IDLE;
            s_axi_arready <= 1'b1;
            s_axi_rvalid  <= 1'b0;
            s_axi_rid     <= 4'd0;
            s_axi_rdata   <= 128'd0;
            s_axi_rresp   <= 2'b00;
            s_axi_rlast   <= 1'b1;
        end else begin
            case (rd_state)
                RD_IDLE: begin
                    s_axi_arready <= 1'b1;
                    if (s_axi_arvalid) begin
                        s_axi_arready <= 1'b0;
                        s_axi_rid     <= s_axi_arid;
                        s_axi_rdata   <= place_rdata(decode_read_word(s_axi_araddr[20:0]), s_axi_araddr[3:2]);
                        s_axi_rresp   <= rd_unsupported ? 2'b10 : 2'b00;
                        s_axi_rvalid  <= 1'b1;
                        s_axi_rlast   <= 1'b1;
                        rd_state      <= RD_RESP;
                    end
                end

                RD_RESP: begin
                    if (s_axi_rready) begin
                        s_axi_rvalid  <= 1'b0;
                        s_axi_arready <= 1'b1;
                        rd_state      <= RD_IDLE;
                    end
                end

                default: begin
                    rd_state      <= RD_IDLE;
                    s_axi_arready <= 1'b1;
                    s_axi_rvalid  <= 1'b0;
                end
            endcase
        end
    end

endmodule
