# ============================================================================
# RetroDE ao486 - Timing Constraints
# ============================================================================

set_time_format -unit ns -decimal_places 3

derive_clock_uncertainty

# ============================================================================
# Reset synchronizers — async assert, synchronous deassert
# Use -nowarn since synthesis may optimize/rename these registers.
# ============================================================================
set_false_path -to [get_registers -nowarn {sys_rst_sync[0]}]
set_false_path -to [get_registers -nowarn {vid_rst_sync[0]}]
set_false_path -to [get_registers -nowarn {aud_rst_sync[0]}]
set_false_path -to [get_registers -nowarn {i2c_rst_sync[0]}]
set_false_path -to [get_registers -nowarn {ao486_rst_sync[0]}]
set_false_path -to [get_registers -nowarn {vga_rst_sync[0]}]
set_false_path -to [get_registers -nowarn {clk50_rst_sync[0]}]

# HDMI I2C block uses a slow fabric-generated clock
set_false_path -from [get_registers -nowarn {u_hdmi_i2c|*}]
set_false_path -to   [get_registers -nowarn {u_hdmi_i2c|*}]

# FPGA IO false paths
set_false_path -from [get_ports {KEY[*]}]
set_false_path -from [get_ports {SW[*]}]
set_false_path -to   [get_ports {LED[*]}]
set_false_path -from [get_ports {HDMI_I2C_SDA}]

# DS2 wired controller — slow SPI outputs, async input via 2-FF synchronizer
set_false_path -to [get_ports {GPIO_0_DS2_CLK GPIO_0_DS2_CMD GPIO_0_DS2_ATTN}]
set_false_path -to [get_registers {u_ds2|ds2_data_sync[0]}]

# Audio I2S outputs relative to forwarded MCLK
set_output_delay -clock {u_audio_pll|iopll_0_outclk0} -reference_pin [get_ports {HDMI_MCLK}] -max 3.0 [get_ports {HDMI_SCLK HDMI_LRCLK HDMI_I2S}]
set_output_delay -clock {u_audio_pll|iopll_0_outclk0} -reference_pin [get_ports {HDMI_MCLK}] -min -1.0 [get_ports {HDMI_SCLK HDMI_LRCLK HDMI_I2S}]

# ============================================================================
# Video clock domain (vid_clk from glitchless mux)
# ============================================================================
# vid_clk is muxed from outclk0 (148.5 MHz) or outclk1 (74.25 MHz).
# sys_clk is always outclk0. All cross-domain paths between sys_clk and
# vid_clk (when on outclk1) go through explicit CDC synchronizers in RTL.
# Bidirectional false paths between the two sys_pll output clocks:
set_false_path -from [get_clocks {u_sys_pll|iopll_0_outclk0}] -to [get_clocks {u_sys_pll|iopll_0_outclk1}]
set_false_path -from [get_clocks {u_sys_pll|iopll_0_outclk1}] -to [get_clocks {u_sys_pll|iopll_0_outclk0}]

# ao486_clk ↔ vid_clk: VGA capture dimension CDC, frame CDC, etc.
# (ao486_clk comes from the cpu_clk_pll mux, async to vid_clk)
set_false_path -from [get_clocks {u_cpu_clk_pll|iopll_0_outclk0}] -to [get_clocks {u_sys_pll|iopll_0_outclk1}]
set_false_path -from [get_clocks {u_cpu_clk_pll|iopll_0_outclk1}] -to [get_clocks {u_sys_pll|iopll_0_outclk1}]
set_false_path -from [get_clocks {u_cpu_clk_pll|iopll_0_outclk2}] -to [get_clocks {u_sys_pll|iopll_0_outclk1}]
set_false_path -from [get_clocks {u_cpu_clk_pll|iopll_0_outclk3}] -to [get_clocks {u_sys_pll|iopll_0_outclk1}]
set_false_path -from [get_clocks {u_sys_pll|iopll_0_outclk1}] -to [get_clocks {u_cpu_clk_pll|iopll_0_outclk0}]
set_false_path -from [get_clocks {u_sys_pll|iopll_0_outclk1}] -to [get_clocks {u_cpu_clk_pll|iopll_0_outclk1}]
set_false_path -from [get_clocks {u_sys_pll|iopll_0_outclk1}] -to [get_clocks {u_cpu_clk_pll|iopll_0_outclk2}]
set_false_path -from [get_clocks {u_sys_pll|iopll_0_outclk1}] -to [get_clocks {u_cpu_clk_pll|iopll_0_outclk3}]

# vid_clk ↔ emif_clk: stride CDC, prefetch mailbox CDC
set_false_path -from [get_clocks {u_sys_pll|iopll_0_outclk1}] -to [get_clocks {u_emif_lpddr4b|iopll|iopll_0_outclk0}]
set_false_path -from [get_clocks {u_emif_lpddr4b|iopll|iopll_0_outclk0}] -to [get_clocks {u_sys_pll|iopll_0_outclk1}]

# ============================================================================
# Mode switch sequencer CDC synchronizer endpoints
# ============================================================================
# These are intentional async crossings with 2-stage synchronizers.
# sys_clk → CLOCK2_50: bridge video mode register → mode switch FSM
set_false_path -to [get_registers -nowarn {vmode_sync1[*]}]
# CLOCK2_50 → vid_clk: mode switch reload toggle
set_false_path -to [get_registers -nowarn {msw_reload_sync[0]}]
# CLOCK2_50 → vid_clk: output_mode → mode config LUT
set_false_path -to [get_registers -nowarn {output_mode_vid1[*]}]

# HDMI outputs — false path since HDMI_TX_CLK is the forwarded vid_clk
set_false_path -to [get_ports {HDMI_TX_D[*] HDMI_TX_DE HDMI_TX_HS HDMI_TX_VS}]

# Forwarded clocks are outputs, not data
set_false_path -to [get_ports {HDMI_TX_CLK}]
set_false_path -to [get_ports {HDMI_MCLK}]

# HPS bridge CDC synchronizers
set_false_path -to [get_registers -nowarn {u_hps_bridge|pll_locked_sync[0]}]
set_false_path -to [get_registers -nowarn {u_hps_bridge|hdmi_ready_sync[0]}]
set_false_path -to [get_registers -nowarn {u_hps_bridge|loader_done_sync[0]}]
set_false_path -to [get_registers -nowarn {u_hps_bridge|emif_cal_sync[0]}]
set_false_path -to [get_registers -nowarn {u_hps_bridge|rst_deasserted_sync[0]}]
set_false_path -to [get_registers -nowarn {u_hps_bridge|first_rd_seen_sync[0]}]
set_false_path -to [get_registers -nowarn {u_hps_bridge|ddram_busy_sync[0]}]

# EMIF mux select CDC (rom_loaded → emif_clk)
set_false_path -to [get_registers -nowarn {rom_loaded_emif_sync[0]}]

# Loader write CDC (sys_clk → emif_clk toggle synchronizer)
set_false_path -from [get_registers -nowarn {u_hps_bridge|loader_wr_toggle}] \
               -to   [get_registers -nowarn {u_lpddr4b_loader|wr_sync[0]}]
set_false_path -from [get_registers -nowarn {u_hps_bridge|reg_loader_addr_lat[*]}] \
               -to   [get_registers -nowarn {u_lpddr4b_loader|lat_addr[*]}]
set_false_path -from [get_registers -nowarn {u_hps_bridge|reg_loader_wdata[*]}] \
               -to   [get_registers -nowarn {u_lpddr4b_loader|lat_wdata[*]}]

# Loader read CDC (sys_clk → emif_clk toggle synchronizer)
set_false_path -from [get_registers -nowarn {u_hps_bridge|loader_rd_toggle}] \
               -to   [get_registers -nowarn {u_lpddr4b_loader|rd_sync[0]}]

# Loader write done feedback (emif_clk → sys_clk)
set_false_path -from [get_registers -nowarn {u_lpddr4b_loader|loader_done_toggle}] \
               -to   [get_registers -nowarn {u_hps_bridge|loader_done_sync[0]}]

# Loader read done feedback (emif_clk → sys_clk)
set_false_path -from [get_registers -nowarn {u_lpddr4b_loader|loader_rd_done_toggle}] \
               -to   [get_registers -nowarn {u_hps_bridge|loader_rd_done_sync[0]}]
set_false_path -from [get_registers -nowarn {u_lpddr4b_loader|loader_rdata[*]}] \
               -to   [get_registers -nowarn {u_hps_bridge|loader_rdata_lat[*]}]

# ============================================================================
# Clock groups — all three fabric PLLs are asynchronous to each other.
# Each PLL group includes its output AND its internal ref_clk so Quartus
# does not trace back through the shared CLOCK2_50 source.
# ============================================================================
set_clock_groups -asynchronous \
    -group [get_clocks {u_ao486_pll|iopll_0_outclk0 \
                        u_ao486_pll|iopll_0_m_cnt_clk \
                        u_ao486_pll|iopll_0_n_cnt_clk \
                        u_ao486_pll|iopll_0|tennm_ph2_iopll|ref_clk0}] \
    -group [get_clocks -nowarn {u_ao486_pll|iopll_0_outclk4}] \
    -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk0 \
                                u_cpu_clk_pll|iopll_0_outclk1 \
                                u_cpu_clk_pll|iopll_0_outclk2 \
                                u_cpu_clk_pll|iopll_0_outclk3 \
                                u_cpu_clk_pll|iopll_0_m_cnt_clk \
                                u_cpu_clk_pll|iopll_0_n_cnt_clk \
                                u_cpu_clk_pll|iopll_0|tennm_ph2_iopll|ref_clk0}] \
    -group [get_clocks {u_sys_pll|iopll_0_outclk0 \
                        u_sys_pll|iopll_0_refclk \
                        u_sys_pll|iopll_0_m_cnt_clk \
                        u_sys_pll|iopll_0_n_cnt_clk \
                        u_sys_pll|iopll_0|tennm_ph2_iopll|ref_clk0}] \
    -group [get_clocks {u_audio_pll|iopll_0_outclk0 \
                        u_audio_pll|iopll_0_m_cnt_clk \
                        u_audio_pll|iopll_0_n_cnt_clk \
                        u_audio_pll|iopll_0|tennm_ph2_iopll|ref_clk0}]

# FPGA LPDDR4B EMIF clocks are asynchronous to all fabric PLLs
set emif_clk_names [get_clocks -nowarn {u_emif_lpddr4b|*}]
if {[get_collection_size $emif_clk_names] > 0} {
    set_clock_groups -asynchronous \
        -group $emif_clk_names \
        -group [get_clocks {u_ao486_pll|iopll_0_outclk0}] \
        -group [get_clocks -nowarn {u_ao486_pll|iopll_0_outclk4}] \
        -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk0 \
                                    u_cpu_clk_pll|iopll_0_outclk1 \
                                    u_cpu_clk_pll|iopll_0_outclk2 \
                                    u_cpu_clk_pll|iopll_0_outclk3}] \
        -group [get_clocks {u_sys_pll|iopll_0_outclk0}] \
        -group [get_clocks {u_audio_pll|iopll_0_outclk0}]
}

# HPS clocks are asynchronous to each fabric PLL group (keep groups separate)
set hps_clk_names {hps_internal_osc l4_main_clk_src l4_mp_clk_src l4_sp_clk_src l4_sys_free_clk cs_at_clk cs_pdbg_clk cs_trace_clk_src hps_pll_c2_clk_src hps_pll_c2_clk}
set hps_clks_found [get_clocks -nowarn $hps_clk_names]
if {[get_collection_size $hps_clks_found] > 0} {
    set_clock_groups -asynchronous \
        -group $hps_clks_found \
        -group [get_clocks {u_ao486_pll|iopll_0_outclk0}] \
        -group [get_clocks -nowarn {u_ao486_pll|iopll_0_outclk4}] \
        -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk0 \
                                    u_cpu_clk_pll|iopll_0_outclk1 \
                                    u_cpu_clk_pll|iopll_0_outclk2 \
                                    u_cpu_clk_pll|iopll_0_outclk3}] \
        -group [get_clocks {u_sys_pll|iopll_0_outclk0}] \
        -group [get_clocks {u_audio_pll|iopll_0_outclk0}]
}

# ============================================================================
# ao486 audio CDC — cdc_vector_handshake in sound.v
# Paths from ao486_clk → audio_mclk through the CDC module
# ============================================================================
set_false_path -from [get_registers -nowarn {ao486_sys|sound|audio_cdc|*}] \
               -to   [get_registers -nowarn {ao486_sys|sound|audio_cdc|new_value_sync|sync_regs[0][*]}]
set_false_path -from [get_registers -nowarn {ao486_sys|sound|audio_cdc|data_hold_clk_in[*]}] \
               -to   [get_registers -nowarn {ao486_sys|sound|audio_cdc|data_out[*]}]

# ao486 UART/MPU baud clocks use async FIFOs relative to the CPU core clock.
# CPU clock now comes from cpu_clk_pll (any of 4 outputs via mux).
set_false_path -from [get_clocks {u_ao486_pll|iopll_0_outclk0}] \
               -to   [get_clocks {u_ao486_pll|iopll_0_outclk1 \
                                  u_ao486_pll|iopll_0_outclk2 \
                                  u_ao486_pll|iopll_0_outclk3}]
set_false_path -from [get_clocks {u_ao486_pll|iopll_0_outclk1 \
                                  u_ao486_pll|iopll_0_outclk2 \
                                  u_ao486_pll|iopll_0_outclk3}] \
               -to   [get_clocks {u_ao486_pll|iopll_0_outclk0}]
# CPU clock PLL outputs ↔ UART/MPU baud clocks (async FIFOs)
set_false_path -from [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk0 \
                                          u_cpu_clk_pll|iopll_0_outclk1 \
                                          u_cpu_clk_pll|iopll_0_outclk2 \
                                          u_cpu_clk_pll|iopll_0_outclk3}] \
               -to   [get_clocks {u_ao486_pll|iopll_0_outclk1 \
                                  u_ao486_pll|iopll_0_outclk2 \
                                  u_ao486_pll|iopll_0_outclk3}]
set_false_path -from [get_clocks {u_ao486_pll|iopll_0_outclk1 \
                                  u_ao486_pll|iopll_0_outclk2 \
                                  u_ao486_pll|iopll_0_outclk3}] \
               -to   [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk0 \
                                          u_cpu_clk_pll|iopll_0_outclk1 \
                                          u_cpu_clk_pll|iopll_0_outclk2 \
                                          u_cpu_clk_pll|iopll_0_outclk3}]

# UART async FIFOs — first-stage pointer/reset synchronizers
set_false_path -to [get_registers -nowarn {*|add_WR_RS_meta[*]}]
set_false_path -to [get_registers -nowarn {*|add_RD_WS_meta[*]}]
set_false_path -to [get_registers -nowarn {*|add_RD_WSw_meta[*]}]
set_false_path -to [get_registers -nowarn {*|srst_r_meta}]
set_false_path -to [get_registers -nowarn {*|srst_w_meta}]
set_false_path -to [get_registers -nowarn {*|isrst_w_meta}]
set_false_path -to [get_registers -nowarn {*|isrst_r_meta}]

# ao486_reset deasserts asynchronously into the UART peripheral clocks.
set_false_path -from [get_registers -nowarn {ao486_rst_sync[*]}] \
               -to   [get_registers -nowarn {ao486_sys|uart1|uart_16550|* \
                                             ao486_sys|uart2|uart_16550|* \
                                             ao486_sys|mpu|uart_16550|*}]

# PC speaker synchronizer (ao486_clk → audio_mclk)
set_false_path -to [get_registers -nowarn {spk_sync[0]}]

# VGA-to-HDMI scan converter — dual-clock frame buffer CDC
set_false_path -from [get_registers -nowarn {u_vga_to_hdmi|wr_width[*]}] \
               -to   [get_registers -nowarn {u_vga_to_hdmi|width_sync1[*]}]

# DDR bridge CDC synchronizers (ao486_clk ↔ emif_clk)
# These are toggle/gray-code synchronizers inside ddram_axi_bridge.sv.
set_false_path -to [get_registers -nowarn {*ddram_axi_bridge*|req_sync[0]}]
set_false_path -to [get_registers -nowarn {*ddram_axi_bridge*|ack_sync[0]}]
set_false_path -to [get_registers -nowarn {*ddram_axi_bridge*|done_sync[0]}]
set_false_path -to [get_registers -nowarn {*ddram_axi_bridge*|fifo_wr_ptr_gray_sync1[*]}]
set_false_path -to [get_registers -nowarn {*ddram_axi_bridge*|fifo_rd_ptr_gray_sync1[*]}]

# ============================================================================
# CPU speed control — selectable system clock via glitchless mux
# Speed controller runs on CLOCK2_50; ao486 domain on muxed clock
# ============================================================================

# CPU clock PLL — all 4 outputs are logically exclusive (only one active via mux)
set_clock_groups -logically_exclusive \
    -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk0}] \
    -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk1}] \
    -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk2}] \
    -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk3}]

# CPU clock PLL is asynchronous to all other PLLs
set_clock_groups -asynchronous \
    -group [get_clocks -nowarn {u_cpu_clk_pll|iopll_0_outclk0 \
                                u_cpu_clk_pll|iopll_0_outclk1 \
                                u_cpu_clk_pll|iopll_0_outclk2 \
                                u_cpu_clk_pll|iopll_0_outclk3 \
                                u_cpu_clk_pll|iopll_0_m_cnt_clk \
                                u_cpu_clk_pll|iopll_0_n_cnt_clk \
                                u_cpu_clk_pll|iopll_0|tennm_ph2_iopll|ref_clk0}] \
    -group [get_clocks {u_sys_pll|iopll_0_outclk0}] \
    -group [get_clocks {u_audio_pll|iopll_0_outclk0}]

# Glitchless clock mux synchronizer false paths
set_false_path -to [get_registers -nowarn {u_cpu_clkmux|u_sync*|din_s1}]
set_false_path -to [get_registers -nowarn {u_cpu_clkmux|dly*}]

# sys_clk → CLOCK2_50: speed request toggle + data into governor (both 2-stage synced)
set_false_path -to [get_registers -nowarn {u_speed_ctrl|toggle_sync1}]
set_false_path -to [get_registers -nowarn {u_speed_ctrl|data_sync1[*]}]

# CLOCK2_50 → sys_clk: status signals to bridge (2-stage sync in top-level)
set_false_path -to [get_registers -nowarn {speed_ack_sys1[*]}]
set_false_path -to [get_registers -nowarn {reconfig_busy_sys1}]
set_false_path -to [get_registers -nowarn {pll_locked_sys1}]
set_false_path -to [get_registers -nowarn {clock_rate_sys1[*]}]

# CLOCK2_50 → ao486_clk: clock_rate and cache policy (quasi-static, stable during reset)
set_false_path -to [get_registers -nowarn {clock_rate_ao486[*]}]
set_false_path -to [get_registers -nowarn {l1_disable_ao486}]
set_false_path -to [get_registers -nowarn {l2_disable_ao486}]
