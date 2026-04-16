// cpu_speed_ctrl.sv — CPU speed preset manager (selectable system clock)
//
// Receives speed preset index from HPS bridge, selects the corresponding
// PLL output via glitchless clock mux, sets cache policy, and asserts a
// controlled ao486/system reset during the transition.
//
// Runs on CLOCK2_50 (stable 50 MHz reference), NOT on ao486_clk which is
// being switched. Reset comes from ninit_done (FPGA init), NOT from the
// ao486 reset chain this module drives.

module cpu_speed_ctrl (
    input  logic        clk_stable,         // CLOCK2_50 (50 MHz, always present)
    input  logic        reset_n,            // ~ninit_done

    // HPS request (sys_clk domain, CDC'd internally via toggle)
    input  logic [2:0]  speed_req,
    input  logic        speed_req_toggle,

    // Status (clk_stable domain, CDC'd to sys_clk externally)
    output logic [2:0]  speed_ack,
    output logic        reconfig_busy,
    output logic [27:0] cur_clock_rate,

    // Clock mux control
    output logic [1:0]  clk_sel,

    // Cache policy (active during reset, stable before ao486 starts)
    output logic        cur_l1_disable,
    output logic        cur_l2_disable,

    // Reset control (feeds ao486/system reset chain, NOT VGA)
    output logic        speed_change_reset
);

// ----------------------------------------------------------------
// Preset table
// ----------------------------------------------------------------
// Index | clk_sel | Rate        | L1  | L2  | Label
//   0   | 2'b00   | 90 MHz      | on  | on  | Turbo
//   1   | 2'b11   | 15 MHz      | on  | on  | Slow
//   2   | 2'b10   | 30 MHz      | on  | on  | Medium
//   3   | 2'b01   | 56.25 MHz   | on  | on  | Fast
//  4-7  | 2'b00   | 90 MHz      | on  | on  | (reserved → Turbo)
// Caches stay ON at all speeds — clock ratio alone provides slowdown.
// LPDDR4 DDR latency makes cache-off impractical (40-250x penalty).

function automatic logic [1:0] preset_clksel(input logic [2:0] idx);
    case (idx)
        3'd0:    preset_clksel = 2'b00;  // 90 MHz
        3'd1:    preset_clksel = 2'b11;  // 15 MHz
        3'd2:    preset_clksel = 2'b10;  // 30 MHz
        3'd3:    preset_clksel = 2'b01;  // 56.25 MHz
        default: preset_clksel = 2'b00;  // reserved → 90 MHz
    endcase
endfunction

function automatic logic [27:0] preset_rate(input logic [2:0] idx);
    case (idx)
        3'd0:    preset_rate = 28'd90_000_000;
        3'd1:    preset_rate = 28'd15_000_000;
        3'd2:    preset_rate = 28'd30_000_000;
        3'd3:    preset_rate = 28'd56_250_000;
        default: preset_rate = 28'd90_000_000;
    endcase
endfunction

function automatic logic [1:0] preset_cache(input logic [2:0] idx);
    // Returns {l2_disable, l1_disable}
    // All presets keep caches ON — the clock ratio alone provides the
    // correct slowdown. Disabling caches with LPDDR4 DDR causes 40-250x
    // slowdown instead of the intended clock ratio due to fixed DDR latency.
    case (idx)
        default: preset_cache = 2'b00;  // all presets: L1 on, L2 on
    endcase
endfunction

// ----------------------------------------------------------------
// CDC for speed_req (sys_clk → clk_stable)
// Toggle handshake with synchronized data bus.
// The bridge writes reg_cpu_speed and flips toggle in the same sys_clk
// cycle. We synchronize BOTH the toggle and the data bus independently.
// After detecting the toggle edge, we wait 2 more cycles for the data
// synchronizer to settle before latching.
// ----------------------------------------------------------------
logic toggle_sync1 = 1'b0, toggle_sync2 = 1'b0, toggle_prev = 1'b0;
(* preserve *) logic [2:0] data_sync1 = 3'd0, data_sync2 = 3'd0;
logic [2:0] req_latched = 3'd0;
logic       req_pending = 1'b0;
logic [1:0] edge_delay = 2'd0;  // wait counter after toggle edge

always_ff @(posedge clk_stable or negedge reset_n) begin
    if (!reset_n) begin
        toggle_sync1 <= 1'b0;
        toggle_sync2 <= 1'b0;
        toggle_prev  <= 1'b0;
        data_sync1   <= 3'd0;
        data_sync2   <= 3'd0;
        req_latched  <= 3'd0;
        req_pending  <= 1'b0;
        edge_delay   <= 2'd0;
    end else begin
        // 2-stage sync for toggle
        toggle_sync1 <= speed_req_toggle;
        toggle_sync2 <= toggle_sync1;
        toggle_prev  <= toggle_sync2;
        // 2-stage sync for data bus
        data_sync1   <= speed_req;
        data_sync2   <= data_sync1;

        // Toggle edge detected: start delay counter
        if (toggle_sync2 != toggle_prev)
            edge_delay <= 2'd1;
        else if (edge_delay != 2'd0)
            edge_delay <= edge_delay + 2'd1;

        // After 3 clk_stable cycles (toggle edge + 2 delay), data_sync2 is stable
        if (edge_delay == 2'd3) begin
            req_latched <= data_sync2;
            req_pending <= 1'b1;
            edge_delay  <= 2'd0;
        end

        // Clear pending only when FSM accepts it (transitions to S_ASSERT_RESET)
        // or it's a no-op (same preset). Do NOT clear on state != S_IDLE —
        // requests that arrive mid-transition must survive until the FSM can
        // restart with the new preset (handles h2f_reset force-turbo).
        if (fsm_accepted_req)
            req_pending <= 1'b0;
        if (req_pending && req_latched == speed_ack)
            req_pending <= 1'b0;  // no-op: same preset
    end
end

// ----------------------------------------------------------------
// Speed change FSM
// ----------------------------------------------------------------
typedef enum logic [2:0] {
    S_IDLE,
    S_ASSERT_RESET,
    S_SWITCH_CLK,
    S_SETTLE,
    S_DEASSERT_RESET,
    S_DONE
} state_t;

state_t state = S_IDLE;
logic [8:0] wait_cnt = 9'd0;     // up to 512 cycles
logic [2:0] pending_speed = 3'd0;
logic       fsm_accepted_req;     // pulsed when FSM consumes req_pending

always_ff @(posedge clk_stable or negedge reset_n) begin
    if (!reset_n) begin
        state              <= S_IDLE;
        speed_ack          <= 3'd0;
        reconfig_busy      <= 1'b0;
        cur_clock_rate     <= 28'd90_000_000;
        clk_sel            <= 2'b00;   // default: 90 MHz
        cur_l1_disable     <= 1'b0;
        cur_l2_disable     <= 1'b0;
        speed_change_reset <= 1'b0;
        wait_cnt           <= 9'd0;
        pending_speed      <= 3'd0;
        fsm_accepted_req   <= 1'b0;
    end else begin
        fsm_accepted_req <= 1'b0;  // default: not accepting this cycle

        // New request while mid-transition: restart from S_ASSERT_RESET.
        // This ensures h2f_reset force-turbo always wins, even if a
        // speed change was already in progress.
        if (req_pending && req_latched != pending_speed && state != S_IDLE && state != S_DONE) begin
            pending_speed      <= req_latched;
            reconfig_busy      <= 1'b1;
            speed_change_reset <= 1'b1;
            wait_cnt           <= 9'd0;
            fsm_accepted_req   <= 1'b1;
            state              <= S_ASSERT_RESET;
        end else begin

        case (state)

            S_IDLE: begin
                speed_change_reset <= 1'b0;
                reconfig_busy      <= 1'b0;
                if (req_pending && req_latched != speed_ack) begin
                    pending_speed      <= req_latched;
                    reconfig_busy      <= 1'b1;
                    speed_change_reset <= 1'b1;
                    wait_cnt           <= 9'd0;
                    fsm_accepted_req   <= 1'b1;
                    state              <= S_ASSERT_RESET;
                end
            end

            // Hold ao486/system in reset for 256 cycles (~5μs at 50 MHz)
            S_ASSERT_RESET: begin
                speed_change_reset <= 1'b1;
                wait_cnt           <= wait_cnt + 9'd1;
                if (wait_cnt == 9'd255) begin
                    wait_cnt <= 9'd0;
                    state    <= S_SWITCH_CLK;
                end
            end

            // Switch clock mux select. Hold for 128 cycles for mux transition.
            S_SWITCH_CLK: begin
                speed_change_reset <= 1'b1;
                clk_sel            <= preset_clksel(pending_speed);
                wait_cnt           <= wait_cnt + 9'd1;
                if (wait_cnt == 9'd127) begin
                    wait_cnt <= 9'd0;
                    state    <= S_SETTLE;
                end
            end

            // Apply cache policy and clock_rate. Wait 64 cycles for stability.
            S_SETTLE: begin
                speed_change_reset <= 1'b1;
                cur_clock_rate     <= preset_rate(pending_speed);
                cur_l1_disable     <= preset_cache(pending_speed)[0];
                cur_l2_disable     <= preset_cache(pending_speed)[1];
                wait_cnt           <= wait_cnt + 9'd1;
                if (wait_cnt == 9'd63) begin
                    wait_cnt <= 9'd0;
                    state    <= S_DEASSERT_RESET;
                end
            end

            // Release reset — ao486/system starts on new clock
            S_DEASSERT_RESET: begin
                speed_change_reset <= 1'b0;
                state              <= S_DONE;
            end

            // Acknowledge to HPS
            S_DONE: begin
                speed_ack     <= pending_speed;
                reconfig_busy <= 1'b0;
                state         <= S_IDLE;
            end

            default: state <= S_IDLE;

        endcase
        end  // else (not mid-transition restart)
    end
end

endmodule
