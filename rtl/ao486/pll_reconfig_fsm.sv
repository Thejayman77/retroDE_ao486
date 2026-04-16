// pll_reconfig_fsm.sv — Raw PLL register read/write via HPS command
//
// Read:  holds avl_read for 16 cycles, captures ALL readdata bytes into
//        4 x 32-bit stream registers (16 bytes total).
// Write: configurable framing via raw_wr_mode[1:0]:
//   mode 0: 5 preamble + [b0,b1,b2,b3,hold_MSB] + 5 idle  (original)
//   mode 1: 5 preamble + [b0,b1,b2,b3]           + 5 idle  (4-byte, no hold)
//   mode 2: 5 preamble + [0x00,b0,b1,b2,b3,hold] + 5 idle  (sentinel+hold)
//   mode 3: 5 preamble + [0x00,b0,b1,b2,b3]      + 5 idle  (sentinel+4, read format)
//
// HPS sets address/data/mode via bridge registers, pulses trigger.
// Stream registers latch on read completion and hold until next read.
//
// Runs on clk_50 (CLOCK2_50) = core_avl_clk.

module pll_reconfig_fsm (
    input  logic        clk_50,
    input  logic        reset_n,

    input  logic [2:0]  speed_req,
    output logic [2:0]  speed_ack,
    output logic        reconfig_busy,

    input  logic        pll_locked,

    output logic [27:0] cur_clock_rate,
    output logic        cur_l1_disable,
    output logic        cur_l2_disable,

    output logic [8:0]  avl_address,
    output logic        avl_write,
    output logic [7:0]  avl_writedata,
    output logic        avl_read,
    input  logic [7:0]  avl_readdata,

    // HPS-driven raw interface
    input  logic [8:0]  raw_addr,
    input  logic [1:0]  raw_wr_mode,   // write framing: 0=5byte, 1=4byte, 2=sentinel+5, 3=sentinel+4
    input  logic [31:0] raw_wr_data,
    input  logic        raw_wr_trigger,
    input  logic        raw_rd_trigger,

    // Read stream output: 16 bytes captured during read transaction
    output logic [31:0] stream_0,   // cycles 0-3
    output logic [31:0] stream_1,   // cycles 4-7
    output logic [31:0] stream_2,   // cycles 8-11
    output logic [31:0] stream_3,   // cycles 12-15

    // Write-path debug: last transmitted bytes during S_WR_DATA
    output logic [31:0] dbg_wr_info,    // {6'd0, mode[1:0], count[3:0], 11'd0, addr[8:0]}
    output logic [31:0] dbg_wr_data_lo, // {byte3, byte2, byte1, byte0} of data phase
    output logic [31:0] dbg_wr_data_hi  // {16'd0, byte5, byte4} of data phase
);

// Speed tables (kept for port compatibility — will be used when reconfig works)
function logic [27:0] speed_to_rate(input logic [2:0] idx);
    case (idx) default: speed_to_rate = 28'd90_000_000; endcase
endfunction
function logic [1:0] speed_to_cache(input logic [2:0] idx);
    case (idx) default: speed_to_cache = 2'b00; endcase
endfunction

// CDC for triggers
logic wr_sync1 = 1'b0, wr_sync2 = 1'b0, wr_prev = 1'b0;
logic rd_sync1 = 1'b0, rd_sync2 = 1'b0, rd_prev = 1'b0;
wire  wr_rise = wr_sync2 & ~wr_prev;
wire  rd_rise = rd_sync2 & ~rd_prev;
always_ff @(posedge clk_50) begin
    wr_sync1 <= raw_wr_trigger; wr_sync2 <= wr_sync1; wr_prev <= wr_sync2;
    rd_sync1 <= raw_rd_trigger; rd_sync2 <= rd_sync1; rd_prev <= rd_sync2;
end

// CDC for address, data, and write mode
logic [8:0]  addr_sync;
logic [1:0]  mode_sync;
logic [31:0] data_sync;
always_ff @(posedge clk_50) begin
    addr_sync <= raw_addr;
    mode_sync <= raw_wr_mode;
    data_sync <= raw_wr_data;
end

// CDC for speed_req
logic [2:0] speed_sync1 = 3'd0, speed_sync2 = 3'd0, speed_stable = 3'd0;
always_ff @(posedge clk_50) begin
    speed_sync1 <= speed_req;
    speed_sync2 <= speed_sync1;
    if (speed_sync2 == speed_sync1) speed_stable <= speed_sync2;
end

// FSM
typedef enum logic [3:0] {
    S_IDLE,
    S_WR_PREAMBLE,
    S_WR_DATA,
    S_WR_IDLE,
    S_RD_CAPTURE,
    S_RD_IDLE,
    S_DONE
} state_t;

state_t state = S_IDLE;
logic [31:0] wr_buf;
logic [8:0]  xact_addr;
logic [1:0]  xact_mode;    // captured write mode for current transaction
logic [3:0]  phase_cnt = 4'd0;

// Write framing control (derived from xact_mode)
wire wr_sentinel  = xact_mode[1];  // prepend 0x00 sentinel byte
wire wr_skip_hold = xact_mode[0];  // skip 5th hold byte
// Data byte index: offset by 1 when sentinel prepended
wire [3:0] wr_byte_idx = wr_sentinel ? (phase_cnt - 4'd1) : phase_cnt;
// End phase: sentinel adds 1, hold adds 1, base is 3 (4 data bytes = phases 0-3)
wire [3:0] wr_sent_add = wr_sentinel  ? 4'd1 : 4'd0;
wire [3:0] wr_hold_add = wr_skip_hold ? 4'd0 : 4'd1;
wire [3:0] wr_data_end = 4'd3 + wr_sent_add + wr_hold_add;

// Stream capture registers (written during S_RD_CAPTURE)
logic [31:0] cap_0, cap_1, cap_2, cap_3;

// Write-path debug capture
logic [8:0]  dbg_addr;
logic [1:0]  dbg_mode;
logic [3:0]  dbg_count;     // total data-phase bytes sent
logic [7:0]  dbg_byte [0:5]; // up to 6 captured data-phase bytes
assign dbg_wr_info    = {6'd0, dbg_mode, dbg_count, 11'd0, dbg_addr};
assign dbg_wr_data_lo = {dbg_byte[3], dbg_byte[2], dbg_byte[1], dbg_byte[0]};
assign dbg_wr_data_hi = {16'd0, dbg_byte[5], dbg_byte[4]};

// Latch stream on read completion
assign stream_0 = cap_0;
assign stream_1 = cap_1;
assign stream_2 = cap_2;
assign stream_3 = cap_3;

always_ff @(posedge clk_50 or negedge reset_n) begin
    if (!reset_n) begin
        state          <= S_IDLE;
        speed_ack      <= 3'd0;
        reconfig_busy  <= 1'b0;
        cur_clock_rate <= 28'd90_000_000;
        cur_l1_disable <= 1'b0;
        cur_l2_disable <= 1'b0;
        avl_address    <= 9'd0;
        avl_write      <= 1'b0;
        avl_read       <= 1'b0;
        avl_writedata  <= 8'd0;
        wr_buf         <= 32'd0;
        xact_addr      <= 9'd0;
        xact_mode      <= 2'd0;
        phase_cnt      <= 4'd0;
        cap_0          <= 32'd0;
        cap_1          <= 32'd0;
        cap_2          <= 32'd0;
        cap_3          <= 32'd0;
        dbg_addr       <= 9'd0;
        dbg_mode       <= 2'd0;
        dbg_count      <= 4'd0;
        dbg_byte[0]    <= 8'd0;
        dbg_byte[1]    <= 8'd0;
        dbg_byte[2]    <= 8'd0;
        dbg_byte[3]    <= 8'd0;
        dbg_byte[4]    <= 8'd0;
        dbg_byte[5]    <= 8'd0;
    end else begin

        case (state)

            S_IDLE: begin
                reconfig_busy <= 1'b0;
                avl_write     <= 1'b0;
                avl_read      <= 1'b0;
                if (wr_rise) begin
                    xact_addr     <= addr_sync;
                    xact_mode     <= mode_sync;
                    wr_buf        <= data_sync;
                    reconfig_busy <= 1'b1;
                    phase_cnt     <= 4'd0;
                    // Debug: latch transaction params, clear byte capture
                    dbg_addr      <= addr_sync;
                    dbg_mode      <= mode_sync;
                    dbg_count     <= 4'd0;
                    dbg_byte[0]   <= 8'd0;
                    dbg_byte[1]   <= 8'd0;
                    dbg_byte[2]   <= 8'd0;
                    dbg_byte[3]   <= 8'd0;
                    dbg_byte[4]   <= 8'd0;
                    dbg_byte[5]   <= 8'd0;
                    state         <= S_WR_PREAMBLE;
                end else if (rd_rise) begin
                    xact_addr     <= addr_sync;
                    reconfig_busy <= 1'b1;
                    phase_cnt     <= 4'd0;
                    cap_0 <= 32'hFFFFFFFF;
                    cap_1 <= 32'hFFFFFFFF;
                    cap_2 <= 32'hFFFFFFFF;
                    cap_3 <= 32'hFFFFFFFF;
                    state         <= S_RD_CAPTURE;
                end
            end

            // ============================================================
            // WRITE: 5 preamble + N data (mode-dependent) + 5 idle
            // ============================================================
            S_WR_PREAMBLE: begin
                avl_address   <= xact_addr;
                avl_write     <= 1'b1;
                avl_read      <= 1'b0;
                avl_writedata <= 8'h00;
                phase_cnt     <= phase_cnt + 4'd1;
                if (phase_cnt == 4'd4) begin
                    phase_cnt <= 4'd0;
                    state     <= S_WR_DATA;
                end
            end

            S_WR_DATA: begin
                avl_address <= xact_addr;
                avl_write   <= 1'b1;
                // Sentinel mode: phase 0 sends 0x00, data starts at phase 1
                if (wr_sentinel && phase_cnt == 4'd0) begin
                    avl_writedata <= 8'h00;
                end else begin
                    case (wr_byte_idx)
                        4'd0: avl_writedata <= wr_buf[7:0];
                        4'd1: avl_writedata <= wr_buf[15:8];
                        4'd2: avl_writedata <= wr_buf[23:16];
                        default: avl_writedata <= wr_buf[31:24]; // byte3 and hold
                    endcase
                end
                // Debug: capture each byte sent during data phase
                case (phase_cnt)
                    4'd0: dbg_byte[0] <= avl_writedata;
                    4'd1: dbg_byte[1] <= avl_writedata;
                    4'd2: dbg_byte[2] <= avl_writedata;
                    4'd3: dbg_byte[3] <= avl_writedata;
                    4'd4: dbg_byte[4] <= avl_writedata;
                    4'd5: dbg_byte[5] <= avl_writedata;
                    default: ;
                endcase
                phase_cnt <= phase_cnt + 4'd1;
                dbg_count <= phase_cnt + 4'd1;  // total bytes sent (1-based)
                if (phase_cnt == wr_data_end) begin
                    avl_write <= 1'b0;
                    phase_cnt <= 4'd0;
                    dbg_count <= phase_cnt + 4'd1;  // final count
                    state     <= S_WR_IDLE;
                end
            end

            S_WR_IDLE: begin
                avl_write <= 1'b0;
                avl_read  <= 1'b0;
                phase_cnt <= phase_cnt + 4'd1;
                if (phase_cnt == 4'd4) begin
                    state <= S_DONE;
                end
            end

            // ============================================================
            // READ: hold avl_read for 16 cycles, capture EVERY byte
            // ============================================================
            S_RD_CAPTURE: begin
                avl_address <= xact_addr;
                avl_read    <= 1'b1;
                avl_write   <= 1'b0;

                case (phase_cnt)
                    4'd0:  cap_0[7:0]   <= avl_readdata;
                    4'd1:  cap_0[15:8]  <= avl_readdata;
                    4'd2:  cap_0[23:16] <= avl_readdata;
                    4'd3:  cap_0[31:24] <= avl_readdata;
                    4'd4:  cap_1[7:0]   <= avl_readdata;
                    4'd5:  cap_1[15:8]  <= avl_readdata;
                    4'd6:  cap_1[23:16] <= avl_readdata;
                    4'd7:  cap_1[31:24] <= avl_readdata;
                    4'd8:  cap_2[7:0]   <= avl_readdata;
                    4'd9:  cap_2[15:8]  <= avl_readdata;
                    4'd10: cap_2[23:16] <= avl_readdata;
                    4'd11: cap_2[31:24] <= avl_readdata;
                    4'd12: cap_3[7:0]   <= avl_readdata;
                    4'd13: cap_3[15:8]  <= avl_readdata;
                    4'd14: cap_3[23:16] <= avl_readdata;
                    4'd15: cap_3[31:24] <= avl_readdata;
                endcase

                phase_cnt <= phase_cnt + 4'd1;
                if (phase_cnt == 4'd15) begin
                    avl_read  <= 1'b0;
                    phase_cnt <= 4'd0;
                    state     <= S_RD_IDLE;
                end
            end

            S_RD_IDLE: begin
                avl_write <= 1'b0;
                avl_read  <= 1'b0;
                phase_cnt <= phase_cnt + 4'd1;
                if (phase_cnt == 4'd4) begin
                    state <= S_DONE;
                end
            end

            S_DONE: begin
                reconfig_busy <= 1'b0;
                state         <= S_IDLE;
            end

            default: state <= S_IDLE;

        endcase
    end
end

endmodule
