// ============================================================================
// vga_dispi.v
//
// Bochs DISPI (Display Interface) register module for SVGA/VBE support.
//
// ---- Aperture Contract ----
//
// IO aperture: 0x01CE - 0x01D1 (4 bytes, decoded as 2-bit subaddress)
//
//   Addr  | Subaddr | Function
//   ------|---------|--------------------------------------------------
//   01CE  |    0    | Index register write/read (low byte, 4 bits used)
//   01CF  |    1    | Ambiguous: index high OR data low (see below)
//   01D0  |    2    | Data register high byte
//   01D1  |    3    | Reserved (ignored)
//
// The ao486 iobus serializes 16-bit IO into consecutive 8-bit writes:
//   outw(0x01CE, idx) → write 0x01CE (idx[7:0]), write 0x01CF (idx[15:8])
//   outw(0x01CF, val) → write 0x01CF (val[7:0]), write 0x01D0 (val[15:8])
//   inw(0x01CF)       → read 0x01CF (val[7:0]), read 0x01D0 (val[15:8])
//
// ---- 0x01CF Disambiguation ----
//
// A write to 0x01CF is the high byte of a 16-bit index write when it
// immediately follows a write to 0x01CE (same iobus transaction).
// Otherwise, it is the data low byte.
//
// Implementation: index_write_pending is set on 0x01CE write and
// consumed (cleared) on the next write to 0x01CF. It is NOT cleared
// by idle cycles — it persists until either consumed by a 0x01CF write
// or explicitly cleared by a write to any other address.
//
// ---- Index Register ----
//
// 0x01CE (write): sets the 4-bit index register from bits [3:0].
// 0x01CE (read): returns {4'd0, index_reg}.
// The high byte (0x01CF after index write) is functionally ignored
// on write and reads as 0. The index is only 4 bits.
//
// ---- Data Register (16-bit) ----
//
// Accessed via 0x01CF (low) and 0x01D0 (high).
// For 16-bit writes: low byte latched at 0x01CF, combined with high
// byte at 0x01D0, then applied as a 16-bit value.
// For 8-bit writes (outb to 0x01CF only): applied immediately with
// high byte = 0. If a high byte write to 0x01D0 follows, it
// re-applies with the combined 16-bit value.
//
// The "apply low then re-apply combined" behavior is safe because:
//   - XRES/YRES/BPP are staging registers (no immediate scanout effect)
//   - ENABLE: low byte fully determines meaning (bit 0 only)
//   - BANK: value fits in 6 bits (low byte sufficient)
// This is NOT a fully general 16-bit register interface. It is
// Bochs-DISPI-compatible for our implemented register set.
//
// ---- Staging vs Active ----
//
// XRES, YRES, BPP are staging registers. Writes update staged values
// but do not affect active scanout. Active parameters are committed
// only when ENABLE bit 0 transitions 0→1 (source-change event).
//
// ---- Initial Release ----
//
// 16bpp (RGB565) only, banked mode only (no LFB).
// VBE DISPI version 0xB0C5.
//
// ============================================================================

module vga_dispi
(
    input             clk,
    input             rst_n,

    // IO slave: 4-byte aperture at 0x01CE-0x01D1
    input       [1:0] io_address,    // 0=0x1CE, 1=0x1CF, 2=0x1D0, 3=0x1D1
    input             io_read,
    output reg  [7:0] io_readdata,
    input             io_write,
    input       [7:0] io_writedata,

    // Active scanout outputs (updated on ENABLE 0->1)
    output reg        dispi_enabled,
    output reg [10:0] dispi_xres,
    output reg [10:0] dispi_yres,
    output reg  [4:0] dispi_bpp,
    output reg [20:0] dispi_stride,  // bytes per row (xres * bpp/8)

    // Bank register (directly writable, not staged)
    output reg  [6:0] dispi_bank,

    // Source-change pulse: fires on ENABLE 0->1 or 1->0 transition
    output reg        dispi_source_changed
);

// ---- Index register ----
reg [3:0] index_reg = 4'd0;

// ---- Staging registers ----
reg [10:0] stage_xres = 11'd640;
reg [10:0] stage_yres = 11'd480;
reg  [4:0] stage_bpp  = 5'd16;

// ---- Enable register ----
reg        enable_reg = 1'b0;
reg        enable_prev = 1'b0;

// ---- State: disambiguate 0x01CF ----
// Set when the previous write was to 0x01CE (index low byte).
// If set, the next write to 0x01CF is the index high byte (ignored,
// since index is only 4 bits and the high byte is always 0).
// If not set, a write to 0x01CF is the data low byte.
reg        index_write_pending = 1'b0;

// ---- Data register latch (for 16-bit data access) ----
// Low byte latched on write to 0x01CF (data low).
// High byte written on write to 0x01D0 (data high).
// Combined 16-bit value applied to the selected register.
reg [7:0]  data_low = 8'd0;
reg        data_low_valid = 1'b0;

// ---- Constants ----
localparam [15:0] DISPI_ID_MIN = 16'hB0C0;
localparam [15:0] DISPI_ID_MAX = 16'hB0C5;
localparam [15:0] VIDEO_MEM_64K = 16'd128;  // 8 MB / 64K

// ---- Writable ID register (Bochs version negotiation) ----
// Software writes an ID to negotiate protocol version. Hardware clamps
// to the supported range [B0C0..B0C5] and echoes back on read.
reg [15:0] stored_id = DISPI_ID_MAX;

// ---- Selected register value (for reads) ----
reg [15:0] reg_read_val;
always @(*) begin
    case (index_reg)
        4'h0: reg_read_val = stored_id;
        4'h1: reg_read_val = {5'd0, stage_xres};
        4'h2: reg_read_val = {5'd0, stage_yres};
        4'h3: reg_read_val = {11'd0, stage_bpp};
        4'h4: reg_read_val = {15'd0, enable_reg};
        4'h5: reg_read_val = {9'd0, dispi_bank};
        4'h6: reg_read_val = {5'd0, dispi_xres};      // virtual width = active xres
        4'h7: reg_read_val = {5'd0, dispi_yres};      // virtual height = active yres
        4'h8: reg_read_val = 16'd0;                    // X offset
        4'h9: reg_read_val = 16'd0;                    // Y offset
        4'hA: reg_read_val = VIDEO_MEM_64K;
        default: reg_read_val = 16'd0;
    endcase
end

// ---- Apply 16-bit data write to selected register ----
task apply_data_write;
    input [15:0] val;
    begin
        case (index_reg)
            4'h0: begin
                // ID register: clamp to supported range [B0C0..B0C5]
                if (val < DISPI_ID_MIN)
                    stored_id <= DISPI_ID_MIN;
                else if (val > DISPI_ID_MAX)
                    stored_id <= DISPI_ID_MAX;
                else
                    stored_id <= val;
            end
            4'h1: begin
                if (val <= 16'd1024)
                    stage_xres <= val[10:0];
            end
            4'h2: begin
                if (val <= 16'd768)
                    stage_yres <= val[10:0];
            end
            4'h3: begin
                // BPP: only accept 16
                if (val == 16'd16)
                    stage_bpp <= 5'd16;
            end
            4'h4: begin
                // ENABLE: bit 0 only, bit 1 (LFB) hardwired 0
                enable_reg <= val[0];
            end
            4'h5: begin
                // BANK
                dispi_bank <= val[6:0];
            end
            default: ; // read-only or reserved
        endcase
    end
endtask

always @(posedge clk) begin
    if (~rst_n) begin
        index_reg           <= 4'd0;
        stored_id           <= DISPI_ID_MAX;
        stage_xres          <= 11'd640;
        stage_yres          <= 11'd480;
        stage_bpp           <= 5'd16;
        enable_reg          <= 1'b0;
        enable_prev         <= 1'b0;
        dispi_enabled       <= 1'b0;
        dispi_xres          <= 11'd640;
        dispi_yres          <= 11'd480;
        dispi_bpp           <= 5'd16;
        dispi_stride        <= 21'd1280;
        dispi_bank          <= 7'd0;
        dispi_source_changed <= 1'b0;
        index_write_pending <= 1'b0;
        data_low            <= 8'd0;
        data_low_valid      <= 1'b0;
        io_readdata         <= 8'd0;
    end else begin
        dispi_source_changed <= 1'b0;
        enable_prev <= enable_reg;

        // ---- IO Write ----
        if (io_write) begin
            case (io_address)
                2'd0: begin
                    // 0x01CE: Index low byte
                    index_reg <= io_writedata[3:0];
                    index_write_pending <= 1'b1;
                    data_low_valid <= 1'b0;
                end

                2'd1: begin
                    // 0x01CF: ambiguous
                    if (index_write_pending) begin
                        // This is the high byte of a 16-bit index write.
                        // Index is only 4 bits; high byte is always 0. Ignore.
                        index_write_pending <= 1'b0;
                    end else begin
                        // This is the data low byte (standalone or first of 16-bit data).
                        data_low <= io_writedata;
                        data_low_valid <= 1'b1;

                        // For 8-bit IO writes (outb to 0x01CF), apply immediately
                        // as a full 16-bit write with high byte = 0.
                        // If a high byte follows at 0x01D0, it will override.
                        apply_data_write({8'd0, io_writedata});
                    end
                end

                2'd2: begin
                    // 0x01D0: Data high byte
                    if (data_low_valid) begin
                        // Combine with previously latched low byte
                        apply_data_write({io_writedata, data_low});
                        data_low_valid <= 1'b0;
                    end
                    // else: stray high byte write, ignore
                    index_write_pending <= 1'b0;  // any non-0x01CF write clears
                end

                2'd3: begin
                    // 0x01D1: reserved, ignore
                    index_write_pending <= 1'b0;  // any non-0x01CF write clears
                end
            endcase
        end
        // Note: index_write_pending is NOT cleared on idle cycles.
        // It persists until consumed by a 0x01CF write or cleared by
        // a write to any other address (0x01D0, 0x01D1, or next 0x01CE).

        // ---- ENABLE transition detection ----
        if (enable_reg && !enable_prev) begin
            // 0->1: commit staging to active
            dispi_enabled <= 1'b1;
            dispi_xres    <= stage_xres;
            dispi_yres    <= stage_yres;
            dispi_bpp     <= stage_bpp;
            dispi_stride  <= {9'd0, stage_xres, 1'b0};  // xres * 2 (16bpp), 21 bits
            dispi_bank    <= 7'd0;
            dispi_source_changed <= 1'b1;
        end else if (!enable_reg && enable_prev) begin
            // 1->0: disable
            dispi_enabled <= 1'b0;
            dispi_source_changed <= 1'b1;
        end

        // ---- IO Read ----
        if (io_read) begin
            case (io_address)
                2'd0: io_readdata <= {4'd0, index_reg};           // index low
                2'd1: io_readdata <= reg_read_val[7:0];           // data low
                2'd2: io_readdata <= reg_read_val[15:8];          // data high
                2'd3: io_readdata <= 8'd0;                        // reserved
            endcase
        end
    end
end

endmodule
