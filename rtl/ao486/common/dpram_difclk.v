// dpram_difclk.v — Dual-clock dual-port RAM
// Port A: read/write (clk_a)
// Port B: read-only with clock enable (clk_b)
// Replacement for MiSTer framework dpram_difclk module
//
// Matches MiSTer's bram.vhd NEW_DATA_NO_NBE_READ semantics:
// Port A uses write-first behavior — on a write, q_a returns the
// newly written data rather than the old value. This matters for
// VGA plane RAM read-modify-write cycles where the latch readback
// must reflect the most recent write.
//
// Agilex 5 M20K does not support BIDIR_DUAL_PORT with dual clocks
// in altsyncram, so we use behavioral HDL with write-first coding
// style that Quartus infers as M20K with correct semantics.

module dpram_difclk #(
    parameter ADDRWIDTH_A = 16,
    parameter DATAWIDTH_A = 8,
    parameter ADDRWIDTH_B = 16,
    parameter DATAWIDTH_B = 8
) (
    input                        clk_a,
    input  [ADDRWIDTH_A-1:0]     address_a,
    input  [DATAWIDTH_A-1:0]     data_a,
    input                        wren_a,
    output reg [DATAWIDTH_A-1:0] q_a,

    input                        clk_b,
    input                        enable_b,
    input  [ADDRWIDTH_B-1:0]     address_b,
    output reg [DATAWIDTH_B-1:0] q_b
);

localparam DEPTH_A = 2**ADDRWIDTH_A;

reg [DATAWIDTH_A-1:0] mem [0:DEPTH_A-1];

// Port A: write-first (matches NEW_DATA_NO_NBE_READ)
// When writing, q_a returns the new data being written.
// When reading, q_a returns the stored value.
always @(posedge clk_a) begin
    if (wren_a) begin
        mem[address_a] <= data_a;
        q_a <= data_a;
    end else begin
        q_a <= mem[address_a];
    end
end

// Port B: synchronous read with clock enable
always @(posedge clk_b) begin
    if (enable_b) q_b <= mem[address_b];
end

endmodule
