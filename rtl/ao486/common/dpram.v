// dpram.v — Simple dual-port RAM (single clock)
// Replacement for MiSTer framework dpram module

module dpram #(
    parameter ADDRWIDTH = 12,
    parameter DATAWIDTH = 16
) (
    input                    clock,

    input  [ADDRWIDTH-1:0]   address_a,
    input  [DATAWIDTH-1:0]   data_a,
    input                    wren_a,
    output reg [DATAWIDTH-1:0] q_a,

    input  [ADDRWIDTH-1:0]   address_b,
    input  [DATAWIDTH-1:0]   data_b,
    input                    wren_b,
    output reg [DATAWIDTH-1:0] q_b
);

reg [DATAWIDTH-1:0] mem [0:(2**ADDRWIDTH)-1] /* synthesis syn_ramstyle = "no_rw_check" */;

always @(posedge clock) begin
    if (wren_a) mem[address_a] <= data_a;
    q_a <= mem[address_a];
end

always @(posedge clock) begin
    if (wren_b) mem[address_b] <= data_b;
    q_b <= mem[address_b];
end

endmodule
