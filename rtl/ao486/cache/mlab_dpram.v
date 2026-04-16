// ============================================================================
// mlab_dpram.v
// ============================================================================
// Behavioral dual-port RAM targeting MLAB (LUT-RAM) on Intel FPGAs.
//
// Drop-in replacement for altdpram with:
//   - Synchronous write (data, wraddress, wren clocked on inclock)
//   - Asynchronous read (rdaddress → q, combinational)
//   - No byte enables
//
// This replaces legacy altdpram megafunction instances that have
// compatibility issues with Agilex 5 devices.
// ============================================================================

module mlab_dpram #(
    parameter WIDTH   = 4,
    parameter WIDTHAD = 7
) (
    input                  inclock,

    input  [WIDTH-1:0]     data,
    input  [WIDTHAD-1:0]   wraddress,
    input                  wren,

    input  [WIDTHAD-1:0]   rdaddress,
    output [WIDTH-1:0]     q
);

    (* ramstyle = "MLAB" *) reg [WIDTH-1:0] mem [0:(2**WIDTHAD)-1];

    always @(posedge inclock) begin
        if (wren)
            mem[wraddress] <= data;
    end

    assign q = mem[rdaddress];

endmodule
