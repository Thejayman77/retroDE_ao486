// ============================================================================
// ao486_memory_frontend
// ============================================================================
// Local scaffold for the future ao486 LPDDR-backed memory service.
//
// This module does not issue any live SDRAM traffic yet because the shared
// Platform Designer system keeps the FPGA-to-HPS SDRAM bridge internal.
// Its purpose in this phase is to:
//   - consume the LPDDR descriptor table exported by ao486_hps_bridge
//   - validate the planned x86 memory layout
//   - compute absolute LPDDR addresses for each blob/region
//   - expose a stable status block for the HPS loader and later ao486 wrapper
// ============================================================================

module ao486_memory_frontend (
    input  logic         clk,
    input  logic         reset_n,

    input  logic         enable,
    input  logic         layout_valid,
    input  logic         bridge_exposed,
    input  logic         bios_present,
    input  logic         vgabios_present,
    input  logic         bootblob_present,
    input  logic [63:0]  lpddr_base,
    input  logic [31:0]  lpddr_size,
    input  logic [31:0]  lowmem_offset,
    input  logic [31:0]  lowmem_size,
    input  logic [31:0]  himem_offset,
    input  logic [31:0]  himem_size,
    input  logic [31:0]  bios_offset,
    input  logic [31:0]  bios_size,
    input  logic [31:0]  vgabios_offset,
    input  logic [31:0]  vgabios_size,
    input  logic [31:0]  bootblob_offset,
    input  logic [31:0]  bootblob_size,

    output logic         descriptors_ok,
    output logic         frontend_ready,
    output logic [31:0]  status_word,
    output logic [31:0]  error_code,
    output logic [63:0]  lowmem_abs_base,
    output logic [63:0]  himem_abs_base,
    output logic [63:0]  bios_abs_base,
    output logic [63:0]  vgabios_abs_base,
    output logic [63:0]  bootblob_abs_base
);

    localparam logic [31:0] ERR_LAYOUT_NOT_VALID   = 32'h0000_0001;
    localparam logic [31:0] ERR_BASE_ZERO          = 32'h0000_0002;
    localparam logic [31:0] ERR_ARENA_ZERO         = 32'h0000_0004;
    localparam logic [31:0] ERR_LOWMEM_INVALID     = 32'h0000_0008;
    localparam logic [31:0] ERR_HIMEM_INVALID      = 32'h0000_0010;
    localparam logic [31:0] ERR_BIOS_INVALID       = 32'h0000_0020;
    localparam logic [31:0] ERR_VGABIOS_INVALID    = 32'h0000_0040;
    localparam logic [31:0] ERR_BOOTBLOB_INVALID   = 32'h0000_0080;
    localparam logic [31:0] ERR_REGION_OVERLAP     = 32'h0000_0100;
    localparam logic [31:0] ERR_BRIDGE_UNEXPOSED   = 32'h0000_0200;

    localparam logic [31:0] LEGACY_LOWMEM_SIZE = 32'h000A_0000;
    localparam logic [31:0] EXT_MEM_BASE       = 32'h0010_0000;

    function automatic logic region_within_arena(
        input logic [31:0] offset,
        input logic [31:0] size,
        input logic [31:0] arena_size_bytes
    );
        logic [32:0] region_end;
        begin
            region_end = {1'b0, offset} + {1'b0, size};
            region_within_arena = (region_end <= {1'b0, arena_size_bytes});
        end
    endfunction

    function automatic logic regions_overlap(
        input logic [31:0] off_a,
        input logic [31:0] size_a,
        input logic [31:0] off_b,
        input logic [31:0] size_b
    );
        logic [32:0] end_a;
        logic [32:0] end_b;
        begin
            if ((size_a == 32'd0) || (size_b == 32'd0)) begin
                regions_overlap = 1'b0;
            end else begin
                end_a = {1'b0, off_a} + {1'b0, size_a};
                end_b = {1'b0, off_b} + {1'b0, size_b};
                regions_overlap = !(end_a <= {1'b0, off_b} || end_b <= {1'b0, off_a});
            end
        end
    endfunction

    wire lowmem_region_ok = (lowmem_offset == 32'd0) &&
                            (lowmem_size != 32'd0) &&
                            (lowmem_size <= LEGACY_LOWMEM_SIZE) &&
                            region_within_arena(lowmem_offset, lowmem_size, lpddr_size);

    wire himem_region_ok = (himem_offset >= EXT_MEM_BASE) &&
                           (himem_size != 32'd0) &&
                           region_within_arena(himem_offset, himem_size, lpddr_size);

    wire bios_region_ok = !bios_present ||
                          ((bios_size != 32'd0) &&
                           region_within_arena(bios_offset, bios_size, lpddr_size));

    wire vgabios_region_ok = !vgabios_present ||
                             ((vgabios_size != 32'd0) &&
                              region_within_arena(vgabios_offset, vgabios_size, lpddr_size));

    wire bootblob_region_ok = !bootblob_present ||
                              ((bootblob_size != 32'd0) &&
                               region_within_arena(bootblob_offset, bootblob_size, lpddr_size));

    wire any_overlap = regions_overlap(lowmem_offset, lowmem_size, himem_offset, himem_size) ||
                       regions_overlap(lowmem_offset, lowmem_size, bios_offset, bios_present ? bios_size : 32'd0) ||
                       regions_overlap(lowmem_offset, lowmem_size, vgabios_offset, vgabios_present ? vgabios_size : 32'd0) ||
                       regions_overlap(lowmem_offset, lowmem_size, bootblob_offset, bootblob_present ? bootblob_size : 32'd0) ||
                       regions_overlap(himem_offset, himem_size, bios_offset, bios_present ? bios_size : 32'd0) ||
                       regions_overlap(himem_offset, himem_size, vgabios_offset, vgabios_present ? vgabios_size : 32'd0) ||
                       regions_overlap(himem_offset, himem_size, bootblob_offset, bootblob_present ? bootblob_size : 32'd0) ||
                       regions_overlap(bios_offset, bios_present ? bios_size : 32'd0, vgabios_offset, vgabios_present ? vgabios_size : 32'd0) ||
                       regions_overlap(bios_offset, bios_present ? bios_size : 32'd0, bootblob_offset, bootblob_present ? bootblob_size : 32'd0) ||
                       regions_overlap(vgabios_offset, vgabios_present ? vgabios_size : 32'd0, bootblob_offset, bootblob_present ? bootblob_size : 32'd0);

    always_comb begin
        lowmem_abs_base   = lpddr_base + {32'd0, lowmem_offset};
        himem_abs_base    = lpddr_base + {32'd0, himem_offset};
        bios_abs_base     = lpddr_base + {32'd0, bios_offset};
        vgabios_abs_base  = lpddr_base + {32'd0, vgabios_offset};
        bootblob_abs_base = lpddr_base + {32'd0, bootblob_offset};

        error_code = 32'd0;

        if (enable && !layout_valid)
            error_code |= ERR_LAYOUT_NOT_VALID;
        if (enable && (lpddr_base == 64'd0))
            error_code |= ERR_BASE_ZERO;
        if (enable && (lpddr_size == 32'd0))
            error_code |= ERR_ARENA_ZERO;
        if (enable && !lowmem_region_ok)
            error_code |= ERR_LOWMEM_INVALID;
        if (enable && !himem_region_ok)
            error_code |= ERR_HIMEM_INVALID;
        if (enable && !bios_region_ok)
            error_code |= ERR_BIOS_INVALID;
        if (enable && !vgabios_region_ok)
            error_code |= ERR_VGABIOS_INVALID;
        if (enable && !bootblob_region_ok)
            error_code |= ERR_BOOTBLOB_INVALID;
        if (enable && any_overlap)
            error_code |= ERR_REGION_OVERLAP;

        // The actual FPGA master hookup into the shared qsys LPDDR bridge is
        // not exported to this local project yet.
        if (enable && !bridge_exposed)
            error_code |= ERR_BRIDGE_UNEXPOSED;

        descriptors_ok = enable &&
                         ((error_code & ~ERR_BRIDGE_UNEXPOSED) == 32'd0);

        frontend_ready = descriptors_ok && layout_valid;

        status_word = {
            17'd0,
            bootblob_present,
            vgabios_present,
            bios_present,
            himem_size != 32'd0,
            lowmem_size != 32'd0,
            bridge_exposed,
            frontend_ready,
            descriptors_ok,
            any_overlap,
            bootblob_region_ok,
            vgabios_region_ok,
            bios_region_ok,
            himem_region_ok,
            lowmem_region_ok,
            enable
        };
    end

endmodule
