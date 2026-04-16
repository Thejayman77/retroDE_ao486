// ============================================================================
// ao486_memory_service
// ============================================================================
// Local contract point for the future ao486 memory path.
//
// Today, the shared Platform Designer shell does not expose the FPGA-side
// master that reaches HPS LPDDR4, so this block reports that state and
// provides a stable request/response boundary for the future ao486 wrapper.
// ============================================================================

module ao486_memory_service #(
    parameter bit BRIDGE_EXPOSED = 1'b0
) (
    input  logic         clk,
    input  logic         reset_n,

    input  logic         descriptors_ok,
    input  logic         frontend_ready,

    input  logic         req_valid,
    input  logic         req_write,
    input  logic [31:0]  req_addr,
    input  logic [31:0]  req_wdata,
    input  logic [3:0]   req_byteenable,
    input  logic         resp_ready,

    output logic         req_ready,
    output logic         resp_valid,
    output logic [31:0]  resp_rdata,
    output logic         resp_error,

    output logic         bridge_exposed,
    output logic         service_ready,
    output logic [31:0]  service_status,
    output logic [31:0]  request_count,
    output logic [31:0]  completion_count,
    output logic [31:0]  error_count
);

    logic last_resp_error;

    assign bridge_exposed = BRIDGE_EXPOSED;
    assign service_ready  = frontend_ready && bridge_exposed;
    assign req_ready      = frontend_ready;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            resp_valid        <= 1'b0;
            resp_rdata        <= 32'd0;
            resp_error        <= 1'b0;
            request_count     <= 32'd0;
            completion_count  <= 32'd0;
            error_count       <= 32'd0;
            last_resp_error   <= 1'b0;
        end else begin
            if (resp_valid && resp_ready)
                resp_valid <= 1'b0;

            if (req_valid && req_ready && !resp_valid) begin
                request_count <= request_count + 32'd1;
                resp_valid    <= 1'b1;
                resp_rdata    <= 32'hDEAD_BEEF;
                resp_error    <= !service_ready;
            end

            if (resp_valid && resp_ready) begin
                completion_count <= completion_count + 32'd1;
                last_resp_error  <= resp_error;
                if (resp_error)
                    error_count <= error_count + 32'd1;
            end
        end
    end

    always_comb begin
        service_status = {
            20'd0,
            resp_valid,
            resp_ready,
            req_valid,
            |req_byteenable,
            req_write,
            req_addr != 32'd0,
            req_wdata != 32'd0,
            last_resp_error,
            service_ready,
            bridge_exposed,
            frontend_ready,
            descriptors_ok
        };
    end

endmodule
