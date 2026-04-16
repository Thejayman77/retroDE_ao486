module ps2_device
#(
    parameter PS2_FIFO_BITS = 5
)
(
    input                         clk_sys,
    input                         reset_n,

    input       [7:0]             wdata,
    input                         we,

    input                         ps2_clk,
    output reg                    ps2_clk_out,
    output reg                    ps2_dat_out,
    output reg                    tx_empty,

    input                         ps2_clk_in,
    input                         ps2_dat_in,

    output      [8:0]             rdata,
    input                         rd
);

reg [7:0] fifo[(1 << PS2_FIFO_BITS) - 1:0];

reg [PS2_FIFO_BITS-1:0] wptr;
reg [PS2_FIFO_BITS-1:0] rptr;

reg [2:0] rx_state;
reg [3:0] tx_state;

reg       has_data;
reg [7:0] data;

reg [7:0] tx_byte;
reg       parity;
reg       old_clk;
reg [1:0] timeout;
reg [3:0] rx_cnt;
reg       c1;
reg       c2;
reg       d1;

assign rdata = {has_data, data};

always @(posedge clk_sys) begin
    if (!reset_n) begin
        wptr        <= {PS2_FIFO_BITS{1'b0}};
        rptr        <= {PS2_FIFO_BITS{1'b0}};
        rx_state    <= 3'd0;
        tx_state    <= 4'd0;
        has_data    <= 1'b0;
        data        <= 8'd0;
        tx_byte     <= 8'd0;
        parity      <= 1'b0;
        old_clk     <= 1'b0;
        timeout     <= 2'd0;
        rx_cnt      <= 4'd0;
        c1          <= 1'b0;
        c2          <= 1'b0;
        d1          <= 1'b1;
        tx_empty    <= 1'b1;
        ps2_clk_out <= 1'b1;
        ps2_dat_out <= 1'b1;
    end else begin
        tx_empty <= ((wptr == rptr) && (tx_state == 4'd0));

        if (we && !has_data) begin
            fifo[wptr] <= wdata;
            wptr <= wptr + {{(PS2_FIFO_BITS-1){1'b0}}, 1'b1};
        end

        if (rd)
            has_data <= 1'b0;

        c1 <= ps2_clk_in;
        c2 <= c1;
        d1 <= ps2_dat_in;

        if (!rx_state && !tx_state && !c2 && c1 && !d1) begin
            rx_state <= 3'd1;
            ps2_dat_out <= 1'b1;
        end

        old_clk <= ps2_clk;
        if (!old_clk && ps2_clk) begin
            if (rx_state != 3'd0) begin
                case (rx_state)
                    3'd1: begin
                        rx_state <= 3'd2;
                        rx_cnt <= 4'd0;
                    end
                    3'd2: begin
                        if (rx_cnt <= 4'd7)
                            data <= {d1, data[7:1]};
                        else
                            rx_state <= 3'd3;
                        rx_cnt <= rx_cnt + 4'd1;
                    end
                    3'd3: begin
                        if (d1) begin
                            rx_state <= 3'd4;
                            ps2_dat_out <= 1'b0;
                        end
                    end
                    3'd4: begin
                        ps2_dat_out <= 1'b1;
                        has_data <= 1'b1;
                        rx_state <= 3'd0;
                        rptr <= {PS2_FIFO_BITS{1'b0}};
                        wptr <= {PS2_FIFO_BITS{1'b0}};
                    end
                    default: begin
                        rx_state <= 3'd0;
                    end
                endcase
            end else begin
                if (tx_state == 4'd0) begin
                    if (c2 && c1 && d1 && wptr != rptr) begin
                        timeout <= timeout - 2'd1;
                        if (timeout == 2'd0) begin
                            tx_byte <= fifo[rptr];
                            rptr <= rptr + {{(PS2_FIFO_BITS-1){1'b0}}, 1'b1};
                            parity <= 1'b1;
                            tx_state <= 4'd1;
                            ps2_dat_out <= 1'b0;
                        end
                    end
                end else begin
                    if (tx_state >= 4'd1 && tx_state < 4'd9) begin
                        ps2_dat_out <= tx_byte[0];
                        tx_byte[6:0] <= tx_byte[7:1];
                        if (tx_byte[0])
                            parity <= !parity;
                    end

                    if (tx_state == 4'd9)
                        ps2_dat_out <= parity;

                    if (tx_state == 4'd10)
                        ps2_dat_out <= 1'b1;

                    if (tx_state < 4'd11)
                        tx_state <= tx_state + 4'd1;
                    else
                        tx_state <= 4'd0;
                end
            end
        end

        if (!old_clk && ps2_clk)
            ps2_clk_out <= 1'b1;
        if (old_clk && !ps2_clk)
            ps2_clk_out <= ((tx_state == 4'd0) && (rx_state < 3'd2));
    end
end

endmodule
