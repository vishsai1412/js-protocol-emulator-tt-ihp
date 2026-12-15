// Bit collector: samples sda on scl_rise, 8 bits MSB first, skips the 9th (ACK) clock.
// FIX: counter now increments (old version never left 0, so ack_phase never went high).
module collector(
    input wire start,
    input wire stop,
    input wire sda,            // synchronized SDA
    input wire scl_rise,
    input wire clk,
    input wire rst,            // active low
    output reg [7:0] parallel_out,
    output reg data_ready,     // 1-cycle pulse after the 8th bit
    output wire ack_phase      // high from the 8th scl_rise to the 9th scl_rise
);
    reg [6:0] SIPO;
    reg [3:0] counter;

    assign ack_phase = (counter == 4'd8);

    always @ (posedge clk or negedge rst) begin
        if (!rst) begin
            SIPO         <= 7'd0;
            counter      <= 4'd0;
            data_ready   <= 1'b0;
            parallel_out <= 8'd0;
        end
        else begin
            data_ready <= 1'b0;
            if (start || stop) begin
                counter <= 4'd0;
            end
            else if (scl_rise) begin
                if (counter == 4'd8) begin
                    counter <= 4'd0;                 // 9th clock (ACK): not collected
                end
                else begin
                    SIPO    <= {SIPO[5:0], sda};
                    counter <= counter + 4'd1;
                    if (counter == 4'd7) begin       // 8th clock: SIPO holds bits 7..1, sda is bit 0
                        parallel_out <= {SIPO, sda};
                        data_ready   <= 1'b1;
                    end
                end
            end
        end
    end
endmodule
