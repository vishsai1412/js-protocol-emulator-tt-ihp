// Sync + edge/START/STOP detector. Added output sda_s (synchronized SDA) for collector and FSM.
module detector(
    input wire scl,
    input wire sda,
    input wire clk,
    input wire rst,            // active low
    output wire start,
    output wire sda_fall,
    output wire sda_rise,
    output wire scl_fall,
    output wire scl_rise,
    output wire stop,
    output wire sda_s          // synchronized SDA (same latency as the edge pulses)
);
    reg [1:0] sda_sync;
    reg [1:0] scl_sync;
    always @ (posedge clk or negedge rst) begin
        if (!rst) begin
            sda_sync <= 2'b11;
            scl_sync <= 2'b11;
        end
        else begin
            sda_sync[0] <= sda;
            scl_sync[0] <= scl;
            sda_sync[1] <= sda_sync[0];
            scl_sync[1] <= scl_sync[0];
        end
    end

    reg prev_sda;
    reg prev_scl;
    always @ (posedge clk or negedge rst) begin
        if (!rst) begin
            prev_sda <= 1'b1;
            prev_scl <= 1'b1;
        end
        else begin
            prev_sda <= sda_sync[1];
            prev_scl <= scl_sync[1];
        end
    end

    assign sda_s    = sda_sync[1];
    assign scl_rise = scl_sync[1] & ~prev_scl;
    assign sda_rise = sda_sync[1] & ~prev_sda;
    assign scl_fall = ~scl_sync[1] & prev_scl;
    assign sda_fall = ~sda_sync[1] & prev_sda;

    assign start = scl_sync[1] & sda_fall;
    assign stop  = scl_sync[1] & sda_rise;
endmodule
