module ack_sender(
    input wire ack_en,
    input wire scl_fall,
    input wire ack_phase,
    input wire clk,
    input wire rst,
    input wire start,
    input wire stop,
    output reg sda_low
);
    
    always @ (posedge clk or negedge rst) begin
        if (!rst) begin
            sda_low <= 1'b0; 
        end
        else begin
            if (start || stop)
                sda_low <= 1'b0;
            else if (scl_fall)
                sda_low <= ack_phase & ack_en;
        end 
    end
endmodule
