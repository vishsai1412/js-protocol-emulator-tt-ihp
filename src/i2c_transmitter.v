// TX half: shifts a byte out on scl_fall, MSB first, open-drain style.
// Timing (falls counted from the fall that ends the previous ACK clock):
//   F0..F7 : drive bit7..bit0     F8 : release SDA for master ACK/NACK, pulse tx_done
// The FSM pulses 'load' any time before F0 (e.g. during the slave's address-ACK clock).
module bit_transmitter (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       scl_fall,
    input  wire       start,
    input  wire       stop,
    input  wire       load,         // 1-cycle pulse: capture parallel_in, arm transmit
    input  wire [7:0] parallel_in,
    output reg        sda_low,      // 1 = pull SDA low, 0 = release
    output reg        tx_done       // 1-cycle pulse at F8 (byte fully sent)
);

    reg [7:0] shifter;
    reg [3:0] counter;
    reg       busy;

    always @ (posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            shifter <= 8'b00000000;
            counter <= 4'b0000;
            busy    <= 1'b0;
            sda_low <= 1'b0;
            tx_done <= 1'b0;
        end
        else begin
            tx_done <= 1'b0;

            if (start || stop) begin
                busy    <= 1'b0;
                counter <= 4'b0000;
                sda_low <= 1'b0;              // release bus immediately
            end
            else if (load) begin
                sda_low <= ~parallel_in[7];          // bit 7 now (SCL is low)
                shifter <= {parallel_in[6:0], 1'b0};
                counter <= 4'b0001;
                busy    <= 1'b1;
            end
            else if (busy && scl_fall) begin
                if (counter == 4'b1000) begin
                    sda_low <= 1'b0;          // release for master's ACK/NACK
                    busy    <= 1'b0;
                    counter <= 4'b0000;
                    tx_done <= 1'b1;
                end
                else begin
                    sda_low <= ~shifter[7];   // bit 0 -> pull low, bit 1 -> release
                    shifter <= {shifter[6:0], 1'b0};
                    counter <= counter + 4'b0001;
                end
            end
        end
    end
endmodule
