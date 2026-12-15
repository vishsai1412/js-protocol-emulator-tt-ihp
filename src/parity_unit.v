`default_nettype none
module parity_unit #(parameter WIDTH = 16)(
    input wire [WIDTH-1:0] data,
    input wire [WIDTH-1:0] mask,
    input wire scheme,check,rx_parity, //scheme 1 = odd parity and 0 = even parity
    output wire parity_bit,
    output wire parity_err  
);
    wire one_odd = ^(data & mask); // shows number of ones in the data packet

    assign parity_bit = one_odd ^ scheme; 
    assign parity_err = check & (parity_bit != rx_parity); 
endmodule
`default_nettype wire