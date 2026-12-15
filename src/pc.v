`timescale 1ns/1ps
`default_nettype none // if there is a stray signal, verilog would assume it as a wire so to avoid that, this has been done

module pc (
    input penable, // this will come from config regs 
    input stall,   // this will happen when there is a WAIT instruction 
    input [4:0] din, // this is the address that comes in with the jump instruction
    input clk,      
    input rst,
    input jmp, // the JUMP instruction
    input [4:0] pend, // in the instruction, this denotes the end of a program
    input [4:0] wrap_target, // after end, the pc goes back to this address

    output [4:0] dout
);

reg [4:0] addr; // the pc reg itself 
// i took this as 5 bits as we have decided a 32 deep memory so we need 2^5

assign dout = addr; // address of the instruction being executed (drives imem)

always @(posedge clk) begin // synchronous resetting done here dei!
    if(rst)
        addr <=0;    
    else if (penable && !stall) begin
        if (jmp)
            addr <= din;
        else if (addr==pend)
            addr <= wrap_target;
        else
            addr <= addr+1;
    end    
end
`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(posedge clk) begin
    if (f_past_valid && !rst)
      assert (dout <= 5'd31);
  end
`endif

endmodule
`default_nettype wire
