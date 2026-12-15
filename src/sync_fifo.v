// sync_fifo.v - first-word-fall-through synchronous FIFO (depth 2**AB)
module sync_fifo #(parameter W = 16, parameter AB = 2) (
    input  wire         clk, rst_n,
    input  wire         push,
    input  wire [W-1:0] din,
    input  wire         pop,
    output wire [W-1:0] dout,
    output wire         full, empty,
    output wire [AB:0]  level           // entries currently stored
);
    reg [W-1:0] mem [0:(1<<AB)-1];
    reg [AB:0] wp, rp;
    assign empty = (wp == rp);
    assign full  = (wp[AB] != rp[AB]) && (wp[AB-1:0] == rp[AB-1:0]);
    assign level = wp - rp;
    assign dout  = mem[rp[AB-1:0]];
    always @(posedge clk) if (push && !full) mem[wp[AB-1:0]] <= din;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin wp <= 0; rp <= 0; end
        else begin
            if (push && !full)  wp <= wp + 1'b1;
            if (pop  && !empty) rp <= rp + 1'b1;
        end

`ifdef FORMAL
    reg f_past_valid;
    initial f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);

    always @(*) begin
        assert(level <= (1 << AB));
        assert(!(full && empty));
        assert(empty == (level == 0));
        assert(full  == (level == (1 << AB)));
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            assert(wp == 0 && rp == 0);
        end else if (f_past_valid && $past(rst_n)) begin
            if ($past(full && push && !pop))
                assert(wp == $past(wp));
            if ($past(empty && pop && !push))
                assert(rp == $past(rp));
            if ($past(push && !full && pop && !empty))
                assert(level == $past(level));
        end
    end
`endif
endmodule
