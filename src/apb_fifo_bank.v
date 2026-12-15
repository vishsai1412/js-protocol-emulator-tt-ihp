// apb_fifo_bank.v - APB slave (0x080-0x08F, slot 2) + 1 TX FIFO (host->SM) + 1 RX FIFO (SM->host)
// 0x080 (off 0x0) TX     W : push  (PSLVERR if full, data dropped; read -> PSLVERR)
// 0x088 (off 0x8) RX     R : pop   (PSLVERR if empty, data undefined; write -> PSLVERR)
// FIFO flags, levels and error flags are read through CFG+IRQ (FSTAT 0x042, SM window).
module apb_fifo_bank #(parameter AB = 2) (
    input  wire        clk, rst_n,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [9:0]  paddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        psel, penable, pwrite,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,
    // SM side
    input  wire        sm_tx_pop,
    output wire [15:0] sm_tx_data,
    output wire        sm_tx_empty,
    input  wire        sm_rx_push,
    input  wire [15:0] sm_rx_data,
    output wire        sm_rx_full,
    // status to CFG/IRQ
    output wire        tx_full,
    output wire        rx_empty,
    output wire [AB:0] tx_level,
    output wire [AB:0] rx_level,
    output wire        tx_over_set,   // pulse: host wrote TX while full (data dropped)
    output wire        rx_under_set   // pulse: host read RX while empty
);
    wire [3:0] off = paddr[3:0];   // window 0x080-0x08F (decoded in apb_interconnect)
    wire acc   = psel & penable;
    wire is_tx = (off == 4'h0);
    wire is_rx = (off == 4'h8);
    assign pready = 1'b1;

    wire        tx_empty, rx_full;
    wire [15:0] rx_dout;

    sync_fifo #(16, AB) u_tx (.clk(clk), .rst_n(rst_n),
        .push(acc & pwrite & is_tx), .din(pwdata),
        .pop(sm_tx_pop), .dout(sm_tx_data),
        .full(tx_full), .empty(tx_empty), .level(tx_level));
    sync_fifo #(16, AB) u_rx (.clk(clk), .rst_n(rst_n),
        .push(sm_rx_push), .din(sm_rx_data),
        .pop(acc & ~pwrite & is_rx), .dout(rx_dout),
        .full(rx_full), .empty(rx_empty), .level(rx_level));

    assign sm_tx_empty = tx_empty;
    assign sm_rx_full  = rx_full;
    assign tx_over_set  = acc &  pwrite & is_tx & tx_full;
    assign rx_under_set = acc & ~pwrite & is_rx & rx_empty;

    always @(*) begin
        prdata = 16'h0000;
        if (psel & is_rx & ~pwrite & ~rx_empty) prdata = rx_dout;
    end

    wire bad = (is_tx & pwrite & tx_full) | (is_tx & ~pwrite) |
               (is_rx & pwrite) | (is_rx & ~pwrite & rx_empty) |
               ~(is_tx | is_rx);
    assign pslverr = acc & bad;

`ifdef FORMAL
    always @(*) begin
        assert(pready == 1'b1);
        if (!psel || !penable) begin
            assert(!pslverr);
            assert(!tx_over_set);
            assert(!rx_under_set);
        end
        if (!psel || pwrite || !is_rx || rx_empty)
            assert(prdata == 16'h0000);
        assert(!(tx_full && sm_tx_empty));
        assert(!(sm_rx_full && rx_empty));
    end
`endif
endmodule
