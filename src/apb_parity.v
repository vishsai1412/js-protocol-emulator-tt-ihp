// apb_parity.v - APB slave (word 0x0C0-0x0CF): register file + SM snoop around parity_unit
//
//  Off  Name    Access  Bits
//  0x00 CTRL    RW      [0] ODD        1 = odd parity
//                       [1] TAP_EN     SM snoop latches DATA and runs checks
//                       [2] INWORD     parity bit rides inside the IN chunk (last bit on the wire)
//                       [3] CHECK      W1: compare RXPAR to parity of DATA&MASK (reads 0)
//  0x01 MASK    RW      1 = bit counts                          reset 0x00FF
//  0x02 DATA    RW      word (tap latches here)                 reset 0
//  0x03 RXPAR   RW      [0] received parity bit (tap latches here)
//  0x04 RESULT  R       [0] parity bit to append for DATA&MASK (generate mode)
//  0x05 STATUS  R/W1C   [0] err (sticky)
//
// Tap mode (TAP_EN=1), IN chunks check, OUT chunks only latch DATA:
//   separate bit : chunk n>1 latches DATA, then a 1-bit IN chunk is the parity bit -> check
//   INWORD       : one IN chunk n>1 = data + parity bit; data keeps all but the last wire bit -> check
// The check fires one clock after the event, so parity_err_set is a clean registered pulse.
`default_nettype none
module apb_parity #(
    parameter ADDR_W = 10,
    parameter DATA_W = 16
)(
    input  wire              clk, rst_n,
    input  wire [ADDR_W-1:0] paddr,
    input  wire              psel, penable, pwrite,
    input  wire [DATA_W-1:0] pwdata,
    output reg  [DATA_W-1:0] prdata,
    output wire              pready,
    output wire              pslverr,
    // SM snoop tap (same bus as apb_crc)
    input  wire              tap_vld,
    input  wire [15:0]       tap_data,
    input  wire [4:0]        tap_n,
    input  wire              tap_lsb,
    input  wire              tap_is_out,
    // to ERR flags / BLACKBOX
    output wire              parity_err_set,   // pulse: parity mismatch found
    output wire              parity_bit_o      // parity bit for the current DATA&MASK (protocol helper hook)
);
    wire [3:0] off = paddr[3:0];
    wire acc = psel & penable;
    wire wr  = acc & pwrite;
    assign pready = 1'b1;

    reg [15:0] mask_q, data_q;
    reg        odd_q, tap_en_q, inword_q, rx_q, err_q, pend_q, have_q;

    wire is_ctrl = (off == 4'h0), is_mask = (off == 4'h1), is_data = (off == 4'h2),
         is_rx   = (off == 4'h3), is_res  = (off == 4'h4), is_stat = (off == 4'h5);
    wire known = is_ctrl | is_mask | is_data | is_rx | is_res | is_stat;

    // ---- tap decode
    wire [4:0] n_n    = (tap_n == 5'd0 || tap_n > 5'd16) ? 5'd16 : tap_n;
    wire       tap_go = tap_en_q & tap_vld;
    wire       t_bit  = tap_go & ~tap_is_out & ~inword_q & (n_n == 5'd1);   // lone parity bit
    wire       t_word_in  = tap_go & ~tap_is_out &  inword_q & (n_n > 5'd1);
    wire       t_word_dat = tap_go & ~inword_q & (n_n > 5'd1);              // data chunk, IN or OUT
    // last bit on the wire: lsb-first -> chunk bit n-1, msb-first -> chunk bit 0
    wire [3:0] lastb  = tap_lsb ? (n_n[3:0] - 4'd1) : 4'd0;
    wire [15:0] lastm = 16'h0001 << lastb;

    wire do_check = wr & is_ctrl & pwdata[3];

    // ---- engine (user's block)
    wire pbit, perr;
    parity_unit #(.WIDTH(16)) u_par (.data(data_q), .mask(mask_q), .scheme(odd_q),
        .check(pend_q), .rx_parity(rx_q), .parity_bit(pbit), .parity_err(perr));
    assign parity_err_set = perr;
    assign parity_bit_o   = pbit;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mask_q <= 16'h00FF; data_q <= 16'h0000;
            odd_q <= 1'b0; tap_en_q <= 1'b0; inword_q <= 1'b0; rx_q <= 1'b0;
            err_q <= 1'b0; pend_q <= 1'b0; have_q <= 1'b0;
        end else begin
            pend_q <= 1'b0;

            if (wr) begin
                if (is_ctrl) begin odd_q <= pwdata[0]; tap_en_q <= pwdata[1]; inword_q <= pwdata[2]; end
                if (is_mask) mask_q <= pwdata;
                if (is_data) begin data_q <= pwdata; have_q <= 1'b1; end
                if (is_rx)   rx_q   <= pwdata[0];
                if (is_stat && pwdata[0]) err_q <= 1'b0;
            end
            if (do_check) pend_q <= 1'b1;
            if (perr) err_q <= 1'b1;            // set wins over a same-cycle W1C

            // tap overrides host writes in the same cycle
            if (t_word_in) begin
                data_q <= tap_lsb ? (tap_data & ~lastm) : (tap_data >> 1);   // changed: MSB-first data is right-aligned so MASK 0x00FF covers all 8 data bits (was: tap_data & ~lastm)
                rx_q   <= |(tap_data & lastm);
                have_q <= 1'b1;
                pend_q <= 1'b1;
            end else if (t_word_dat) begin
                data_q <= tap_data;
                have_q <= 1'b1;
            end else if (t_bit) begin
                rx_q   <= tap_data[0];
                pend_q <= have_q | do_check;   // changed: keep a host CHECK written in the same clock as a tap parity bit (was: have_q)
            end
        end
    end

    always @(*) begin
        prdata = 16'h0000;
        case (off)
            4'h0: prdata = {12'h000, 1'b0, inword_q, tap_en_q, odd_q};
            4'h1: prdata = mask_q;
            4'h2: prdata = data_q;
            4'h3: prdata = {15'h0000, rx_q};
            4'h4: prdata = {15'h0000, pbit};
            4'h5: prdata = {15'h0000, err_q};
            default: prdata = 16'h0000;
        endcase
    end

    wire bad = ~known | (is_res & pwrite);
    assign pslverr = acc & bad;
endmodule
`default_nettype wire
