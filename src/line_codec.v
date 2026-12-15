// line_codec: bit stuffing + NRZI for the protocol helper
//   TX chain: bit_in -> bit_stuff_tx -> nrzi_enc -> lvl_o
//   RX chain: rx_lvl -> nrzi_dec -> bit_unstuff_rx -> rx_bit_o / rx_vld_o
// Presets:
//   USB LS : stuff_en=1 stuff_any=0 stuff_run=6  nrzi_en=1 nrzi_tog1=0 idle=1 (J)
//   HDLC   : stuff_en=1 stuff_any=0 stuff_run=5
//   CAN    : stuff_en=1 stuff_any=1 stuff_run=5  nrzi_en=0  (set bypass after CRC)
// stuff_run must be >= 2.

// ---------------------------------------------------------------------
module bit_stuff_tx (
    input  wire       clk,
    input  wire       rst,           // active low
    input  wire       cfg_en,
    input  wire       cfg_any,       // 0: count 1s, insert 0   1: any polarity, insert complement
    input  wire [3:0] cfg_run,       // run length that triggers a stuff bit
    input  wire       bypass,        // dynamic: pass through (CAN after CRC)
    input  wire       tx_en,         // frame active (clears state while low)
    input  wire       tick,          // end of a bit time
    input  wire       bit_in,        // bit from SM0 / parity slot for this bit time
    output wire       stuff_o,       // this bit time carries a stuff bit
    output wire       stall_o,       // upstream must hold (do not shift OSR)
    output wire       bit_o
);
    reg       pend;                  // this bit time is a stuff bit
    reg       last;
    reg [3:0] cnt;

    wire       act       = cfg_en & ~bypass & tx_en;
    wire       stuff_val = cfg_any ? ~last : 1'b0;
    wire       b         = stuff_o ? stuff_val : bit_in;
    wire       same      = (cnt != 4'd0) && (b == last);
    wire [3:0] cnt_n     = cfg_any ? (same ? cnt + 4'd1 : 4'd1)
                                   : (b    ? cnt + 4'd1 : 4'd0);

    assign stuff_o = act & pend;
    assign stall_o = stuff_o;
    assign bit_o   = b;

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            pend <= 1'b0; last <= 1'b0; cnt <= 4'd0;
        end else if (!act) begin
            pend <= 1'b0; last <= 1'b0; cnt <= 4'd0;
        end else if (tick) begin
            last <= b;
            cnt  <= cnt_n;
            pend <= (cnt_n == cfg_run);   // a stuff bit itself never reaches run (>= 2)
        end
    end
endmodule

// ---------------------------------------------------------------------
module nrzi_enc (
    input  wire clk,
    input  wire rst,
    input  wire cfg_en,
    input  wire cfg_tog1,            // 0: bit 0 = transition (USB)   1: bit 1 = transition
    input  wire cfg_idle,            // line level while idle (USB J = 1)
    input  wire tx_en,
    input  wire tick,
    input  wire bit_in,              // after stuffing
    output wire lvl_o                // level to drive during this bit time
);
    reg  lvl_q;
    wire toggle = cfg_tog1 ? bit_in : ~bit_in;
    wire lvl_n  = lvl_q ^ toggle;

    assign lvl_o = cfg_en ? (tx_en ? lvl_n : lvl_q) : bit_in;

    always @(posedge clk or negedge rst) begin
        if (!rst)                    lvl_q <= 1'b1;
        else if (!tx_en)             lvl_q <= cfg_idle;
        else if (tick && cfg_en)     lvl_q <= lvl_n;
    end
endmodule

// ---------------------------------------------------------------------
module nrzi_dec (
    input  wire clk,
    input  wire rst,
    input  wire cfg_en,
    input  wire cfg_tog1,
    input  wire cfg_idle,
    input  wire rx_en,               // frame active (SOP seen)
    input  wire rx_tick,             // sample strobe from clock recovery
    input  wire rx_lvl,              // sampled line level
    output reg  bit_o,
    output reg  vld_o                // 1-clk pulse, bit_o valid
);
    reg  prev;
    wire trans = rx_lvl ^ prev;
    wire dec   = cfg_tog1 ? trans : ~trans;

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            prev <= 1'b1; bit_o <= 1'b0; vld_o <= 1'b0;
        end else begin
            vld_o <= 1'b0;
            if (!rx_en) begin
                prev <= cfg_idle;    // bus idle before the first bit
            end else if (rx_tick) begin
                prev  <= rx_lvl;
                bit_o <= cfg_en ? dec : rx_lvl;
                vld_o <= 1'b1;
            end
        end
    end
endmodule

// ---------------------------------------------------------------------
module bit_unstuff_rx (
    input  wire       clk,
    input  wire       rst,
    input  wire       cfg_en,
    input  wire       cfg_any,
    input  wire [3:0] cfg_run,
    input  wire       bypass,
    input  wire       rx_en,
    input  wire       bit_in,
    input  wire       vld_in,
    output reg        bit_o,         // data bits only
    output reg        vld_o,
    output reg        drop_o,        // a stuff bit was removed (no data shifted)
    output reg        err_o          // stuffing violation
);
    reg       skip;                  // next bit must be a stuff bit
    reg       last;
    reg [3:0] cnt;

    wire       act      = cfg_en & ~bypass;
    wire       same     = (cnt != 4'd0) && (bit_in == last);
    wire [3:0] cnt_n    = cfg_any ? (same ? cnt + 4'd1 : 4'd1)
                                  : (bit_in ? cnt + 4'd1 : 4'd0);
    wire       stuff_ok = cfg_any ? (bit_in != last) : ~bit_in;

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            skip <= 1'b0; last <= 1'b0; cnt <= 4'd0;
            bit_o <= 1'b0; vld_o <= 1'b0; drop_o <= 1'b0; err_o <= 1'b0;
        end else begin
            vld_o <= 1'b0; drop_o <= 1'b0; err_o <= 1'b0;
            if (!rx_en || !act) begin
                skip <= 1'b0; last <= 1'b0; cnt <= 4'd0;
                if (rx_en && vld_in) begin       // stuffing off or bypassed: pass through
                    bit_o <= bit_in;
                    vld_o <= 1'b1;
                end
            end else if (vld_in) begin
                last <= bit_in;
                cnt  <= cnt_n;
                if (skip) begin
                    skip   <= 1'b0;
                    drop_o <= 1'b1;
                    err_o  <= ~stuff_ok;
                end else begin
                    bit_o <= bit_in;
                    vld_o <= 1'b1;
                    skip  <= (cnt_n == cfg_run);
                end
            end
        end
    end
endmodule

// ---------------------------------------------------------------------
module line_codec (
    input  wire       clk,
    input  wire       rst,
    // config (register bus)
    input  wire       stuff_en,
    input  wire       stuff_any,
    input  wire [3:0] stuff_run,
    input  wire       nrzi_en,
    input  wire       nrzi_tog1,
    input  wire       idle_lvl,
    // dynamic
    input  wire       bypass,        // stuffing off for the rest of the frame
    // TX
    input  wire       tx_en,
    input  wire       tick,          // bit-time end (divided clock)
    input  wire       tx_bit_in,     // from OSR / parity slot mux
    output wire       tx_stall_o,    // OR into SM0 stall (with parity_slot stall_o)
    output wire       tx_stuff_o,    // current bit time is a stuff bit
    output wire       tx_data_tick,  // tick for parity_slot (stuff bit times excluded)
    output wire       tx_lvl_o,      // level to drive
    // RX
    input  wire       rx_en,
    input  wire       rx_tick,
    input  wire       rx_lvl,
    output wire       rx_bit_o,
    output wire       rx_vld_o,
    output wire       rx_drop_o,
    output wire       rx_stuff_err_o
);
    wire s_bit;

    bit_stuff_tx u_stx (
        .clk(clk), .rst(rst), .cfg_en(stuff_en), .cfg_any(stuff_any),
        .cfg_run(stuff_run), .bypass(bypass), .tx_en(tx_en), .tick(tick),
        .bit_in(tx_bit_in), .stuff_o(tx_stuff_o), .stall_o(tx_stall_o),
        .bit_o(s_bit));

    assign tx_data_tick = tick & ~tx_stuff_o;

    nrzi_enc u_enc (
        .clk(clk), .rst(rst), .cfg_en(nrzi_en), .cfg_tog1(nrzi_tog1),
        .cfg_idle(idle_lvl), .tx_en(tx_en), .tick(tick),
        .bit_in(s_bit), .lvl_o(tx_lvl_o));

    wire d_bit, d_vld;

    nrzi_dec u_dec (
        .clk(clk), .rst(rst), .cfg_en(nrzi_en), .cfg_tog1(nrzi_tog1),
        .cfg_idle(idle_lvl), .rx_en(rx_en), .rx_tick(rx_tick),
        .rx_lvl(rx_lvl), .bit_o(d_bit), .vld_o(d_vld));

    bit_unstuff_rx u_ust (
        .clk(clk), .rst(rst), .cfg_en(stuff_en), .cfg_any(stuff_any),
        .cfg_run(stuff_run), .bypass(bypass), .rx_en(rx_en),
        .bit_in(d_bit), .vld_in(d_vld),
        .bit_o(rx_bit_o), .vld_o(rx_vld_o),
        .drop_o(rx_drop_o), .err_o(rx_stuff_err_o));
endmodule
