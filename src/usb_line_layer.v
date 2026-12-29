// USB low-speed line layer (1.5 Mbit/s, 50 MHz clk)
//
// RX: D+/D-  -> line state -> bit timer -> NRZI decode -> unstuff -> RX FSM -> bits
// TX: bits   -> stuff -> NRZI encode -> SYNC / DATA / EOP -> D+/D-
//
// Packet + protocol sees only the bits between SYNC and EOP (PID to CRC).
// Ports follow the "Line layer contract" in usb_ls_pkt.v.
//
// TX handshake:
//   - Hold tx_en high for the whole packet, with the first bit on tx_bit.
//   - SYNC starts once the line has been idle (J) for 2 bit times, so a reply
//     never collides with the end of the PC's EOP.
//   - tx_take pulses for one clock when tx_bit is taken. Put the next bit on
//     tx_bit, or drop tx_en to end the packet, on the following clock.
//   - tx_busy stays high until the EOP is finished and the wires are released.
`timescale 1ns/1ps
module usb_line_layer (
    input  wire clk,
    input  wire rst_n,          // active low, async assert, sync release (rst_n_s)

    input  wire usb_en,         // from USB regs

    input  wire dp_in,          // from IO map, already 2-FF synced
    input  wire dm_in,

    input  wire tx_en,          // from packet + protocol
    input  wire tx_bit,

    output wire dp_out,         // to IO map
    output wire dm_out,
    output wire tx_oe,

    output wire tx_take,        // to packet + protocol
    output wire tx_busy,

    output wire bit_tick,       // one pulse per bit time, always running
    output wire [1:0] ln_state, // 0 SE0, 1 J, 2 K, 3 both high
    output wire rx_active,      // high from the end of SYNC to the EOP
    output wire rx_bit_vld,
    output wire rx_bit,
    output wire rx_eop,         // also sent after a packet with rx_err
    output wire rx_err          // stuffing error
);

    // Line states (low speed: J = D- high, K = D+ high)
    localparam [1:0] LS_J   = 2'b00;
    localparam [1:0] LS_K   = 2'b01;
    localparam [1:0] LS_SE0 = 2'b10;
    localparam [1:0] LS_ILL = 2'b11;

    localparam [3:0] SE0_MIN   = 4'd11;  // 11 clocks = 220 ns
    localparam [5:0] BIT_LAST  = 6'd32;  // 0..32 = 33 clocks per bit
    localparam [5:0] BIT_MID   = 6'd16;  // sample point
    localparam [2:0] STUFF_MAX = 3'd6;   // a stuffed 0 follows six 1s

    // ======================================================================
    //                               RX PATH
    // ======================================================================

    // ---------------- 1. Line state decode ----------------
    reg [1:0] line_state;

    always @(*) begin
        case ({dp_in, dm_in})
            2'b01:   line_state = LS_J;
            2'b10:   line_state = LS_K;
            2'b00:   line_state = LS_SE0;
            default: line_state = LS_ILL;
        endcase
    end

    wire is_j    = (line_state == LS_J);
    wire is_k    = (line_state == LS_K);
    wire se0_raw = (line_state == LS_SE0);

    // ---------------- 2. Last J/K and edge ----------------
    reg  prev_k;                        // 0 = J, 1 = K
    wire usb_edge = (is_j && prev_k) || (is_k && !prev_k);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)    prev_k <= 1'b0;  // idle = J
        else if (is_j) prev_k <= 1'b0;
        else if (is_k) prev_k <= 1'b1;
        // SE0 / illegal: hold
    end

    // ---------------- 3. SE0 filter ----------------
    reg [3:0] se0_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                  se0_cnt <= 4'd0;
        else if (!se0_raw)           se0_cnt <= 4'd0;
        else if (se0_cnt != SE0_MIN) se0_cnt <= se0_cnt + 4'd1;
        // at SE0_MIN: hold
    end

    wire se0 = (se0_cnt == SE0_MIN);

    // Line state for packet + protocol. Until an SE0 has passed the filter,
    // the last J/K is reported.
    assign ln_state = se0                    ? 2'd0 :
                      (line_state == LS_ILL) ? 2'd3 :
                      (is_k || (se0_raw && prev_k)) ? 2'd2 : 2'd1;

    // ---------------- 4. Bit timer ----------------
    // Every J/K edge marks the start of a bit, so it restarts the count.
    reg [5:0] bit_timer;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                     bit_timer <= 6'd0;
        else if (usb_edge)              bit_timer <= 6'd0;
        else if (bit_timer == BIT_LAST) bit_timer <= 6'd0;
        else                            bit_timer <= bit_timer + 6'd1;
    end

    // One pulse per bit, at mid-bit. RX samples only a valid J or K.
    assign bit_tick = (bit_timer == BIT_MID);
    wire   sample   = bit_tick && (is_j || is_k);

    // ---------------- 5. NRZI decode ----------------
    reg  prev_sample;                   // line at the last sample: 0 = J, 1 = K
    wire decoded_bit = (is_k == prev_sample);   // same = 1, changed = 0

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)      prev_sample <= 1'b0;
        else if (sample) prev_sample <= is_k;
    end

    // ---------------- 6. Bit unstuff ----------------
    // Free-running: the last 1 of SYNC is counted without a special case.
    reg [2:0] rx_ones_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                             rx_ones_cnt <= 3'd0;
        else if (sample) begin
            if (rx_ones_cnt == STUFF_MAX)       rx_ones_cnt <= 3'd0;
            else if (decoded_bit)               rx_ones_cnt <= rx_ones_cnt + 3'd1;
            else                                rx_ones_cnt <= 3'd0;
        end
    end

    wire bit_ok    = sample && (rx_ones_cnt != STUFF_MAX);
    wire stuff_bad = sample && (rx_ones_cnt == STUFF_MAX) && decoded_bit;

    // ---------------- 7. SYNC detect ----------------
    // SYNC decodes to 00000001. Only the last three bits are checked, because
    // the first ones can be lost.
    reg [1:0] prev_decoded_bits;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)      prev_decoded_bits <= 2'b11;
        else if (sample) prev_decoded_bits <= {prev_decoded_bits[0], decoded_bit};
    end

    wire sync_done = sample && decoded_bit && (prev_decoded_bits == 2'b00);

    // ---------------- 8. RX FSM ----------------
    localparam [2:0] RX_IDLE = 3'd0,
                     RX_SYNC = 3'd1,
                     RX_DATA = 3'd2,
                     RX_EOP  = 3'd3,
                     RX_ERR  = 3'd4;

    reg [2:0] rx_state;
    reg [2:0] rx_next;

    // Deaf while disabled or while we are the one driving the wires
    wire rx_off = !usb_en || tx_oe;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rx_state <= RX_IDLE;
        else        rx_state <= rx_next;
    end

    always @(*) begin
        rx_next = rx_state;
        if (rx_off) begin
            rx_next = RX_IDLE;
        end else begin
            case (rx_state)
                RX_IDLE: if (usb_edge && is_k) rx_next = RX_SYNC;
                RX_SYNC: if (se0)              rx_next = RX_IDLE;
                         else if (sync_done)   rx_next = RX_DATA;
                RX_DATA: if (se0)              rx_next = RX_EOP;
                         else if (stuff_bad)   rx_next = RX_ERR;
                RX_EOP:  if (is_j)             rx_next = RX_IDLE;
                RX_ERR:  if (se0)              rx_next = RX_EOP;
                default:                       rx_next = RX_IDLE;
            endcase
        end
    end

    assign rx_bit     = decoded_bit;    // only meaningful when rx_bit_vld = 1
    assign rx_active  = !rx_off && ((rx_state == RX_DATA) || (rx_state == RX_ERR));
    assign rx_bit_vld = !rx_off && (rx_state == RX_DATA) && bit_ok;
    assign rx_err     = !rx_off && (rx_state == RX_DATA) && stuff_bad;
    assign rx_eop     = !rx_off && (rx_state == RX_EOP)  && is_j;

    // ======================================================================
    //                               TX PATH
    // ======================================================================

    localparam [2:0] TX_IDLE = 3'd0,
                     TX_SYNC = 3'd1,    // 8 bits: 00000001
                     TX_DATA = 3'd2,    // packet bits + stuffed 0s
                     TX_SE0  = 3'd3,    // EOP: 2 bits of SE0
                     TX_J    = 3'd4;    // EOP: 1 bit of J, then release

    reg [2:0] tx_state;
    reg [2:0] tx_next;

    // ---------------- 9. TX bit timer ----------------
    // 33 + 33 + 34 = 100 clocks for 3 bits, exactly 1.5 Mbit/s on average.
    // While idle, the same timer measures the reply gap: it restarts whenever
    // the line is not a steady J, and stops at tx_phase = 2 (2 bit times).
    reg [5:0] tx_timer;
    reg [1:0] tx_phase;                 // 0, 1: 33 clocks, 2: 34 clocks

    wire tx_bit_end = (tx_timer == ((tx_phase == 2'd2) ? BIT_LAST + 6'd1 : BIT_LAST));
    wire tx_tick    = (tx_state != TX_IDLE) && tx_bit_end;
    wire tx_gap_ok  = (tx_state == TX_IDLE) && (tx_phase == 2'd2) && is_j;
    wire tx_start   = tx_gap_ok && tx_en;
    wire tx_restart = tx_start || (tx_next == TX_IDLE &&
                                   (tx_state != TX_IDLE || !is_j || usb_edge));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_timer <= 6'd0;
            tx_phase <= 2'd0;
        end else if (tx_restart) begin
            tx_timer <= 6'd0;
            tx_phase <= 2'd0;
        end else if (tx_gap_ok) begin
            tx_timer <= 6'd0;           // gap done: wait here for tx_en
        end else if (tx_bit_end) begin
            tx_timer <= 6'd0;
            tx_phase <= (tx_phase == 2'd2) ? 2'd0 : tx_phase + 2'd1;
        end else begin
            tx_timer <= tx_timer + 6'd1;
        end
    end

    // ---------------- 10. What goes on the wire next ----------------
    reg [2:0] tx_cnt;                   // bit number inside SYNC and SE0
    reg [2:0] tx_ones_cnt;

    // End of the last SYNC bit, or of any data bit: choose the next one.
    // Stuffing comes first, so a packet ending in six 1s still gets its 0.
    wire tx_slot  = tx_tick && ((tx_state == TX_DATA) ||
                                ((tx_state == TX_SYNC) && (tx_cnt == 3'd7)));
    wire tx_stuff = tx_slot && (tx_ones_cnt == STUFF_MAX);
    wire tx_accept  = tx_slot && (tx_ones_cnt != STUFF_MAX) &&  tx_en;
    wire tx_end   = tx_slot && (tx_ones_cnt != STUFF_MAX) && !tx_en;

    // SYNC bits 0..6 are 0, bit 7 is 1. tx_cnt is the bit now on the wire.
    wire tx_sync0 = tx_tick && (tx_state == TX_SYNC) && (tx_cnt <  3'd6);
    wire tx_sync1 = tx_tick && (tx_state == TX_SYNC) && (tx_cnt == 3'd6);

    wire tx_send0 = tx_start || tx_sync0 || tx_stuff || (tx_accept && !tx_bit);
    wire tx_send1 = tx_sync1 || (tx_accept && tx_bit);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                      tx_cnt <= 3'd0;
        else if (tx_start || tx_end)     tx_cnt <= 3'd0;
        else if (tx_tick)                tx_cnt <= tx_cnt + 3'd1;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                      tx_ones_cnt <= 3'd0;
        else if (tx_send0)               tx_ones_cnt <= 3'd0;
        else if (tx_send1)               tx_ones_cnt <= tx_ones_cnt + 3'd1;
    end

    // ---------------- 11. TX FSM ----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) tx_state <= TX_IDLE;
        else        tx_state <= tx_next;
    end

    always @(*) begin
        tx_next = tx_state;
        if (!usb_en) begin
            tx_next = TX_IDLE;
        end else begin
            case (tx_state)
                TX_IDLE: if (tx_start)                    tx_next = TX_SYNC;
                TX_SYNC: if (tx_end)                      tx_next = TX_SE0;
                         else if (tx_slot)                tx_next = TX_DATA;
                TX_DATA: if (tx_end)                      tx_next = TX_SE0;
                TX_SE0:  if (tx_tick && tx_cnt == 3'd1)   tx_next = TX_J;
                TX_J:    if (tx_tick)                     tx_next = TX_IDLE;
                default:                                  tx_next = TX_IDLE;
            endcase
        end
    end

    // ---------------- 12. NRZI encode + pad registers ----------------
    // All three pad signals come straight from flops, so they cannot glitch.
    reg dp_q, dm_q, oe_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {dp_q, dm_q} <= 2'b01;                              // J
            oe_q         <= 1'b0;
        end else begin
            oe_q <= (tx_next != TX_IDLE);
            if (tx_next == TX_IDLE || tx_next == TX_J)
                                        {dp_q, dm_q} <= 2'b01;  // J
            else if (tx_next == TX_SE0) {dp_q, dm_q} <= 2'b00;  // SE0
            else if (tx_send0)          {dp_q, dm_q} <= {~dp_q, ~dm_q};
            // sending a 1: hold
        end
    end

    assign dp_out   = dp_q;
    assign dm_out   = dm_q;
    assign tx_oe    = oe_q;
    assign tx_busy  = oe_q;
    assign tx_take  = usb_en && tx_accept;

endmodule