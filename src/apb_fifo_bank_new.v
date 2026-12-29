// =============================================================================
// apb_fifo_bank_v6.v - Reconfigurable APB FIFO Bank (0x080-0x08F, Slot 2)
//                      for JS Version 6
//
// Preserves the 128-bit (8 x 16-bit) storage budget with zero new memory:
//   - Split mode  (rx_join = 0, default): 4-deep TX FIFO (mem[0:3], 8 B) +
//                                         4-deep RX FIFO (mem[4:7], 8 B).
//   - Joined mode (rx_join = 1):          8-deep RX FIFO (mem[0:7], 16 B);
//                                         TX disabled (tx_full=1, sm_tx_empty=1,
//                                         writes to 0x080 return PSLVERR).
//
// Includes an 8-bit -> 16-bit little-endian RX byte packer so USB monitor mode
// (usb_ls_pkt) and 10 Mbit Ethernet RX (rx_frame_gate) can pack up to 16 bytes
// (a full 11 B USB LS packet or a 14 B Ethernet MAC header) into the 8-deep
// joined RX queue, with odd-byte flush on pkt_end / eof.
//
// Register map (word offset = paddr[3:0]):
//   0x0 (0x080) TX_DATA   W   Push 16-bit word to TX FIFO (PSLVERR if full/read)
//   0x4 (0x084) FIFO_CTRL RW  [0] RX_JOIN (0=split 4+4, 1=joined 8-deep RX)
//                             [2:1] RX_SRC (0=SM0, 1=USB mon, 2=Ethernet RX)
//                             [3] ETH_HDR_ONLY (cap Eth capture at 8 words/frame)
//                             [4] ETH_DROP_EN  (pulse eth_drop_err_o on full)
//                             [8] FLUSH_RX (W1P)   [9] FLUSH_TX (W1P)
//   0x8 (0x088) RX_DATA   R   Pop 16-bit word from RX FIFO (PSLVERR if empty/wr)
//   0xC (0x08C) FIFO_STAT RO  [3:0] RX_LEVEL (0..8)  [6:4] TX_LEVEL (0..4)
//                             [7] RX_JOIN  [8] PACK_ODD  [9] RX_FULL  [10] RX_EMPTY
//                             [11] TX_FULL  [12] TX_EMPTY  [14:13] RX_SRC
//   Other offsets in 0x080-0x08F return PSLVERR.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module apb_fifo_bank_v6 #(
    parameter LOCK_CTRL = 1       // 1 = FIFO_CTRL[4:0] writable only while load_mode=1
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        load_mode, // 1 = load mode, 0 = run mode

    // ---- APB Slave Interface (0x080-0x08F, Slot 2) --------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [9:0]  paddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // ---- SM0 Side (16-bit FWFT) ---------------------------------------------
    input  wire        sm_tx_pop,
    output wire [15:0] sm_tx_data,
    output wire        sm_tx_empty,
    input  wire        sm_rx_push,
    input  wire [15:0] sm_rx_data,
    output wire        sm_rx_full,

    // ---- USB Monitor Byte Stream (from usb_ls_pkt, Slot 17) -----------------
    input  wire        usb_mon_vld,
    input  wire [7:0]  usb_mon_byte,
    input  wire        usb_mon_end,

    // ---- Ethernet RX Byte Stream (from rx_frame_gate, Slot 18) --------------
    input  wire        eth_rx_vld,
    input  wire [7:0]  eth_rx_byte,
    input  wire        eth_rx_sof,
    input  wire        eth_rx_eof,

    // ---- Status & Error Outputs -> CFG+IRQ, BLACKBOX & ERR_FLAGS ------------
    output wire        tx_full,
    output wire        rx_empty,
    output wire [2:0]  tx_level,       // 0..4 (0 in joined mode)
    output wire [3:0]  rx_level,       // 0..8 (widened for 8-deep joined mode)
    output wire        tx_over_set,    // pulse: host wrote TX while full (split mode)
    output wire        rx_under_set,   // pulse: host read RX while empty
    output reg         eth_drop_err_o, // 1-clk pulse -> ERR_FLAGS[15]
    output reg         usb_ovf_err_o   // 1-clk pulse, once per packet: USB bytes lost, RX full -> ERR_FLAGS[8]
);

    // -------------------------------------------------------------------------
    // APB address decode
    // -------------------------------------------------------------------------
    localparam [3:0] OFF_TX   = 4'h0,
                     OFF_CTRL = 4'h4,
                     OFF_RX   = 4'h8,
                     OFF_STAT = 4'hC;

    wire [3:0] off     = paddr[3:0];
    wire       is_tx   = (off == OFF_TX);
    wire       is_ctrl = (off == OFF_CTRL);
    wire       is_rx   = (off == OFF_RX);
    wire       is_stat = (off == OFF_STAT);
    wire       known   = is_tx | is_ctrl | is_rx | is_stat;

    wire       acc     = psel & penable;

    // -------------------------------------------------------------------------
    // Control, storage, and pointer registers
    // -------------------------------------------------------------------------
    reg [15:0] mem [0:7];

    reg        rx_join_q;
    reg [1:0]  rx_src_q;       // 0=SM0, 1=USB monitor, 2=Ethernet RX
    reg        eth_hdr_only_q;
    reg        eth_drop_en_q;

    reg [2:0]  tx_wp, tx_rp;   // split mode TX (mod-4, [2] is wrap bit)
    reg [3:0]  rx_wp, rx_rp;   // split mode uses [2:0] (mod-4), joined uses [3:0] (mod-8)

    // Byte-to-word RX packer state
    reg        odd_q;
    reg [7:0]  pack_lo_q;
    reg [3:0]  eth_words_q;
    reg        eth_dropped_q;

    // -------------------------------------------------------------------------
    // FIFO flags, levels, and FWFT outputs
    // -------------------------------------------------------------------------
    wire tx_empty_raw = (tx_wp == tx_rp);
    wire tx_full_raw  = (tx_wp[2] != tx_rp[2]) && (tx_wp[1:0] == tx_rp[1:0]);
    wire tx_empty_eff = rx_join_q ? 1'b1 : tx_empty_raw;

    assign tx_full     = rx_join_q ? 1'b1 : tx_full_raw;
    assign sm_tx_empty = tx_empty_eff;
    assign tx_level    = rx_join_q ? 3'd0 : (tx_wp - tx_rp);
    assign sm_tx_data  = mem[{1'b0, tx_rp[1:0]}];

    wire rx_empty_s = (rx_wp[2:0] == rx_rp[2:0]);
    wire rx_full_s  = (rx_wp[2] != rx_rp[2]) && (rx_wp[1:0] == rx_rp[1:0]);
    wire rx_empty_j = (rx_wp == rx_rp);
    wire rx_full_j  = (rx_wp[3] != rx_rp[3]) && (rx_wp[2:0] == rx_rp[2:0]);

    wire rx_full_eff = rx_join_q ? rx_full_j : rx_full_s;
    assign rx_empty  = rx_join_q ? rx_empty_j : rx_empty_s;
    assign sm_rx_full = rx_full_eff;
    assign rx_level  = rx_join_q ? (rx_wp - rx_rp) : {1'b0, (rx_wp[2:0] - rx_rp[2:0])};

    wire [2:0] rx_raddr = rx_join_q ? rx_rp[2:0] : {1'b1, rx_rp[1:0]};
    wire [2:0] rx_waddr = rx_join_q ? rx_wp[2:0] : {1'b1, rx_wp[1:0]};
    wire [15:0] rx_dout = mem[rx_raddr];

    // -------------------------------------------------------------------------
    // APB error & handshake
    // -------------------------------------------------------------------------
    wire ctrl_mode_locked = (LOCK_CTRL != 0) && !load_mode;
    // In run mode with LOCK_CTRL=1, allow FLUSH pulses if mode bits aren't changing;
    // reject pure mode-config writes.
    wire ctrl_wr_bad = is_ctrl & pwrite & ctrl_mode_locked & (pwdata[9:8] == 2'b00);

    wire bad = ~known
             | (is_tx & ~pwrite)
             | (is_tx &  pwrite & tx_full)
             | (is_rx &  pwrite)
             | (is_rx & ~pwrite & rx_empty)
             | (is_stat & pwrite)
             | ctrl_wr_bad;

    assign pready      = 1'b1;
    assign pslverr     = acc & bad;
    assign tx_over_set = acc & pwrite & is_tx & tx_full & ~rx_join_q;
    assign rx_under_set = acc & ~pwrite & is_rx & rx_empty;

    wire wr_ok = acc & pwrite & ~bad;
    wire rd_rx = acc & ~pwrite & is_rx & ~rx_empty;

    wire flush_rx_cmd = wr_ok & is_ctrl & pwdata[8];
    wire flush_tx_cmd = wr_ok & is_ctrl & pwdata[9];
    wire mode_wr_en   = wr_ok & is_ctrl & ~ctrl_mode_locked;
    wire mode_switch  = mode_wr_en & ((pwdata[0] != rx_join_q) | (pwdata[2:1] != rx_src_q));

    // -------------------------------------------------------------------------
    // RX Source Mux & 8-bit -> 16-bit Packer
    // -------------------------------------------------------------------------
    wire src_sm0 = (rx_src_q == 2'd0);
    wire src_usb = (rx_src_q == 2'd1);
    wire src_eth = (rx_src_q == 2'd2);

    // Byte stream selection for USB monitor & Ethernet RX
    wire        byte_vld_sel = src_usb ? usb_mon_vld  : (src_eth ? eth_rx_vld  : 1'b0);
    wire [7:0]  byte_in_sel  = src_usb ? usb_mon_byte : eth_rx_byte;
    wire        pkt_end_sel  = src_usb ? usb_mon_end  : (src_eth ? eth_rx_eof  : 1'b0);

    wire        eth_cap_hit  = src_eth & eth_hdr_only_q & (eth_words_q >= 4'd8);
    wire        eth_mute     = src_eth & (eth_dropped_q | eth_cap_hit | eth_rx_sof);

    wire        pack_push_pair  = byte_vld_sel &  odd_q & ~eth_mute;
    wire        pack_push_same  = byte_vld_sel & ~odd_q & pkt_end_sel & ~eth_mute;
    wire        pack_push_flush = ~byte_vld_sel &  odd_q & pkt_end_sel & ~eth_mute;

    wire        rx_push_req = src_sm0 ? sm_rx_push
                                      : (pack_push_pair | pack_push_same | pack_push_flush);

    wire [15:0] rx_push_word = src_sm0         ? sm_rx_data :
                               pack_push_pair  ? {byte_in_sel, pack_lo_q} :
                               pack_push_same  ? {8'h00, byte_in_sel} :
                                                 {8'h00, pack_lo_q};

    wire        rx_push_fire = rx_push_req & ~rx_full_eff & ~flush_rx_cmd & ~mode_switch;
    wire        tx_push_fire = wr_ok & is_tx & ~tx_full & ~rx_join_q & ~flush_tx_cmd & ~mode_switch;
    wire        tx_pop_fire  = sm_tx_pop & ~tx_empty_eff & ~rx_join_q & ~flush_tx_cmd & ~mode_switch;

    // USB monitor overflow: a word was due but the queue is full. Reported once per packet.
    reg         usb_ovf_seen_q;
    wire        usb_lost = src_usb & rx_push_req & rx_full_eff & ~flush_rx_cmd & ~mode_switch;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            usb_ovf_seen_q <= 1'b0;
            usb_ovf_err_o  <= 1'b0;
        end else begin
            usb_ovf_err_o  <= usb_lost & ~usb_ovf_seen_q;
            usb_ovf_seen_q <= (usb_ovf_seen_q | usb_lost) & src_usb & ~usb_mon_end & ~mode_switch;
        end
    end

    // -------------------------------------------------------------------------
    // Sequential updates
    // -------------------------------------------------------------------------
    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 8; i = i + 1)
                mem[i] <= 16'h0000;
            rx_join_q      <= 1'b0;
            rx_src_q       <= 2'd0;
            eth_hdr_only_q <= 1'b0;
            eth_drop_en_q  <= 1'b0;
            tx_wp          <= 3'd0;
            tx_rp          <= 3'd0;
            rx_wp          <= 4'd0;
            rx_rp          <= 4'd0;
            odd_q          <= 1'b0;
            pack_lo_q      <= 8'h00;
            eth_words_q    <= 4'd0;
            eth_dropped_q  <= 1'b0;
            eth_drop_err_o <= 1'b0;
        end else begin
            eth_drop_err_o <= 1'b0;

            // ---- Mode configuration ----
            if (mode_wr_en) begin
                rx_join_q      <= pwdata[0];
                rx_src_q       <= pwdata[2:1];
                eth_hdr_only_q <= pwdata[3];
                eth_drop_en_q  <= pwdata[4];
            end

            // ---- TX pointer & memory updates ----
            if (flush_tx_cmd || mode_switch) begin
                tx_wp <= 3'd0;
                tx_rp <= 3'd0;
            end else begin
                if (tx_push_fire) begin
                    mem[{1'b0, tx_wp[1:0]}] <= pwdata;
                    tx_wp <= tx_wp + 3'd1;
                end
                if (tx_pop_fire) begin
                    tx_rp <= tx_rp + 3'd1;
                end
            end

            // ---- RX pointer, memory & byte-packer updates ----
            if (flush_rx_cmd || mode_switch) begin
                rx_wp         <= 4'd0;
                rx_rp         <= 4'd0;
                odd_q         <= 1'b0;
                pack_lo_q     <= 8'h00;
                eth_words_q   <= 4'd0;
                eth_dropped_q <= 1'b0;
            end else begin
                if (rx_push_fire) begin
                    mem[rx_waddr] <= rx_push_word;
                    rx_wp <= rx_wp + 4'd1;
                end
                if (rd_rx) begin
                    rx_rp <= rx_rp + 4'd1;
                end

                // Byte packer state (USB monitor / Ethernet RX)
                if (src_sm0) begin
                    odd_q         <= 1'b0;
                    eth_words_q   <= 4'd0;
                    eth_dropped_q <= 1'b0;
                end else begin
                    if (src_eth && eth_rx_sof) begin
                        odd_q         <= 1'b0;
                        eth_words_q   <= 4'd0;
                        eth_dropped_q <= rx_full_eff;
                        if (eth_drop_en_q && rx_full_eff)
                            eth_drop_err_o <= 1'b1;
                    end else begin
                        if (pkt_end_sel) begin
                            odd_q <= 1'b0;
                        end else if (byte_vld_sel && !eth_mute) begin
                            if (!odd_q) begin
                                pack_lo_q <= byte_in_sel;
                                odd_q     <= 1'b1;
                            end else begin
                                odd_q     <= 1'b0;
                            end
                        end

                        if (src_eth) begin
                            if (rx_push_req && rx_full_eff && !eth_dropped_q && eth_drop_en_q)
                                eth_drop_err_o <= 1'b1;
                            if (eth_rx_eof) begin
                                eth_dropped_q <= 1'b0;
                            end else if (rx_push_req && rx_full_eff) begin
                                eth_dropped_q <= 1'b1;
                            end
                            if (rx_push_fire && (eth_words_q != 4'hF))
                                eth_words_q <= eth_words_q + 4'd1;
                        end
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // APB readback mux
    // -------------------------------------------------------------------------
    always @(*) begin
        prdata = 16'h0000;
        if (psel && !pwrite) begin
            case (off)
                OFF_CTRL:
                    prdata = {11'd0, eth_drop_en_q, eth_hdr_only_q, rx_src_q, rx_join_q};
                OFF_RX:
                    if (!rx_empty) prdata = rx_dout;
                OFF_STAT:
                    prdata = {1'b0, rx_src_q, tx_empty_eff, tx_full, rx_empty,
                              rx_full_eff, odd_q, rx_join_q, tx_level, rx_level};
                default:
                    prdata = 16'h0000;
            endcase
        end
    end

endmodule

`default_nettype wire
