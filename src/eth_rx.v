// eth_rx.v - Ethernet RX, interconnect slot 18 (0x180-0x18F): RX frame gate + registers + routing.
//
//   rmii_rx -> rx_frame_gate -> bits  -> ADDR_MATCH (48-bit MAC filter) -> eth_accept
//                            -> bytes -> CRC engine (CRC-32) and FIFO bank (RX_SRC = 2)
//
// APB3 slave, 10-bit word address (decodes paddr[3:0]), 16-bit data, zero wait states.
//   Off  Name      Acc    Bits                                                              Reset
//   0x0  ETH_CTRL  RW     [0] EN        run the frame gate                                    0
//                         [1] MAC_FILT  keep only frames accepted by ADDR_MATCH               0
//                                       (needs AM CTRL.en = 1, eth_mode = 1, auto_rearm = 1)
//                         [2] CRC_EN    the CRC engine belongs to Ethernet: CRC-32 seed at    0
//                                       SOF, residue check at EOF (needs CRC CTRL = 0x0008)
//   0x1  ETH_STAT  R/W1C  [0] FRAME     a kept frame ended (W1C) -> irq_o, IRQ_OUT bit 13
//                         [1] GOOD      last kept frame: aligned, and CRC correct if CRC_EN (RO)
//                         [2] ALIGN_ERR last kept frame: did not end on a byte boundary (RO)
//                         [3] ACTIVE    a frame is being received now (RO)
//   Other offsets: PSLVERR.
//
// Kept frame: every frame when MAC_FILT = 0; only accepted ones when MAC_FILT = 1. Frames that are
// not kept leave no trace: nothing in the FIFO, no flag, no CRC error, no drop error.
//
// FIFO contents: MAC_FILT = 0 starts at the destination MAC (byte 0).
//                MAC_FILT = 1 starts at the source MAC (byte 6), because the address is only known to
//                match once its 6 bytes have gone by. ADDR_MATCH STATUS tells unicast from broadcast.
`timescale 1ns/1ps
`default_nettype none
module eth_rx (
    input  wire        clk,
    input  wire        rst_n,
    // APB
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [9:0]  paddr,
    input  wire [15:0] pwdata,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        psel, penable, pwrite,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,
    // IO map: [2] CRS_DV, [1] RXD1, [0] RXD0; synchronised, all 0 unless OWNER.RMII_EN = 1
    input  wire [2:0]  rmii_rx,
    // ADDR_MATCH
    output wire        am_sof, am_eof,
    output wire        am_bit_vld, am_bit,
    input  wire        am_accept,        // level: this frame is for us, still high in the am_eof cycle
    // CRC engine
    output wire        crc_own,          // 1 = the engine follows this block instead of SM0
    output wire        crc_init,         // pulse at SOF
    output wire        crc_check,        // pulse at EOF of a kept frame
    output wire        byte_vld,         // every frame byte, FCS included
    output wire [7:0]  byte_o,
    input  wire        crc_bad,          // the check in this clock failed
    // FIFO bank
    output wire        fifo_vld,
    output wire        fifo_sof,
    output wire        fifo_eof,
    // interrupt and error
    output wire        irq_o,            // level: ETH_STAT.FRAME
    output wire        err_o             // pulse: kept frame with bad CRC or alignment -> ERR bit 14
);
    reg        en_q, filt_q, crc_en_q;
    reg        frame_q, good_q, align_q;
    reg        accept_q;

    wire       active, align_err;

    // ---------------- registers ----------------
    wire [3:0] off   = paddr[3:0];
    wire       acc   = psel & penable;
    wire       wr    = acc & pwrite;
    wire       known = (off <= 4'h1);

    assign pready  = 1'b1;
    assign pslverr = acc & ~known;

    always @(*) begin
        case (off)
            4'h0:    prdata = {13'd0, crc_en_q, filt_q, en_q};
            4'h1:    prdata = {12'd0, active, align_q, good_q, frame_q};
            default: prdata = 16'h0000;
        endcase
    end

    // ---------------- frame gate ----------------
    rx_frame_gate u_gate (
        .clk(clk), .rst_n(rst_n), .en(en_q),
        .crs_dv(rmii_rx[2]), .rxd(rmii_rx[1:0]),
        .rx_byte(byte_o), .byte_valid(byte_vld),
        .rx_bit_valid(am_bit_vld), .rx_bit(am_bit),
        .sof(am_sof), .eof(am_eof),
        .active(active), .align_err(align_err));

    // ---------------- which frames are kept ----------------
    wire keep     = ~filt_q | am_accept;
    wire kept_end = am_eof & keep;
    wire bad      = align_err | (crc_en_q & crc_bad);

    assign crc_own   = en_q & crc_en_q;
    assign crc_init  = crc_own & am_sof;
    assign crc_check = crc_own & kept_end;

    // With the filter on, the frame "starts" for the FIFO when ADDR_MATCH accepts it. That is about
    // 40 clocks before the next byte, so the packer always begins on an even byte.
    assign fifo_vld = byte_vld & keep;
    assign fifo_sof = filt_q ? (am_accept & ~accept_q) : am_sof;
    assign fifo_eof = kept_end;

    assign irq_o = frame_q;
    assign err_o = kept_end & bad;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q <= 1'b0; filt_q <= 1'b0; crc_en_q <= 1'b0;
            frame_q <= 1'b0; good_q <= 1'b0; align_q <= 1'b0; accept_q <= 1'b0;
        end else begin
            accept_q <= am_accept;
            if (wr && off == 4'h0) begin
                en_q     <= pwdata[0];
                filt_q   <= pwdata[1];
                crc_en_q <= pwdata[2];
            end
            if (wr && off == 4'h1 && pwdata[0]) frame_q <= 1'b0;
            if (kept_end) begin                 // a new frame wins over a same-clock W1C
                frame_q <= 1'b1;
                good_q  <= ~bad;
                align_q <= align_err;
            end
        end
    end
endmodule
`default_nettype wire
