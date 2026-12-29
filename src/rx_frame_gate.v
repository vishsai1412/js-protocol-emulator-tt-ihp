// ============================================================================
// rx_frame_gate : RMII 10 Mbit receive framer (Ethernet RX, slot 18)
//
// Turns synchronised RMII pins into frame bytes:
//   - finds the middle of each di-bit (10 clk per di-bit at 50 MHz)
//   - strips preamble + SFD (0xD5)
//   - packs di-bits into bytes, LSB first
//   - marks start and end of frame
//
// Connections in this chip
//   crs_dv, rxd           <- io_map rmii_rx[2], rmii_rx[1:0]
//   sof                   -> apb_addr_match eth_frame_start, CRC init (profile 3)
//   eof                   -> apb_addr_match eth_frame_stop,  CRC check
//   rx_bit_valid, rx_bit  -> apb_addr_match eth_rx_valid, eth_rx_bit
//   byte_valid, rx_byte   -> apb_crc tap (n = 8, LSB first, IN), RX FIFO packer
//
// Contract with downstream blocks
//   - crs_dv / rxd must already be through the 2-FF sync, all with equal depth.
//   - No back-pressure: take rx_byte when byte_valid is high.
//   - rx_byte holds its value until the next byte_valid (about 40 clk).
//   - sof pulses at the SFD, before the first byte (use it to clear the CRC).
//   - Every sof is followed by exactly one eof, unless the block is reset.
//   - align_err is only valid while eof is high. It means the frame did not end
//     on a byte boundary, or en was dropped in the middle of the frame.
//   - rx_bit gives the same data serially, rxd[0] then rxd[1]. It also carries
//     the 2 leftover bits after the last byte, so use bytes for payload.
//   - A misaligned frame may deliver one junk byte before eof + align_err.
//   - The 4 FCS bytes are passed through like any other byte.
// ============================================================================
`default_nettype none

module rx_frame_gate (
    input  wire       clk,         // 50 MHz
    input  wire       rst_n,       // active low, async assert, sync release
    input  wire       en,          // CTRL enable AND RMII pin ownership
    input  wire       crs_dv,      // synchronised
    input  wire [1:0] rxd,         // synchronised, rxd[0] is first on the wire
    output reg  [7:0] rx_byte,
    output reg        byte_valid,  // 1-clk pulse
    output wire       rx_bit_valid, // high for 2 clk per di-bit
    output wire       rx_bit,      // serial data, wire order
    output reg        sof,         // 1-clk pulse
    output reg        eof,         // 1-clk pulse
    output wire       active,      // high from SFD to end of frame
    output reg        align_err    // qualifies eof
);

    localparam [1:0] S_WAIT_QUIET = 2'd0,  // ignore the line until it is idle
                     S_IDLE       = 2'd1,
                     S_HUNT       = 2'd2,  // look for 01 01 01 11
                     S_DATA       = 2'd3;

    localparam [3:0] DIV_LAST  = 4'd9;     // 10 clk per di-bit
    localparam [3:0] DIV_SAMPLE = 4'd4;    // 5 clk after an rxd edge

    // ------------------------------------------------------------------
    // 1. Sample strobe: mod-10 counter, restarted by every rxd edge.
    //    crs_dv is not used for alignment because it may rise asynchronously.
    // ------------------------------------------------------------------
    reg  [1:0] rxd_q;
    reg  [3:0] div_cnt;

    wire rxd_edge = (rxd != rxd_q);
    wire strobe   = (div_cnt == DIV_SAMPLE) && !rxd_edge;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rxd_q   <= 2'b00;
            div_cnt <= 4'd0;
        end else begin
            rxd_q <= rxd;
            if (rxd_edge || (div_cnt == DIV_LAST))
                div_cnt <= 4'd0;
            else
                div_cnt <= div_cnt + 4'd1;
        end
    end

    // ------------------------------------------------------------------
    // 2. Line quiet: crs_dv low on two samples in a row. One low sample is
    //    not the end, since crs_dv may toggle while the PHY empties its FIFO.
    // ------------------------------------------------------------------
    reg  crs_prev;
    wire quiet = !crs_dv && !crs_prev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)    crs_prev <= 1'b1;
        else if (strobe) crs_prev <= crs_dv;
    end

    // ------------------------------------------------------------------
    // 3. FSM and byte assembler
    // ------------------------------------------------------------------
    reg [1:0] state;
    reg [1:0] pre_cnt;    // preamble di-bits (01) in a row, saturates at 3
    reg [1:0] dibit_cnt;  // di-bits held in the partial byte
    reg [5:0] shift;      // first three di-bits of the current byte

    assign active = (state == S_DATA);

    // Serial output: the newest di-bit sits in shift[5:4], send it over 2 clk.
    reg [1:0] bit_phase;  // [0] rxd[0] is out, [1] rxd[1] is out
    assign rx_bit_valid = |bit_phase;
    assign rx_bit       = bit_phase[1] ? shift[5] : shift[4];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_WAIT_QUIET;
            pre_cnt    <= 2'd0;
            dibit_cnt  <= 2'd0;
            shift      <= 6'd0;
            bit_phase  <= 2'b00;
            rx_byte    <= 8'd0;
            byte_valid <= 1'b0;
            sof        <= 1'b0;
            eof        <= 1'b0;
            align_err  <= 1'b0;
        end else begin
            byte_valid <= 1'b0;
            sof        <= 1'b0;
            eof        <= 1'b0;
            align_err  <= 1'b0;
            bit_phase  <= {bit_phase[0], 1'b0};

            if (!en) begin
                // Close an open frame so downstream never waits forever.
                if (state == S_DATA) begin
                    eof       <= 1'b1;
                    align_err <= 1'b1;
                end
                state     <= S_WAIT_QUIET;
                bit_phase <= 2'b00;
            end else if (strobe) begin
                case (state)
                    S_WAIT_QUIET:
                        if (quiet) state <= S_IDLE;

                    S_IDLE:
                        if (crs_dv) begin
                            // This di-bit may already be preamble.
                            pre_cnt <= {1'b0, rxd[0]};
                            state   <= rxd[1] ? S_WAIT_QUIET : S_HUNT;
                        end

                    S_HUNT:
                        if (quiet) begin
                            state <= S_IDLE;
                        end else begin
                            case (rxd)
                                2'b01:
                                    if (pre_cnt != 2'd3)
                                        pre_cnt <= pre_cnt + 2'd1;
                                2'b11:
                                    if (pre_cnt == 2'd3) begin
                                        state     <= S_DATA;
                                        sof       <= 1'b1;
                                        dibit_cnt <= 2'd0;
                                    end else begin
                                        state <= S_WAIT_QUIET;
                                    end
                                2'b00:  // allowed only before the preamble
                                    if (pre_cnt != 2'd0)
                                        state <= S_WAIT_QUIET;
                                default:  // 10 = false carrier
                                    state <= S_WAIT_QUIET;
                            endcase
                        end

                    default:  // S_DATA
                        if (quiet) begin
                            // The first low sample was stored as a di-bit, so
                            // a clean end leaves exactly one behind.
                            state     <= S_IDLE;
                            eof       <= 1'b1;
                            align_err <= (dibit_cnt != 2'd1);
                        end else begin
                            shift     <= {rxd, shift[5:2]};
                            bit_phase <= 2'b01;
                            dibit_cnt <= dibit_cnt + 2'd1;
                            if (dibit_cnt == 2'd3) begin
                                rx_byte    <= {rxd, shift};
                                byte_valid <= 1'b1;
                            end
                        end
                endcase
            end
        end
    end

endmodule

`default_nettype wire