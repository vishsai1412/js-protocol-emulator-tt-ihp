// =============================================================================
// apb_clk_rec - APB register interface for Clock Recovery (interconnect slot 11, 0x150-0x15F)
// Bus: APB3 slave, 10-bit word address (decodes paddr[3:0]), 16-bit data, zero wait states.
//
//   Off  Name        Access  Bits
//   0x0  CTRL        RW      [0] EN    enable the DPLL (0 = held in reset-like idle, outputs quiet)
//                            [1] HUNT  software "line idle": the next rx edge hard-syncs the bit timing
//                                      (OR-ed with the idle_i input from the protocol helper / SM)
//   0x1  BIT_LEN     RW      [15:0] system clocks per bit (reset 16; values < 2 act as 2).
//                            Locked while EN = 1: write is ignored and PSLVERR is returned.
//   0x2  STATUS      R/W1C   [0] DATA     last recovered bit (RO)
//                            [1] SAMPLED  a bit was sampled since last clear (W1C)
//                            [2] EDGE     an rx edge was seen since last clear (W1C)
//                            [3] EN       mirror of CTRL.EN (RO)
//                            [4] LOCKED   lock detector: tracking a real bit stream (RO)
//                            [5] UNLOCK   lost lock on a bad edge since last clear (W1C) -> also ERR bit 7
//   0x3  SAMPLE_CNT  RO/WC   [15:0] recovered-bit counter (wraps); any write clears it
//   0x4  EDGE_CNT    RO/WC   [15:0] rx-edge counter (wraps); any write clears it
//   0x5-0xF reserved: read 0, PSLVERR
//
// Recovered-bit outputs (rec_data / rec_valid / rec_edge) go to the protocol helper, SM0 and ADDR_MATCH.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module apb_clk_rec (
    input  wire        clk,
    input  wire        rst_n,
    // APB
    /* verilator lint_off UNUSEDSIGNAL */      // only paddr[3:0] is decoded; slot chosen by apb_interconnect
    input  wire [9:0]  paddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,
    // receive path
    input  wire        rx,          // synchronised input pin (IO map)
    input  wire        idle_i,      // line idle / hunting for start, from protocol helper or SM
    output wire        rec_data,
    output wire        rec_valid,
    output wire        rec_edge,
    output wire        rec_locked,
    output wire        rec_unlock   // 1-clock pulse -> ERR_FLAGS bit 7 (DPLL unlock)
);
    localparam [3:0] OFF_CTRL = 4'h0, OFF_BITLEN = 4'h1, OFF_STATUS = 4'h2, OFF_SCNT = 4'h3, OFF_ECNT = 4'h4;

    reg        en_q, hunt_q, sampled_q, edge_q, unlock_q;
    reg [15:0] bit_len_q, scnt_q, ecnt_q;

    wire [3:0] off   = paddr[3:0];
    wire       acc   = psel & penable;
    wire       wr    = acc & pwrite;
    wire       known = (off <= OFF_ECNT);
    wire       bitlen_locked = wr && (off == OFF_BITLEN) && en_q;

    assign pready  = 1'b1;
    assign pslverr = acc & (~known | bitlen_locked);

    clk_rec u_dpll (
        .clk(clk), .rst(rst_n), .en(en_q), .bit_len(bit_len_q),
        .rx(rx), .idle(idle_i | hunt_q),
        .data(rec_data), .valid(rec_valid), .edge_det(rec_edge),
        .locked(rec_locked), .unlock(rec_unlock)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q <= 1'b0; hunt_q <= 1'b0; sampled_q <= 1'b0; edge_q <= 1'b0; unlock_q <= 1'b0;
            bit_len_q <= 16'd16; scnt_q <= 16'd0; ecnt_q <= 16'd0;
        end else begin
            // counters / sticky flags (a bus clear in the same cycle loses to a new event)
            if (wr && off == OFF_SCNT)  scnt_q <= rec_valid ? 16'd1 : 16'd0;
            else if (rec_valid)         scnt_q <= scnt_q + 16'd1;
            if (wr && off == OFF_ECNT)  ecnt_q <= rec_edge ? 16'd1 : 16'd0;
            else if (rec_edge)          ecnt_q <= ecnt_q + 16'd1;
            sampled_q <= rec_valid | (sampled_q & ~(wr && off == OFF_STATUS && pwdata[1]));
            edge_q    <= rec_edge  | (edge_q    & ~(wr && off == OFF_STATUS && pwdata[2]));
            unlock_q  <= rec_unlock | (unlock_q & ~(wr && off == OFF_STATUS && pwdata[5]));
            if (wr && off == OFF_CTRL) begin
                en_q   <= pwdata[0];
                hunt_q <= pwdata[1];
            end
            if (wr && off == OFF_BITLEN && !en_q) bit_len_q <= pwdata;
        end
    end

    always @(*) begin
        case (off)
            OFF_CTRL:   prdata = {14'd0, hunt_q, en_q};
            OFF_BITLEN: prdata = bit_len_q;
            OFF_STATUS: prdata = {10'd0, unlock_q, rec_locked, en_q, edge_q, sampled_q, rec_data};
            OFF_SCNT:   prdata = scnt_q;
            OFF_ECNT:   prdata = ecnt_q;
            default:    prdata = 16'h0000;
        endcase
    end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);
    always @(*) begin
        assert(pready);
        if (!acc) assert(!pslverr);
    end
    always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n)) begin
        if ($past(en_q)) assert(bit_len_q == $past(bit_len_q));    // BIT_LEN never changes while running
        if ($past(rec_valid)) assert(sampled_q);                    // a sample is never lost
        if ($past(rec_edge))  assert(edge_q);
        if (!$past(en_q)) assert(!rec_valid);
    end
`endif
endmodule
`default_nettype wire
