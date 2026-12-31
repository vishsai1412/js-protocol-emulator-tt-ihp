`timescale 1ns/1ps
// apb_interconnect.v - address decode + return mux, 1 master -> 20 slave slots + default-error slave
// 10-bit word address (1024 words), 4 pages of 256 words (page = paddr[9:8], set by the I2C slave PAGE reg).
// Word 0xFF of every page is the PAGE register, handled in the I2C slave, never decoded here.
//
//  slot  block          window            decode
//   0    IMEM           0x000-0x03F       paddr[9:6] == 0
//   1    CFG (+LOAD)    0x040-0x07F       paddr[9:6] == 1   (LOAD 0x040, CFG 0x041-0x07F)
//   2    FIFO           0x080-0x08F       paddr[9:4] == 0x08
//   3    IO_MAP         0x090-0x09F       paddr[9:4] == 0x09
//   4    PERSONA        0x0A0-0x0AF       paddr[9:4] == 0x0A
//  16    TOP_CTRL       0x0B0-0x0BF       paddr[9:4] == 0x0B   (chip glue: pin owner / rx path, chip_top_ctrl.v)
//   5    PROTO_HELPER   0x0C0-0x0DF       paddr[9:5] == 0x06
//   6    SM_DEBUG       0x0E0-0x0FF       paddr[9:5] == 0x07
//   7    CRC            0x100-0x11F       paddr[9:5] == 0x08
//   8    PARITY         0x120-0x12F       paddr[9:4] == 0x12
//   9    ERR_FLAGS      0x130-0x13F       paddr[9:4] == 0x13
//  10    ADDR_MATCH     0x140-0x14F       paddr[9:4] == 0x14
//  11    CLK_REC        0x150-0x15F       paddr[9:4] == 0x15
//  17    USB LS         0x160-0x17F       paddr[9:5] == 0x0B   (usb_ep_buf.v)
//  18    ETH RX         0x180-0x18F       paddr[9:4] == 0x18   (eth_rx.v)
//  19    TRIG+INJECT    0x1C0-0x1CF       paddr[9:4] == 0x1C   (trigger_inject.v)
//  12    SCOPE          0x200-0x23F       paddr[9:6] == 0x8
//  13    BLACKBOX       0x240-0x25F       paddr[9:5] == 0x12
//  14    PROBE          0x260-0x26F       paddr[9:4] == 0x26
//  15    GREMLIN        0x300-0x33F       paddr[9:6] == 0xC
//   every other address -> decode error (pready=1, pslverr=psel)
// Slaves see the full paddr. Slot order matches the "Memory Map" sheet of imem_memory_map_v3.xlsx.
module apb_interconnect #(
    parameter NS = 20
)(
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [9:0]        paddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire              psel,
    output wire [NS-1:0]     psel_o,
    input  wire [NS*16-1:0]  prdata_i,
    input  wire [NS-1:0]     pready_i,
    input  wire [NS-1:0]     pslverr_i,
    output reg  [15:0]       prdata,
    output reg               pready,
    output reg               pslverr
);
    localparam S_IMEM=0, S_CFG=1, S_FIFO=2, S_IOMAP=3, S_PERSONA=4, S_PROTO=5, S_DEBUG=6, S_CRC=7,
               S_PARITY=8, S_ERR=9, S_AMATCH=10, S_CLKREC=11, S_SCOPE=12, S_BBOX=13, S_PROBE=14, S_GREM=15, S_TOP=16,
               S_USB=17, S_ETH=18, S_TRIG=19;

    wire [NS-1:0] hit;
    assign hit[S_IMEM]    = (paddr[9:6] == 4'h0);
    assign hit[S_CFG]     = (paddr[9:6] == 4'h1);
    assign hit[S_FIFO]    = (paddr[9:4] == 6'h08);
    assign hit[S_IOMAP]   = (paddr[9:4] == 6'h09);
    assign hit[S_PERSONA] = (paddr[9:4] == 6'h0A);
    assign hit[S_PROTO]   = (paddr[9:5] == 5'h06);
    assign hit[S_DEBUG]   = (paddr[9:5] == 5'h07);
    assign hit[S_CRC]     = (paddr[9:5] == 5'h08);
    assign hit[S_PARITY]  = (paddr[9:4] == 6'h12);
    assign hit[S_ERR]     = (paddr[9:4] == 6'h13);
    assign hit[S_AMATCH]  = (paddr[9:4] == 6'h14);
    assign hit[S_CLKREC]  = (paddr[9:4] == 6'h15);
    assign hit[S_SCOPE]   = (paddr[9:6] == 4'h8);
    assign hit[S_BBOX]    = (paddr[9:5] == 5'h12);
    assign hit[S_PROBE]   = (paddr[9:4] == 6'h26);
    assign hit[S_GREM]    = (paddr[9:6] == 4'hC);
    assign hit[S_TOP]     = (paddr[9:4] == 6'h0B);
    assign hit[S_USB]     = (paddr[9:5] == 5'h0B);
    assign hit[S_ETH]     = (paddr[9:4] == 6'h18);
    assign hit[S_TRIG]    = (paddr[9:4] == 6'h1C);

    assign psel_o = {NS{psel}} & hit;

    integer i;
    always @(*) begin
        prdata  = 16'h0000;
        pready  = 1'b1;
        pslverr = psel;                       // default: unmapped -> error
        for (i = 0; i < NS; i = i + 1) begin
            if (hit[i]) begin
                prdata  = prdata_i[i*16 +: 16];
                pready  = pready_i[i];
                pslverr = pslverr_i[i];
            end
        end
    end

`ifdef FORMAL
    integer fi;
    always @(*) begin
        assert($onehot0(hit));
        assert($onehot0(psel_o));
        if (!psel) begin
            assert(psel_o == {NS{1'b0}});
            if (hit == {NS{1'b0}})
                assert(!pslverr);
        end
        if (hit == {NS{1'b0}}) begin
            assert(prdata == 16'h0000);
            assert(pready == 1'b1);
            assert(pslverr == psel);
        end else begin
            assert(psel_o == (psel ? hit : {NS{1'b0}}));
            for (fi = 0; fi < NS; fi = fi + 1) begin
                if (hit[fi]) begin
                    assert(prdata  == prdata_i[fi*16 +: 16]);
                    assert(pready  == pready_i[fi]);
                    assert(pslverr == pslverr_i[fi]);
                end
            end
        end
    end
`endif
endmodule
