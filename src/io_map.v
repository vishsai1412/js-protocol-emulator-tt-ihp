`timescale 1ns/1ps
`default_nettype none

// IO map (APB slave) for the 21 SM-visible pins. The other 3 of the 24 pins bypass it:
// SCL and SDA belong to the I2C slave, irq_out comes from CFG+IRQ.
//
// Logical pin numbering seen by the SMs (PINCTRL bases):
//   0 .. 6   input-only   (ui_in[6:0])
//   7 .. 13  output-only  (uo_out[6:0])
//   14 .. 20 bidirectional (uio[6:0])
//
// PINMAP exists only for pins that can be driven (7..20).
//   PINMAP[k] at PINMAP_BASE + k controls logical pin (N_IN + k):  [0] EN, [1] OD
//   OD (open-drain) exists only for bidirectional pins (14..20); elsewhere it reads 0.
//     OD=0: push-pull, pad value = SM value, oe = SM dir
//     OD=1: pad value = 0, oe = ~SM value (0 pulls low, 1 releases); SM dir ignored
//   EN=0 -> pin is not driven (out=0, oe=0), whoever owns it. No host drive.
//
// OWNER at PINMAP_BASE + 14 (0x09E):
//   [0] USB_EN : USB owns logical pins 19 (D+) and 20 (D-).
//                value = EN & usb_dp / usb_dm, oe = EN & usb_oe (shared by both pins);
//                OD and the SM value/dir are ignored on these pins.
//   [1] RMII_EN: logical input pins 4 (CRS_DV), 5 (RXD0), 6 (RXD1) are passed, synchronised,
//                to rmii_rx; when 0, rmii_rx = 0 (RMII idle). pins_in is never gated.
//   OWNER = 0 (reset): every pin belongs to SM0.
//   MDC/MDIO are ordinary SM0 pins (software). RMII REF_CLK comes from the board oscillator
//   that also drives clk, so it needs no chip pin.
//
// APB: PINMAP and OWNER are writable only in load mode when LOCK_IO = 1 (else PSLVERR, no change).
//      PSLVERR also for any address outside PINMAP / OWNER (e.g. 0x09F). Reads are never locked.
module io_map #(
    parameter N_IN         = 7,
    parameter N_OUT        = 7,
    parameter N_BIDIR      = 7,
    parameter NUM_PINS     = N_IN + N_OUT + N_BIDIR,
    parameter ADDR_W       = 10,
    parameter DATA_W       = 16,
    parameter [ADDR_W-1:0] PINMAP_BASE = 10'h090,
    parameter LOCK_IO      = 1                // 1 = PINMAP and OWNER writes only while load_mode=1
)(
    input  wire                         clk,
    input  wire                         rst_n,

    // APB
    input  wire [ADDR_W-1:0]            paddr,
    input  wire                         psel, penable, pwrite,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [DATA_W-1:0]            pwdata,      // only [1:0] used
    /* verilator lint_on UNUSEDSIGNAL */
    output reg  [DATA_W-1:0]            prdata,
    output wire                         pready,
    output wire                         pslverr,

    input  wire                         load_mode,

    // From the SM (logical pin positions)
    input  wire [NUM_PINS-1:0]          sm_pins_out,
    input  wire [NUM_PINS-1:0]          sm_pins_dir,

    // From USB (used on pins 19/20 while OWNER[0] = 1)
    input  wire                         usb_dp,      // D+ level
    input  wire                         usb_dm,      // D- level
    input  wire                         usb_oe,      // 1 = USB transmitting (drives both lines)

    // Pads
    input  wire [N_IN-1:0]              pad_in_i,    // input-only pads (raw)
    output wire [N_OUT-1:0]             pad_out_o,   // output-only pads
    input  wire [N_BIDIR-1:0]           pad_io_in,   // bidirectional pads, input side (raw)
    output wire [N_BIDIR-1:0]           pad_io_out,  // bidirectional pads, output value
    output wire [N_BIDIR-1:0]           pad_io_oe,   // bidirectional pads, output enable

    // To the SMs and to GPIO_IN readback (logical numbering, synchronised)
    output wire [NUM_PINS-1:0]          pins_in,

    // For GPIO_OUT / GPIO_OE readback (logical numbering)
    output wire [NUM_PINS-1:0]          gpio_out,
    output wire [NUM_PINS-1:0]          gpio_oe,
    input  wire [4:0]                   probe_sel,   // PROBE mux pin select
    output wire                         probe_in,    // PROBE mux output = pins_in[probe_sel]

    // To Ethernet RX (RX frame gate), synchronised, gated by OWNER[1]
    output wire [2:0]                   rmii_rx      // [2] CRS_DV, [1] RXD1, [0] RXD0
);

    localparam NMAP  = N_OUT + N_BIDIR;                 // pins that have a PINMAP entry
    localparam IDX_W = (NMAP > 1) ? $clog2(NMAP) : 1;
    localparam [ADDR_W-1:0] OWNER_ADDR = PINMAP_BASE + NMAP;   // first word after PINMAP

    // fixed pin positions (logical numbering)
    localparam USB_DP_PIN      = 19;
    localparam USB_DM_PIN      = 20;
    localparam RMII_CRS_DV_PIN = 4;
    localparam RMII_RXD0_PIN   = 5;
    localparam RMII_RXD1_PIN   = 6;

    // ---------------- PINMAP / OWNER registers ----------------
    reg       pinmap [0:NMAP-1];
    reg [N_BIDIR-1:0] odmap;                    // open-drain, bidirectional pins only
    reg [1:0]         owner;                    // [0] USB_EN, [1] RMII_EN

    wire              in_range = (paddr >= PINMAP_BASE) &&
                                 (paddr <  PINMAP_BASE + NMAP);
    wire              is_owner = (paddr == OWNER_ADDR);
    wire [ADDR_W-1:0] off      = paddr - PINMAP_BASE;
    wire              unlocked = !LOCK_IO || load_mode;

    wire              wr_ok    = psel && penable && pwrite && in_range && unlocked;
    wire              own_ok   = psel && penable && pwrite && is_owner && unlocked;

    assign pready  = 1'b1;
    // error: address is neither PINMAP nor OWNER, or a write while locked (run mode)
    assign pslverr = psel && penable && ((!in_range && !is_owner) || (pwrite && !unlocked));

    integer i;
    integer j;   // separate loop variable for the combinational read mux (shared 'i' made a latch in synthesis)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < NMAP; i = i + 1)
                pinmap[i] <= 1'b0;            // EN=0 -> not driven
            odmap <= {N_BIDIR{1'b0}};         // push-pull
            owner <= 2'b00;                   // every pin belongs to SM0
        end else if (wr_ok) begin
            pinmap[off[IDX_W-1:0]] <= pwdata[0];
            for (i = 0; i < N_BIDIR; i = i + 1)
                if (off == N_OUT[ADDR_W-1:0] + i[ADDR_W-1:0]) odmap[i] <= pwdata[1];
        end else if (own_ok) begin
            owner <= pwdata[1:0];
        end
    end

    always @* begin
        prdata = {DATA_W{1'b0}};
        if (in_range) begin
            prdata[0] = pinmap[off[IDX_W-1:0]];
            for (j = 0; j < N_BIDIR; j = j + 1)
                if (off == N_OUT[ADDR_W-1:0] + j[ADDR_W-1:0]) prdata[1] = odmap[j];
        end else if (is_owner) begin
            prdata = {{(DATA_W-2){1'b0}}, owner};
        end
    end

    // ---------------- Input path: 2-FF synchroniser (input-only + bidirectional pads) ----------------
    localparam NSYNC = N_IN + N_BIDIR;
    reg [NSYNC-1:0] sync1, sync2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync1 <= {NSYNC{1'b0}};
            sync2 <= {NSYNC{1'b0}};
        end else begin
            sync1 <= {pad_io_in, pad_in_i};
            sync2 <= sync1;
        end
    end

    // Logical pins 0..6 = inputs, 7..13 = outputs (no input path -> 0), 14..20 = bidirectional
    assign pins_in[N_IN-1:0]                  = sync2[N_IN-1:0];
    assign pins_in[N_IN +: N_OUT]             = {N_OUT{1'b0}};
    assign pins_in[N_IN+N_OUT +: N_BIDIR]     = sync2[N_IN +: N_BIDIR];

    // RMII RX: synchronised pins, gated by OWNER[1]; idle (all 0, CRS_DV=0) when disabled
    assign rmii_rx = owner[1] ? {pins_in[RMII_CRS_DV_PIN], pins_in[RMII_RXD1_PIN], pins_in[RMII_RXD0_PIN]}
                              : 3'b000;

    // ---------------- Output path: per-pin enable + owner select (combinational) ----------------
    assign gpio_out[N_IN-1:0] = {N_IN{1'b0}};     // input-only pins are never driven
    assign gpio_oe [N_IN-1:0] = {N_IN{1'b0}};

    genvar k;
    generate
        for (k = 0; k < NMAP; k = k + 1) begin : g_map
            localparam PIN = N_IN + k;            // logical pin number

            wire       en    = pinmap[k];
            wire       sm_o  = sm_pins_out[PIN];

            if (k < N_OUT) begin : g_outonly      // no tri-state: SM dir bit ignored
                wire o = en & sm_o;
                assign pad_out_o[k]  = o;
                assign gpio_out[PIN] = o;
                assign gpio_oe[PIN]  = en;
            end else begin : g_bidir
                wire sm_d     = sm_pins_dir[PIN];
                wire od       = odmap[k-N_OUT];
                wire sm_value = en & ~od & sm_o;               // never drives high in OD mode
                wire sm_oe    = en & (od ? ~sm_o : sm_d);
                wire value;                                    // final pad value
                wire oe;                                       // final pad output enable

                if (PIN == USB_DP_PIN) begin : g_usb_dp
                    assign value = owner[0] ? (en & usb_dp) : sm_value;
                    assign oe    = owner[0] ? (en & usb_oe) : sm_oe;
                end else if (PIN == USB_DM_PIN) begin : g_usb_dm
                    assign value = owner[0] ? (en & usb_dm) : sm_value;
                    assign oe    = owner[0] ? (en & usb_oe) : sm_oe;
                end else begin : g_sm
                    assign value = sm_value;
                    assign oe    = sm_oe;
                end

                assign pad_io_out[k-N_OUT] = value;
                assign pad_io_oe[k-N_OUT]  = oe;
                assign gpio_out[PIN]       = value;
                assign gpio_oe[PIN]        = oe;
            end
        end
    endgenerate

    assign probe_in = (probe_sel < NUM_PINS) ? pins_in[probe_sel] : 1'b0;   // PROBE mux, 0 above pin 20

endmodule
`default_nettype wire