`timescale 1ns/1ps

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
//   EN=0 -> pin is not driven (out=0, oe=0). No host drive.
module io_map #(
    
    parameter N_IN         = 7,
    parameter N_OUT        = 7,
    parameter N_BIDIR      = 7,
    parameter NUM_PINS     = N_IN + N_OUT + N_BIDIR,
    parameter ADDR_W       = 10,
    parameter DATA_W       = 16,
    parameter [ADDR_W-1:0] PINMAP_BASE = 10'h300,
    parameter LOCK_PINMAP  = 1                // 1 = PINMAP writes only while load_mode=1
)(
    input  wire                         clk,
    input  wire                         rst_n,

    // APB
    input  wire [ADDR_W-1:0]            paddr,
    input  wire                         psel, penable, pwrite,
    input  wire [DATA_W-1:0]            pwdata,
    output reg  [DATA_W-1:0]            prdata,
    output wire                         pready,
    output wire                         pslverr,

    input  wire                         load_mode,

        // From the SM (logical pin positions)
    input  wire [NUM_PINS-1:0]          sm_pins_out,
    input  wire [NUM_PINS-1:0]          sm_pins_dir,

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
    input  wire [4:0]                   probe_sel,   // added: PROBE mux pin select
    output wire                         probe_in     // added: PROBE mux output = pins_in[probe_sel]
);

    localparam NMAP  = N_OUT + N_BIDIR;                 // pins that have a PINMAP entry
    localparam IDX_W = (NMAP > 1) ? $clog2(NMAP) : 1;

    // ---------------- PINMAP registers ----------------
    reg       pinmap [0:NMAP-1];

    wire              in_range = (paddr >= PINMAP_BASE) &&
                                 (paddr <  PINMAP_BASE + NMAP);
    wire [ADDR_W-1:0] off      = paddr - PINMAP_BASE;
    wire              wr_ok    = psel && penable && pwrite && in_range &&
                                 (!LOCK_PINMAP || load_mode);

    assign pready  = 1'b1;
    assign pslverr = psel && penable && (!in_range || (pwrite && LOCK_PINMAP && !load_mode));   // changed: error for offsets 14/15 and for PINMAP writes in run mode (was: 1'b0)

    reg [N_BIDIR-1:0] odmap;                      // open-drain, bidirectional pins only

    integer i;
    integer j;   // separate loop variable for the combinational read mux (shared 'i' made a latch in synthesis)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < NMAP; i = i + 1)
                pinmap[i] <= 1'b0;            // EN=0 -> not driven
            odmap <= {N_BIDIR{1'b0}};         // push-pull
        end else if (wr_ok) begin
            pinmap[off[IDX_W-1:0]] <= pwdata[0];
            for (i = 0; i < N_BIDIR; i = i + 1)
                if (off == N_OUT + i) odmap[i] <= pwdata[1];
        end
    end

    always @* begin
                prdata = {DATA_W{1'b0}};
        if (in_range) begin
            prdata[0] = pinmap[off[IDX_W-1:0]];
            for (j = 0; j < N_BIDIR; j = j + 1)
                if (off == N_OUT + j) prdata[1] = odmap[j];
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

    // ---------------- Output path: per-pin enable (combinational) ----------------
    assign gpio_out[N_IN-1:0] = {N_IN{1'b0}};     // input-only pins are never driven
    assign gpio_oe [N_IN-1:0] = {N_IN{1'b0}};

    genvar k;
    generate
        for (k = 0; k < NMAP; k = k + 1) begin : g_map
            localparam PIN = N_IN + k;            // logical pin number

            wire       en    = pinmap[k];
            wire       sm_o  = sm_pins_out[PIN];
            wire       sm_d  = sm_pins_dir[PIN];

            if (k < N_OUT) begin : g_outonly      // no tri-state: SM dir bit ignored
                wire o = en & sm_o;
                assign pad_out_o[k]  = o;
                assign gpio_out[PIN] = o;
                assign gpio_oe[PIN]  = en;
            end else begin : g_bidir
                wire od = odmap[k-N_OUT];
                wire o  = en & ~od & sm_o;               // never drives high in OD mode
                wire oe = en & (od ? ~sm_o : sm_d);
                assign pad_io_out[k-N_OUT] = o;
                assign pad_io_oe[k-N_OUT]  = oe;
                assign gpio_out[PIN]       = o;
                assign gpio_oe[PIN]        = oe;
            end
        end
    endgenerate

    assign probe_in = (probe_sel < NUM_PINS) ? pins_in[probe_sel] : 1'b0;   // added: PROBE mux, 0 above pin 20

endmodule
