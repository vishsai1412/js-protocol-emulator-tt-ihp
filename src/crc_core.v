// crc_core.v - programmable bit-serial CRC / LFSR engine, width 1..16 (runtime)
//
// Direct (non-augmented) form, left-shifting register:
//     fb  = bitstream ^ crc[width-1]
//     crc = (crc << 1) & mask;   if (fb) crc ^= poly
//
//  - one bit is consumed per clock in which `en` is high; the caller decides the
//    order the bits arrive in (LSB-first protocols simply send LSB first)
//  - poly is right-aligned and omits the top term: CCITT 0x1021, USB-16 0x8005, USB-5 0x05
//  - `init` has priority over `en` and loads init_val; reset clears the register to 0,
//    so pulse `init` at the start of every frame
//  - result (pout) = [bit-reverse within width if refout] then ^ xor_out, standard order
//  - feeding bitstream = 0 steps the register as a plain LFSR (PRBS)
`default_nettype none
module crc_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        init,          // load init_val (wins over en)
    input  wire        en,            // consume `bitstream` this clock
    input  wire        bitstream,
    input  wire [4:0]  width,         // 1..16 (caller maps 0 / >16 to 16)
    input  wire [15:0] poly,          // right-aligned, no top term
    input  wire [15:0] init_val,
    input  wire [15:0] xor_out,
    input  wire        refout,        // reverse the result within width
    output wire [15:0] pout
);
    reg [15:0] crc;

    wire [15:0] mask = 16'hFFFF >> (5'd16 - width);     // width 16 -> FFFF, width 5 -> 001F
    wire [3:0]  msb  = width[3:0] - 4'd1;               // width 16 -> 15

    wire        fb  = bitstream ^ crc[msb];
    wire [15:0] nxt = ((crc << 1) & mask) ^ (fb ? (poly & mask) : 16'h0000);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)    crc <= 16'h0000;
        else if (init) crc <= init_val & mask;
        else if (en)   crc <= nxt;
    end

    // bit reversal inside the active width (runtime width -> loop, not generate)
    reg [15:0] rev;
    integer i;
    always @(*) begin
        rev = 16'h0000;
        for (i = 0; i < 16; i = i + 1)
            if (i < width) rev[i] = crc[msb - i[3:0]];     // 4-bit index, no out-of-range select
    end

    assign pout = ((refout ? rev : (crc & mask)) ^ xor_out) & mask;
endmodule

`default_nettype wire
