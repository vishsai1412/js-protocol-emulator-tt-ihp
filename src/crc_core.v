// crc_core.v - programmable bit-serial CRC / LFSR engine, width 1..32 (runtime)
//
// Direct (non-augmented) form, left-shifting register:
//     fb  = bitstream ^ crc[width-1]
//     crc = (crc << 1) & mask;   if (fb) crc ^= poly
//
//  - one bit is consumed per clock in which `en` is high; the caller decides the
//    order the bits arrive in (LSB-first protocols simply send LSB first)
//  - poly is right-aligned and omits the top term: CCITT 0x1021, USB-16 0x8005, USB-5 0x05,
//    CRC-32 0x04C11DB7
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
    input  wire [5:0]  width,         // 1..32 (caller maps 0 / >32 to 16)
    input  wire [31:0] poly,          // right-aligned, no top term
    input  wire [31:0] init_val,
    input  wire [31:0] xor_out,
    input  wire        refout,        // reverse the result within width
    output wire [31:0] pout,
    output wire [31:0] raw            // LFSR state, no reversal / XOROUT
);
    reg [31:0] crc;
    assign raw = crc;

    wire [5:0]  pad  = 6'd32 - width;                   // unused top bits
    wire [31:0] mask = 32'hFFFF_FFFF >> pad;            // width 32 -> all ones, width 5 -> 1F
    wire [4:0]  msb  = width[4:0] - 5'd1;               // width 32 -> 31

    wire        fb  = bitstream ^ crc[msb];
    wire [31:0] nxt = ((crc << 1) & mask) ^ (fb ? (poly & mask) : 32'h0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)    crc <= 32'h0;
        else if (init) crc <= init_val;      // bits above width are masked out by nxt / pout
        else if (en)   crc <= nxt;
    end

    // bit reversal inside the active width: mirror all 32 bits, then drop the padding
    reg [31:0] mir;
    integer i;
    always @(*)
        for (i = 0; i < 32; i = i + 1) mir[i] = crc[31 - i];
    wire [31:0] rev = mir >> pad;

    assign pout = ((refout ? rev : (crc & mask)) ^ xor_out) & mask;
endmodule

`default_nettype wire
