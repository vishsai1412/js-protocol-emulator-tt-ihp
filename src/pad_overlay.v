// pad_overlay.v - GREMLIN pin access, placed between io_map and the pads.
//   Logical pins: 0-6 ui_in[6:0] (in), 7-13 uo_out[6:0] (out), 14-20 uio[6:0] (bidir).
//   1. PRBS drive : while drv_en, logical pin drv_sel (7-20) = drv_val with oe = 1
//                   (overrides the SM / PINMAP output, GREMLIN_README contract).
//   2. CHAOS pin  : while chaos_active, on logical pin chaos_sel:
//        side 0 (pad output path, after step 1): 0 invert, 1 stuck-0, 2 stuck-1 (oe forced 1), 3 release (oe = 0;
//                                                output-only pads read 0)
//        side 1 (pad input path, before the io_map 2-FF sync): 0 invert, 1 force 0, 2 force 1, 3 release (reads 1)
// Pure combinational; no state.
`default_nettype none
module pad_overlay (
    // from io_map
    input  wire [6:0] map_out,       // output-only pads
    input  wire [6:0] map_io_out,
    input  wire [6:0] map_io_oe,
    // raw pads in
    input  wire [6:0] pad_in,
    input  wire [6:0] pad_io_in,
    // GREMLIN
    input  wire       drv_en,
    input  wire [4:0] drv_sel,
    input  wire       drv_val,
    input  wire       chaos_active,
    input  wire [4:0] chaos_sel,
    input  wire [1:0] chaos_kind,
    input  wire       chaos_side,
    // to pads
    output reg  [6:0] pad_out,
    output reg  [6:0] pad_io_out,
    output reg  [6:0] pad_io_oe,
    // to io_map (raw, still unsynchronised)
    output reg  [6:0] map_in,
    output reg  [6:0] map_io_in
);
    function automatic chaos_val(input v, input [1:0] kind, input rel_val);
        case (kind)
            2'd0:    chaos_val = ~v;
            2'd1:    chaos_val = 1'b0;
            2'd2:    chaos_val = 1'b1;
            default: chaos_val = rel_val;
        endcase
    endfunction

    wire co = chaos_active & ~chaos_side;   // output-path fault
    wire ci = chaos_active &  chaos_side;   // input-path fault

    integer k;
    always @(*) begin
        for (k = 0; k < 7; k = k + 1) begin
            // ---- output-only pads, logical 7+k
            pad_out[k] = map_out[k];
            if (drv_en && drv_sel == 5'd7 + k[4:0]) pad_out[k] = drv_val;
            if (co && chaos_sel == 5'd7 + k[4:0])   pad_out[k] = chaos_val(pad_out[k], chaos_kind, 1'b0);

            // ---- bidirectional pads, logical 14+k
            pad_io_out[k] = map_io_out[k];
            pad_io_oe[k]  = map_io_oe[k];
            if (drv_en && drv_sel == 5'd14 + k[4:0]) begin pad_io_out[k] = drv_val; pad_io_oe[k] = 1'b1; end
            if (co && chaos_sel == 5'd14 + k[4:0]) begin
                case (chaos_kind)
                    2'd0:    pad_io_out[k] = ~pad_io_out[k];
                    2'd1:    begin pad_io_out[k] = 1'b0; pad_io_oe[k] = 1'b1; end
                    2'd2:    begin pad_io_out[k] = 1'b1; pad_io_oe[k] = 1'b1; end
                    default: pad_io_oe[k]  = 1'b0;
                endcase
            end

            // ---- input paths (logical k and 14+k)
            map_in[k]    = pad_in[k];
            map_io_in[k] = pad_io_in[k];
            if (ci && chaos_sel == k[4:0])          map_in[k]    = chaos_val(pad_in[k],    chaos_kind, 1'b1);
            if (ci && chaos_sel == 5'd14 + k[4:0])  map_io_in[k] = chaos_val(pad_io_in[k], chaos_kind, 1'b1);
        end
    end
endmodule
`default_nettype wire
