// gremlin_watch.v - timing auditor.   Register page 0x0B0-0x0BF
// Measures an interval in clk cycles on synchronised pins and checks it against [LIM_MIN, LIM_MAX] (0 = limit off).
//  0 CTRL    RW [0]en [3:1]mode [4]oneshot(freeze on first violation) | W-pulse [5]clr
//            mode 0 A high width  1 A low width  2 A period (rise->rise)  3 A rise->B rise  4 A rise->B fall
//                 5 A fall->B rise  6/7 A fall->B fall
//  1 PINS    RW [4:0]A [9:5]B
//  2 LIM_MIN  3 LIM_MAX  RW
//  4 MIN  5 MAX  6 LAST  7 COUNT  8 VIOL      RO (MIN reads FFFF until the first measurement; counts saturate)
//  9 STAT    [0]viol [1]min_viol [2]max_viol [3]timeout (all W1C)  [4]armed (RO)
// Interval resolution is one clk cycle. Edges are detected on pins_in, which is already synchronised by the IO map.
// A start and end edge in the same cycle while idle is not measured. Timeout = no end edge within 65535 cycles.
`default_nettype none
module gremlin_watch #(parameter NPINS = 21)(
    input  wire        clk, rst_n,
    input  wire        acc, pwrite,
    input  wire [3:0]  addr,
    input  wire [15:0] wdata,
    output reg  [15:0] rdata,
    output reg         bad,
    input  wire [NPINS-1:0] pins_in,
    output reg         viol_pulse
);
    reg en, oneshot; reg [2:0] mode; reg [4:0] a_sel, b_sel; reg [15:0] lim_min, lim_max;
    wire wr = acc & pwrite;
    wire ctl_clr = wr && addr == 4'd0 && wdata[5];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin en <= 0; oneshot <= 0; mode <= 0; a_sel <= 0; b_sel <= 0; lim_min <= 0; lim_max <= 0; end
        else if (wr) case (addr)
            4'd0: begin en <= wdata[0]; mode <= wdata[3:1]; oneshot <= wdata[4]; end
            4'd1: begin a_sel <= wdata[4:0]; b_sel <= wdata[9:5]; end
            4'd2: lim_min <= wdata;
            4'd3: lim_max <= wdata;
            default: ;
        endcase
    end
    always @* begin
        bad = 1'b0;
        if (acc) bad = pwrite ? ~((addr <= 4'd3) || (addr == 4'd9)) : (addr > 4'd9);
    end

    reg [31:0] pin_pad;
    always @* begin pin_pad = 32'd0; pin_pad[NPINS-1:0] = pins_in; end
    wire a = pin_pad[a_sel], b = pin_pad[b_sel];
    reg a_q, b_q, en_q;
    wire a_rise = a & ~a_q, a_fall = ~a & a_q, b_rise = b & ~b_q, b_fall = ~b & b_q;
    reg start_ev, end_ev;
    always @* begin
        case (mode)
            3'd0: begin start_ev = a_rise; end_ev = a_fall; end
            3'd1: begin start_ev = a_fall; end_ev = a_rise; end
            3'd2: begin start_ev = a_rise; end_ev = a_rise; end
            3'd3: begin start_ev = a_rise; end_ev = b_rise; end
            3'd4: begin start_ev = a_rise; end_ev = b_fall; end
            3'd5: begin start_ev = a_fall; end_ev = b_rise; end
            default: begin start_ev = a_fall; end_ev = b_fall; end
        endcase
    end

    reg [15:0] cnt, mn, mx, last, count, viols; reg armed, frozen, have;
    reg s_viol, s_min, s_max, s_to;
    wire [16:0] res_w = {1'b0, cnt} + 17'd1;
    wire [15:0] res   = res_w[16] ? 16'hFFFF : res_w[15:0];
    wire vmin = (lim_min != 0) && (res < lim_min);
    wire vmax = (lim_max != 0) && (res > lim_max);
    wire clr_all = ctl_clr | (en & ~en_q);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a_q <= 0; b_q <= 0; en_q <= 0; cnt <= 0; mn <= 16'hFFFF; mx <= 0; last <= 0; count <= 0; viols <= 0;
            armed <= 0; frozen <= 0; have <= 0; s_viol <= 0; s_min <= 0; s_max <= 0; s_to <= 0; viol_pulse <= 0;
        end else begin
            a_q <= a; b_q <= b; en_q <= en; viol_pulse <= 1'b0;
            if (wr && addr == 4'd9) begin
                if (wdata[0]) s_viol <= 0; if (wdata[1]) s_min <= 0; if (wdata[2]) s_max <= 0; if (wdata[3]) s_to <= 0;
            end
            if (clr_all) begin
                mn <= 16'hFFFF; mx <= 0; last <= 0; count <= 0; viols <= 0; armed <= 0; frozen <= 0; have <= 0;
                s_viol <= 0; s_min <= 0; s_max <= 0; s_to <= 0;
            end else if (!en) begin
                armed <= 0;
            end else if (!frozen) begin
                if (armed) begin
                    if (end_ev) begin
                        last <= res; if (count != 16'hFFFF) count <= count + 16'd1;
                        if (!have || res < mn) mn <= res;
                        if (!have || res > mx) mx <= res;
                        have <= 1'b1;
                        if (vmin | vmax) begin
                            if (viols != 16'hFFFF) viols <= viols + 16'd1;
                            s_viol <= 1'b1; if (vmin) s_min <= 1'b1; if (vmax) s_max <= 1'b1;
                            viol_pulse <= 1'b1;
                            if (oneshot) frozen <= 1'b1;
                        end
                        cnt <= 0; armed <= (mode == 3'd2);
                    end else if (cnt == 16'hFFFF) begin
                        s_to <= 1'b1; armed <= 1'b0;
                    end else cnt <= cnt + 16'd1;
                end else if (start_ev) begin
                    armed <= 1'b1; cnt <= 0;
                end
            end
        end
    end
    always @* begin
        case (addr)
            4'd0: rdata = {11'd0, oneshot, mode, en};
            4'd1: rdata = {6'd0, b_sel, a_sel};
            4'd2: rdata = lim_min;
            4'd3: rdata = lim_max;
            4'd4: rdata = mn;
            4'd5: rdata = mx;
            4'd6: rdata = last;
            4'd7: rdata = count;
            4'd8: rdata = viols;
            4'd9: rdata = {11'd0, armed, s_to, s_max, s_min, s_viol};
            default: rdata = 16'd0;
        endcase
    end
endmodule
