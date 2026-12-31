// PROBE - pin finder (Observe & recon group)
// Measures one pin at a time (probe_in, chosen via probe_sel -> IO-map probe mux),
// or auto-scans all N_PINS and keeps a per-pin activity summary.
// Host access: APB slave, ADDR_W=10 / DATA_W=16, local word-register decode on paddr[3:0]
// (the subsystem decoder selects this block with the upper address bits).
module probe #(
    parameter N_PINS = 24,
    parameter SEL_W  = 5,
    parameter ADDR_W = 10,
    parameter DATA_W = 16
)(
    input  wire              clk,
    input  wire              rst_n,
    // APB slave (10-bit addr / 16-bit data)
    input  wire              psel,
    input  wire              penable,
    input  wire              pwrite,
    input  wire [ADDR_W-1:0] paddr,
    input  wire [DATA_W-1:0] pwdata,
    output reg  [DATA_W-1:0] prdata,
    output wire              pready,
    output wire              pslverr,
    // to/from IO map (probe mux, already 2-FF synced)
    output wire [SEL_W-1:0]  probe_sel,
    input  wire              probe_in,
    output wire              irq_done
);
    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    // ---------------- registers ----------------
    localparam A_CTRL=4'h0, A_STAT=4'h1, A_SEL =4'h2, A_WIN =4'h3,
               A_EDGE=4'h4, A_MINW=4'h5, A_MAXW=4'h6, A_HI  =4'h7,
               A_FLAG=4'h8, A_CLASS=4'h9, A_ACTL=4'hA, A_ACTH=4'hB,
               A_MIDX=4'hC, A_MDAT=4'hD, A_CMAP=4'hE;

    // pin classes
    localparam C_SILENT_LO=3'd0, C_SILENT_HI=3'd1, C_CLOCK=3'd2, C_SERIAL=3'd3,
               C_NOISE=3'd4,     C_SLOW=3'd5;

    reg        auto_scan, irq_en, done, busy;
    reg [SEL_W-1:0] sel;
    reg [15:0] win;                 // window length, units of 256 clk
    reg [15:0] midx;

    wire wr = psel &  penable &  pwrite;
    wire rd = psel & ~pwrite;       // combinational read
    wire [3:0] a = paddr[3:0];

    wire start_req = wr && a==A_CTRL && pwdata[0];
    wire clr_req   = wr && a==A_CTRL && pwdata[2];

    // ---------------- measurement engine ----------------
    localparam S_IDLE=2'd0, S_SETTLE=2'd1, S_RUN=2'd2, S_STORE=2'd3;
    reg [1:0]  st;
    reg [1:0]  settle;
    reg        prev, seen_edge, idle_lvl;
    reg [7:0]  edges, tick;
    reg [15:0] wcnt, mwidth, xwidth, run_w;
    reg [23:0] hi_cnt;            // exact high cycles (window max 65535*256 < 2^24)
    reg [2:0]  cls;
    reg [2:0]  cls_next;          // classifier result (combinational, below); declared before its use in S_STORE
    reg [2:0]  cls_mem [0:N_PINS-1];

    wire edge_now = probe_in ^ prev;
    wire [15:0] win_eff = (win==16'd0) ? 16'd1 : win;

    // per-pin summary (swap for SRAM bit-cell macro)
    reg [7:0]       map_mem [0:N_PINS-1];
    reg [N_PINS-1:0] act_mask;
    integer i;

    assign probe_sel = sel;
    assign irq_done  = done & irq_en;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            auto_scan<=0; irq_en<=0; done<=0; busy<=0; sel<=0; win<=16'd16; midx<=0;
            st<=S_IDLE; settle<=0; prev<=0; seen_edge<=0; idle_lvl<=0;
            edges<=0; tick<=0; wcnt<=0; mwidth<=16'hFFFF; xwidth<=0; run_w<=0; hi_cnt<=0; cls<=0;
            act_mask<=0;
            for (i=0;i<N_PINS;i=i+1) begin map_mem[i] <= 8'd0; cls_mem[i] <= 3'd0; end
        end else begin
            // ---- host writes ----
            if (wr) case (a)
                A_CTRL: begin auto_scan<=pwdata[1]; irq_en<=pwdata[3]; end
                A_STAT: if (pwdata[1]) done<=1'b0;           // W1C done
                A_SEL : if (!busy) sel <= (pwdata[SEL_W-1:0] < N_PINS) ? pwdata[SEL_W-1:0] : sel;
                A_WIN : win <= pwdata;
                A_MIDX: midx <= pwdata;
                default: ;
            endcase
            if (clr_req && !busy) begin
                act_mask<=0; done<=0;
                for (i=0;i<N_PINS;i=i+1) begin map_mem[i] <= 8'd0; cls_mem[i] <= 3'd0; end
            end

            // ---- FSM ----
            case (st)
            S_IDLE: if (start_req && !busy) begin
                busy<=1; done<=0;
                if (pwdata[1]) sel<=0;       // auto scan starts at pin 0
                settle<=2'd2; st<=S_SETTLE;
            end
            S_SETTLE: begin                  // let probe mux + sync settle
                if (settle!=0) settle<=settle-1'b1;
                else begin
                    prev<=probe_in; idle_lvl<=probe_in; seen_edge<=0;
                    edges<=0; tick<=0; wcnt<=0; mwidth<=16'hFFFF; xwidth<=0; run_w<=0; hi_cnt<=0;
                    st<=S_RUN;
                end
            end
            S_RUN: begin
                prev <= probe_in;
                if (edge_now) begin
                    if (edges != 8'hFF) edges <= edges + 1'b1;
                    if (seen_edge && (run_w+1'b1) < mwidth) mwidth <= run_w + 1'b1;
                    if (seen_edge && (run_w+1'b1) > xwidth) xwidth <= run_w + 1'b1;
                    seen_edge <= 1'b1;
                    run_w <= 16'd0;
                end else if (run_w != 16'hFFFF) run_w <= run_w + 1'b1;

                if (probe_in && hi_cnt != 24'hFFFFFF) hi_cnt <= hi_cnt + 1'b1;
                tick <= tick + 1'b1;
                if (tick==8'hFF) begin
                    wcnt <= wcnt + 1'b1;
                    if (wcnt+1'b1 >= win_eff) st<=S_STORE;
                end
            end
            S_STORE: begin
                map_mem[sel] <= edges;
                cls <= cls_next; cls_mem[sel] <= cls_next;
                act_mask[sel] <= (edges!=0);
                if (auto_scan && sel < N_PINS-1) begin
                    sel <= sel + 1'b1; settle<=2'd2; st<=S_SETTLE;
                end else begin
                    busy<=0; done<=1; st<=S_IDLE;
                end
            end
            endcase
        end
    end


    // ---------------- classifier (combinational, evaluated in S_STORE) ----------------
    wire [25:0] total = {2'b0, win_eff, 8'b0};
    wire [25:0] hi2   = {1'b0, hi_cnt, 1'b0};
    wire [25:0] dd      = (hi2 > total) ? (hi2 - total) : (total - hi2);
    wire        duty50  = (dd <= (total >> 2));                    // 50% +/- 12.5%
    wire        regular = (xwidth <= mwidth + (mwidth >> 2));      // max <= 1.25 * min
    wire        glitchy = (mwidth <= 16'd2);
    always @* begin
        if      (edges==0)            cls_next = idle_lvl ? C_SILENT_HI : C_SILENT_LO;
        else if (edges<8'd3)          cls_next = C_SLOW;
        else if (glitchy)             cls_next = C_NOISE;
        else if (duty50 && regular)   cls_next = C_CLOCK;
        else                          cls_next = C_SERIAL;         // baud ~ MINW clocks/bit
    end

    // ---------------- read mux ----------------
    // FLAGS: [0] idle level at start, [1] stuck high (no edges), [2] stuck low (no edges)
    wire [2:0] flags = {(edges==0 && idle_lvl==1'b0), (edges==0 && idle_lvl==1'b1), idle_lvl};
    always @* begin
        prdata = {DATA_W{1'b0}};
        if (rd) case (a)
            A_CTRL: prdata = {12'b0, irq_en, 1'b0, auto_scan, 1'b0};
            A_STAT: prdata = {13'b0, probe_in, done, busy};
            A_SEL : prdata = {{(DATA_W-SEL_W){1'b0}}, sel};
            A_WIN : prdata = win;
            A_EDGE: prdata = {8'b0, edges};
            A_MINW: prdata = mwidth;
            A_MAXW: prdata = xwidth;
            A_HI  : prdata = hi_cnt[23:8];       // high time in units of 256 clk
            A_FLAG: prdata = {13'b0, flags};
            A_CLASS: prdata = {13'b0, cls};
            A_ACTL: prdata = act_mask[15:0];
            A_ACTH: prdata = {{(32-N_PINS){1'b0}}, act_mask[N_PINS-1:16]};
            A_MIDX: prdata = midx;
            A_MDAT: prdata = (midx < N_PINS) ? {8'b0, map_mem[midx[4:0]]} : 16'd0;
            A_CMAP: prdata = (midx < N_PINS) ? {13'b0, cls_mem[midx[4:0]]} : 16'd0;
            default: ;
        endcase
    end
endmodule
