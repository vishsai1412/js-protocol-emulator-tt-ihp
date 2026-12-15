// I2C slave top: detector + collector + transmitter + ack_sender + FSM, with req/rsp port to apb_subsys.
module i2c_slave_top #(
    parameter [6:0] I2C_ADDR = 7'h42
)(
    input  wire        clk,
    input  wire        rst_n,
    // pads
    input  wire        scl_i,
    input  wire        sda_i,
    output wire        sda_oe,        // 1 = pull SDA low (open-drain); never drive high
    // to apb_subsys (matches its req/rsp ports)
    output wire        req_valid,
    input  wire        req_ready,
    output wire        req_wr,
    output wire [9:0]  req_addr,
    output wire [15:0] req_wdata,
    input  wire        rsp_valid,
    input  wire [15:0] rsp_rdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire        rsp_err        // intentionally ignored (see note below)
    /* verilator lint_on UNUSEDSIGNAL */
);
    wire start, stop, scl_rise, scl_fall, sda_s;
    wire [7:0] rx_byte;
    wire data_ready, ack_phase;
    wire tx_load, tx_done, tx_low, ack_low, ack_en;
    wire [7:0] tx_byte;
    wire apb_w, apb_r;

    detector u_det (.scl(scl_i), .sda(sda_i), .clk(clk), .rst(rst_n),
        .start(start), .sda_fall(), .sda_rise(), .scl_fall(scl_fall),
        .scl_rise(scl_rise), .stop(stop), .sda_s(sda_s));

    collector u_col (.start(start), .stop(stop), .sda(sda_s), .scl_rise(scl_rise),
        .clk(clk), .rst(rst_n), .parallel_out(rx_byte),
        .data_ready(data_ready), .ack_phase(ack_phase));

    bit_transmitter u_tx (.clk(clk), .rst_n(rst_n), .scl_fall(scl_fall),
        .start(start), .stop(stop), .load(tx_load), .parallel_in(tx_byte),
        .sda_low(tx_low), .tx_done(tx_done));

    ack_sender u_ack (.ack_en(ack_en), .scl_fall(scl_fall), .ack_phase(ack_phase),
        .clk(clk), .rst(rst_n), .start(start), .stop(stop), .sda_low(ack_low));

    i2c_fsm #(.I2C_ADDR(I2C_ADDR)) u_fsm (.clk(clk), .rst_n(rst_n),
        .start(start), .stop(stop), .scl_rise(scl_rise), .scl_fall(scl_fall), .sda(sda_s),
        .data_ready(data_ready), .parallel_collect(rx_byte), .ack_phase(ack_phase),
        .tx_done(tx_done), .apb_done(rsp_valid), .rsp_rdata(rsp_rdata),
        .apb_w(apb_w), .apb_r(apb_r), .req_addr(req_addr), .req_wdata(req_wdata),
        .ack_en(ack_en), .tx_load(tx_load), .tx_byte(tx_byte));

    assign sda_oe = ack_low | tx_low;

    // one-shot request: hold req_valid until the APB master accepts, then wait for rsp_valid
    reg req_sent;
    assign req_wr    = apb_w;
    assign req_valid = (apb_w | apb_r) & ~req_sent;

    always @ (posedge clk or negedge rst_n) begin
        if (!rst_n)                             req_sent <= 1'b0;
        else if (!(apb_w | apb_r) || rsp_valid) req_sent <= 1'b0;
        else if (req_valid && req_ready)        req_sent <= 1'b1;
    end
`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);
    always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n)) begin
        if ($past(start) || $past(stop)) assert(!sda_oe);   // bus released at every START/STOP
        if (req_valid) assert(req_addr[7:0] != 8'hFF);      // PAGE register is local
        if ($past(req_valid) && !$past(req_ready) && $past(apb_w | apb_r) && (apb_w | apb_r) && !$past(rsp_valid))
            assert(req_valid && req_addr == $past(req_addr) && req_wr == $past(req_wr)); // request held until accepted
    end
`endif
    // rsp_err is intentionally ignored (reserved reads return 0, writes to RO regs are dropped).
endmodule
