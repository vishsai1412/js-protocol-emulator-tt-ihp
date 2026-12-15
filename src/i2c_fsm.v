// I2C slave control FSM + datapath (8-bit pointer + 2-bit PAGE register -> 10-bit word address,
// write data assembly, read data latch, tx byte mux).
// Pointer 0xFF is the PAGE register: handled here, never sent to the APB bus.
module i2c_fsm #(
    parameter [6:0] I2C_ADDR = 7'h42
)(
    input  wire        clk,
    input  wire        rst_n,
    // from detector
    input  wire        start,
    input  wire        stop,
    input  wire        scl_rise,
    input  wire        scl_fall,
    input  wire        sda,               // synchronized SDA
    // from collector
    input  wire        data_ready,
    input  wire [7:0]  parallel_collect,
    input  wire        ack_phase,
    // from bit_transmitter
    input  wire        tx_done,
    // APB master side
    input  wire        apb_done,          // = rsp_valid (1-cycle pulse)
    input  wire [15:0] rsp_rdata,
    output wire        apb_w,             // request level (write)
    output wire        apb_r,             // request level (read)
    output wire [9:0]  req_addr,
    output wire [15:0] req_wdata,
    // to ack_sender / bit_transmitter / pads
    output reg         ack_en,
    output wire        tx_load,
    output wire [7:0]  tx_byte
);

    localparam [3:0] IDLE      = 4'd0,
                     DEV_ADDR  = 4'd1,
                     PTR       = 4'd3,
                     DATA_HI   = 4'd4,
                     DATA_LO   = 4'd5,
                     APB_W     = 4'd6,
                     APB_R     = 4'd7,
                     LD_HI     = 4'd8,
                     TX_HI     = 4'd9,
                     ACK_HI    = 4'd10,
                     LD_LO     = 4'd11,
                     TX_LO     = 4'd12,
                     ACK_LO    = 4'd13,
                     WAIT_STOP = 4'd14;

    reg [3:0]  state, next_state;
    // PAGE accesses finish immediately; everything else waits for the APB response
    wire       done_eff;
    reg        ack_ended;               // 1 once the 9th scl_fall (end of ACK clock) has occurred
    reg [7:0]  ptr;                     // pointer inside the page
    reg [1:0]  page;                    // PAGE register: PADDR[9:8]
    reg [15:0] wdata, rdata;

    wire addr_match = (parallel_collect[7:1] == I2C_ADDR);
    wire rw_read    = parallel_collect[0];
    wire ack_edge   = scl_rise && ack_phase;
    // FIFO window: pointer stays fixed over 0x080-0x08F (TX 0x080, RX 0x088).
    wire [9:0] full_addr = {page, ptr};
    wire fifo_fixed = (full_addr[9:4] == 6'h08);
    // Pointer 0xFF in any page is the PAGE register (answered locally, no APB access).
    wire page_acc   = (ptr == 8'hFF);

    // ---------------- state memory ----------------
    always @ (posedge clk or negedge rst_n) begin : STATE_MEMORY
        if (!rst_n) state <= IDLE;
        else        state <= next_state;
    end

    // ---------------- next-state logic ----------------
    always @ (*) begin : NEXT_STATE_LOGIC
        next_state = state;
        if (stop)       next_state = IDLE;
        else if (start) next_state = DEV_ADDR;
        else case (state)
            IDLE:      ;
            DEV_ADDR:  if (data_ready) begin
                           if (!addr_match)  next_state = WAIT_STOP;
                           else if (rw_read) next_state = APB_R;
                           else              next_state = PTR;
                       end
            PTR:       if (data_ready) next_state = DATA_HI;
            DATA_HI:   if (data_ready) next_state = DATA_LO;
            DATA_LO:   if (data_ready) next_state = APB_W;
            APB_W:     if (done_eff)   next_state = DATA_HI;

            APB_R:     if (done_eff)   next_state = LD_HI;
            LD_HI:     if (ack_ended)  next_state = TX_HI;
            TX_HI:     if (tx_done)    next_state = ACK_HI;
            ACK_HI:    if (ack_edge)   next_state = sda ? WAIT_STOP : LD_LO;
            LD_LO:     if (ack_ended)  next_state = TX_LO;
            TX_LO:     if (tx_done)    next_state = ACK_LO;
            ACK_LO:    if (ack_edge)   next_state = sda ? WAIT_STOP : APB_R;

            WAIT_STOP: ;
            default:   next_state = IDLE;
        endcase
    end

    // ---------------- ACK clock completion tracker ----------------
    // Sets on the 9th scl_fall (when collector has cleared ack_phase at the 9th scl_rise).
    // Clears when a byte is loaded into the transmitter or on a new byte/transaction.
    always @ (posedge clk or negedge rst_n) begin
        if (!rst_n)
            ack_ended <= 1'b0;
        else if (start || stop || data_ready || tx_load)
            ack_ended <= 1'b0;
        else if (scl_fall && !ack_phase)
            ack_ended <= 1'b1;
    end

    // ---------------- ack_en ----------------
    wire rx_accept = data_ready && ( (state == DEV_ADDR && addr_match) ||
                                      state == PTR ||
                                      state == DATA_HI || state == DATA_LO );

    always @ (posedge clk or negedge rst_n) begin
        if (!rst_n)                        ack_en <= 1'b0;
        else if (start || stop)            ack_en <= 1'b0;
        else if (rx_accept)                ack_en <= 1'b1;
        else if (scl_fall && !ack_phase)   ack_en <= 1'b0;
    end

    // ---------------- datapath ----------------
    always @ (posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ptr   <= 8'd0;
            page  <= 2'd0;
            wdata <= 16'd0;
            rdata <= 16'd0;
        end
        else begin
            if (data_ready) begin
                case (state)
                    PTR:     ptr         <= parallel_collect;
                    DATA_HI: wdata[15:8] <= parallel_collect;
                    DATA_LO: wdata[7:0]  <= parallel_collect;
                    default: ;
                endcase
            end
            // auto-increment after each register (fixed inside the FIFO window)
            // (wraps 0xFF -> 0x00 inside the page; PAGE never changes by auto-increment)
            if (state == APB_W && done_eff && !fifo_fixed) ptr <= ptr + 8'd1;
            if (state == TX_LO && tx_done  && !fifo_fixed) ptr <= ptr + 8'd1;
            // PAGE register write (pointer 0xFF, low byte [1:0])
            if (state == APB_W && page_acc) page <= wdata[1:0];
            // latch the word returned by the APB read (PAGE value for pointer 0xFF)
            if (state == APB_R && done_eff) rdata <= page_acc ? {14'd0, page} : rsp_rdata;
        end
    end

    // ---------------- outputs ----------------
    assign tx_load   = (state == LD_HI || state == LD_LO) && ack_ended;
    assign tx_byte   = (state == LD_LO) ? rdata[7:0] : rdata[15:8];
    assign apb_w     = (state == APB_W) && !page_acc;
    assign apb_r     = (state == APB_R) && !page_acc;
    assign done_eff  = page_acc | apb_done;
    assign req_addr  = full_addr;
    assign req_wdata = wdata;

    // No clock stretching: the I2C clock must be slower than clk so the APB access finishes in time.

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);
    always @(*) if (rst_n) begin
        assert(state <= 4'd14 && state != 4'd2);          // only encoded states are reachable
        assert(!(apb_w && apb_r));                       // one request kind at a time
        if (apb_w || apb_r) assert(ptr != 8'hFF);        // PAGE register never reaches the bus
        if (tx_load) assert(state == LD_HI || state == LD_LO);
    end
    always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n)) begin
        if ($past(stop))  assert(state == IDLE && !ack_en);          // STOP always returns to idle
        if ($past(start) && !$past(stop)) assert(state == DEV_ADDR); // (repeated) START restarts
        if ($past(state) == WAIT_STOP && !$past(start) && !$past(stop)) assert(state == WAIT_STOP);
    end
`endif
endmodule
