// Parity slot: decides WHICH bit time is the parity / T-bit and does the
// bit-level handling around it. The XOR math stays in parity_unit.
//   TX: parity is captured at frame_start (word still whole in OSR)
//   RX: parity is checked at the slot (all data bits are in ISR)
module parity_slot (
    input  wire        clk,
    input  wire        rst,            // active low
    // config
    input  wire [1:0]  cfg_mode,       // 0 off, 1 parity bit, 2 T-bit flag
    input  wire [3:0]  cfg_nbits_m1,   // data bits before the slot, minus 1 (1..16)
    input  wire        cfg_odd,        // 1 = odd parity (I3C T-bit on write)
    // stream control
    input  wire        tx_dir,         // 1 = we send the data bits
    input  wire        frame_start,    // pulse: new word (OSR loaded / ISR cleared)
    input  wire        bit_tick,       // pulse: one DATA bit time ended
    input  wire        rx_bit,         // received bit, valid on bit_tick
    input  wire        t_flag_in,      // TX T-bit flag (1 = continue), flag mode
    // parity_unit side
    input  wire        parity_bit,
    input  wire        parity_err,
    output wire        pu_check_en,
    output wire        pu_odd,
    output wire [15:0] pu_mask,
    output wire        pu_rx_parity,
    output wire        pu_sel_rx,      // data mux: 1 = ISR (RX), 0 = OSR (TX)
    // to SM0 / pad path
    output wire        slot_o,         // current bit time is the slot, not data
    output wire        stall_o,        // TX: hold OSR, do not shift
    output wire        slot_bit_o,     // TX: bit to put on the line
    // status
    output reg         rx_err_o,       // pulse: parity mismatch
    output reg         t_end_o         // pulse: RX T-bit was 0 (end of data)
);
    localparam [1:0] M_OFF = 2'd0, M_PAR = 2'd1, M_FLAG = 2'd2;

    reg        active;
    reg  [4:0] cnt;
    reg        tx_par_q;
    reg        rx_par_q;
    reg        chk;

    wire [4:0]  nbits   = {1'b0, cfg_nbits_m1} + 5'd1;
    wire        in_slot = active && (cnt == nbits);
    wire [16:0] mask_f  = (17'd1 << nbits) - 17'd1;

    assign pu_mask      = mask_f[15:0];
    assign pu_odd       = cfg_odd;
    assign pu_sel_rx    = ~tx_dir;
    assign pu_check_en  = chk;
    assign pu_rx_parity = rx_par_q;

    assign slot_o     = in_slot;
    assign stall_o    = in_slot & tx_dir;
    assign slot_bit_o = (cfg_mode == M_FLAG) ? t_flag_in : tx_par_q;

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            active   <= 1'b0;
            cnt      <= 5'd0;
            tx_par_q <= 1'b0;
            rx_par_q <= 1'b0;
            chk      <= 1'b0;
            rx_err_o <= 1'b0;
            t_end_o  <= 1'b0;
        end else begin
            rx_err_o <= 1'b0;
            t_end_o  <= 1'b0;

            if (chk) begin
                rx_err_o <= parity_err;
                chk      <= 1'b0;
            end

            if (frame_start) begin
                active   <= (cfg_mode != M_OFF);
                cnt      <= 5'd0;
                tx_par_q <= parity_bit;
            end else if (bit_tick && active) begin
                if (!in_slot) begin
                    cnt <= cnt + 5'd1;
                end else begin
                    active <= 1'b0;
                    if (!tx_dir) begin
                        if (cfg_mode == M_PAR) begin
                            rx_par_q <= rx_bit;
                            chk      <= 1'b1;
                        end else if (cfg_mode == M_FLAG && !rx_bit) begin
                            t_end_o  <= 1'b1;
                        end
                    end
                end
            end
        end
    end
endmodule
