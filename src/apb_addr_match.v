// =============================================================================
// Module      : apb_addr_match
// Description : Synthesisable Address Match + Wake block for the Protocol
//               Emulator ASIC. Supports 1-to-64 bit masked address/ID matching
//               (I2C, CAN, MAC, 1-Wire) and slot-counter matching (DMX512).
//               Ethernet mode (CTRL.eth_mode) takes its bits from the RX frame
//               gate and filters on the 48-bit destination MAC address, with
//               optional broadcast accept.
// Bus         : AMBA APB slave (10-bit word address, 16-bit data)
// =============================================================================
`timescale 1ns/1ps

module apb_addr_match (
    // Clock and active-low async reset
    input  wire        clk,
    input  wire        rst_n,

    // APB Slave Interface (10-bit word address, 16-bit data)
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [9:0]  paddr,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Receive Path Interface (from Clock Recovery & Protocol Helper)
    input  wire        frame_start,   // 1-cycle pulse marking start of frame
    input  wire        frame_stop,    // 1-cycle pulse marking end/abort of frame
    input  wire        rx_valid,      // 1-cycle strobe: rx_bit is valid
    input  wire        rx_bit,        // Retimed incoming serial bit

    // Ethernet Receive Interface (from RX frame gate), used when eth_mode = 1
    input  wire        eth_frame_start, // 1-cycle pulse after the SFD, before the first bit
    input  wire        eth_frame_stop,  // 1-cycle pulse at end of frame
    input  wire        eth_rx_valid,    // 1-cycle strobe: eth_rx_bit is valid
    input  wire        eth_rx_bit,      // Serial bit in wire order (RXD0, then RXD1)
    output wire        eth_accept,      // Level: this frame is for us (MAC or broadcast)

    // State Machine (SM0) & Interrupt (CFG+IRQ) Interface
    input  wire        sm_wake_ack,   // 1-cycle pulse from SM0 acknowledging wake
    output wire        wake_out,      // Level wake signal to SM0
    output wire        irq_out,       // Interrupt request to CFG+IRQ
    output wire        match_pulse    // 1-cycle pulse on every match (to Trigger + Inject)
);

    // -------------------------------------------------------------------------
    // Local Register Offsets (word-addressed, paddr[3:0])
    // -------------------------------------------------------------------------
    localparam [3:0] REG_CTRL     = 4'h0;
    localparam [3:0] REG_NBITS    = 4'h1;
    localparam [3:0] REG_STATUS   = 4'h2;
    localparam [3:0] REG_SLOT_CNT = 4'h3;
    localparam [3:0] REG_ADDR0    = 4'h4;
    localparam [3:0] REG_ADDR1    = 4'h5;
    localparam [3:0] REG_ADDR2    = 4'h6;
    localparam [3:0] REG_ADDR3    = 4'h7;
    localparam [3:0] REG_MASK0    = 4'h8;
    localparam [3:0] REG_MASK1    = 4'h9;
    localparam [3:0] REG_MASK2    = 4'hA;
    localparam [3:0] REG_MASK3    = 4'hB;
    localparam [3:0] REG_CAPT0    = 4'hC;
    localparam [3:0] REG_CAPT1    = 4'hD;
    localparam [3:0] REG_CAPT2    = 4'hE;
    localparam [3:0] REG_CAPT3    = 4'hF;

    localparam [6:0] MAC_BITS     = 7'd48;

    // -------------------------------------------------------------------------
    // Configuration & Status Registers
    // -------------------------------------------------------------------------
    reg        en_reg;
    reg        lsb_first_reg;
    reg        irq_en_reg;
    reg        wake_en_reg;
    reg        auto_rearm_reg;
    reg        slot_mode_reg;
    reg        eth_mode_reg;    // 1 = Ethernet MAC filter, 0 = serial receive path
    reg        bcast_en_reg;    // Ethernet mode: also accept FF:FF:FF:FF:FF:FF

    reg [6:0]  nbits_reg;       // 1..64 (0 maps to 64)
    reg [63:0] addr_reg;        // Target address / ID / slot
    reg [63:0] mask_reg;        // Bitmask (1 = compare, 0 = wildcard)

    // Datapath & State Registers
    reg        busy_reg;
    reg [6:0]  bit_cnt_reg;
    reg [15:0] slot_cnt_reg;
    reg [63:0] shift_reg;
    reg [63:0] capt_reg;

    reg        match_sticky_reg;
    reg        mismatch_sticky_reg;
    reg        wake_reg;
    reg        bcast_hit_reg;   // Last match was a broadcast frame
    reg        eth_accept_reg;
    reg        match_pulse_reg;

    // -------------------------------------------------------------------------
    // Bit Source Select
    // -------------------------------------------------------------------------
    // Only one source is live at a time. Change eth_mode only while en = 0.
    wire       src_start = eth_mode_reg ? eth_frame_start : frame_start;
    wire       src_stop  = eth_mode_reg ? eth_frame_stop  : frame_stop;
    wire       src_valid = eth_mode_reg ? eth_rx_valid    : rx_valid;
    wire       src_bit   = eth_mode_reg ? eth_rx_bit      : rx_bit;

    // Ethernet mode fixes the format: 48 bits, LSB first, no slot counting
    wire       lsb_first_eff = lsb_first_reg || eth_mode_reg;
    wire       slot_mode_eff = slot_mode_reg && !eth_mode_reg;

    // -------------------------------------------------------------------------
    // APB Handshake Signals (Zero Wait-State)
    // -------------------------------------------------------------------------
    wire       apb_write = psel && penable && pwrite;
    wire [3:0] reg_off   = paddr[3:0];

    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    // -------------------------------------------------------------------------
    // Combinational Bit-Accumulation & Masked Comparison
    // -------------------------------------------------------------------------
    wire [6:0]  nbits_eff  = eth_mode_reg ? MAC_BITS :
                             (nbits_reg == 7'd0 || nbits_reg > 7'd64) ? 7'd64 : nbits_reg;
    wire [63:0] width_mask = (nbits_eff == 7'd64) ? 64'hFFFF_FFFF_FFFF_FFFF
                                                  : ((64'd1 << nbits_eff) - 64'd1);
    wire [63:0] eff_mask   = mask_reg & width_mask;

    // Right-align incoming bit regardless of MSB-first or LSB-first order
    wire [63:0] next_shift = lsb_first_eff
                             ? (shift_reg | ({63'd0, src_bit} << bit_cnt_reg[5:0]))
                             : {shift_reg[62:0], src_bit};

    wire        header_done = (bit_cnt_reg + 7'd1 == nbits_eff);
    wire        bit_match   = ((next_shift & eff_mask) == (addr_reg & eff_mask));
    wire        bcast_match = eth_mode_reg && bcast_en_reg && (&next_shift[47:0]);
    wire        slot_match  = ((slot_cnt_reg & mask_reg[15:0]) == (addr_reg[15:0] & mask_reg[15:0]));

    // Allow arming on frame_start if enabled and either auto_rearm is set or not latched
    wire        can_arm     = en_reg && (auto_rearm_reg || !match_sticky_reg);

    // -------------------------------------------------------------------------
    // Outputs
    // -------------------------------------------------------------------------
    assign wake_out = wake_reg;
    assign irq_out  = irq_en_reg && match_sticky_reg;

    // Still high in the eth_frame_stop cycle, low from the next one
    assign eth_accept  = eth_accept_reg;
    assign match_pulse = match_pulse_reg;

    // -------------------------------------------------------------------------
    // Sequential Logic: APB Writes + Receive Path Engine
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_reg              <= 1'b0;
            lsb_first_reg       <= 1'b0;
            irq_en_reg          <= 1'b0;
            wake_en_reg         <= 1'b1;
            auto_rearm_reg      <= 1'b1;
            slot_mode_reg       <= 1'b0;
            eth_mode_reg        <= 1'b0;
            bcast_en_reg        <= 1'b0;
            nbits_reg           <= 7'd7;
            addr_reg            <= 64'd0;
            mask_reg            <= 64'hFFFF_FFFF_FFFF_FFFF;
            busy_reg            <= 1'b0;
            bit_cnt_reg         <= 7'd0;
            slot_cnt_reg        <= 16'd0;
            shift_reg           <= 64'd0;
            capt_reg            <= 64'd0;
            match_sticky_reg    <= 1'b0;
            mismatch_sticky_reg <= 1'b0;
            wake_reg            <= 1'b0;
            bcast_hit_reg       <= 1'b0;
            eth_accept_reg      <= 1'b0;
            match_pulse_reg     <= 1'b0;
        end else begin
            match_pulse_reg <= 1'b0;

            // 1. APB Register Writes
            if (apb_write) begin
                case (reg_off)
                    REG_CTRL: begin
                        en_reg         <= pwdata[0];
                        lsb_first_reg  <= pwdata[1];
                        irq_en_reg     <= pwdata[2];
                        wake_en_reg    <= pwdata[3];
                        auto_rearm_reg <= pwdata[4];
                        slot_mode_reg  <= pwdata[5];
                        eth_mode_reg   <= pwdata[6];
                        bcast_en_reg   <= pwdata[7];
                        if (!pwdata[0]) begin
                            busy_reg       <= 1'b0;
                            wake_reg       <= 1'b0;
                            eth_accept_reg <= 1'b0;
                        end
                    end
                    REG_NBITS: nbits_reg       <= pwdata[6:0];
                    REG_STATUS: begin
                        // Write-1-to-Clear sticky flags
                        if (pwdata[0]) begin
                            match_sticky_reg <= 1'b0;
                            bcast_hit_reg    <= 1'b0;
                            wake_reg         <= 1'b0;
                        end
                        if (pwdata[1]) begin
                            mismatch_sticky_reg <= 1'b0;
                        end
                    end
                    REG_ADDR0: addr_reg[15:0]  <= pwdata;
                    REG_ADDR1: addr_reg[31:16] <= pwdata;
                    REG_ADDR2: addr_reg[47:32] <= pwdata;
                    REG_ADDR3: addr_reg[63:48] <= pwdata;
                    REG_MASK0: mask_reg[15:0]  <= pwdata;
                    REG_MASK1: mask_reg[31:16] <= pwdata;
                    REG_MASK2: mask_reg[47:32] <= pwdata;
                    REG_MASK3: mask_reg[63:48] <= pwdata;
                    default: ;
                endcase
            end

            // 2. SM0 Wake Acknowledge
            if (sm_wake_ack) begin
                wake_reg <= 1'b0;
            end

            // 3. Receive Path Framing & Comparison
            //    Hardware match events take priority over simultaneous W1C
            if (src_stop) begin
                busy_reg       <= 1'b0;
                wake_reg       <= 1'b0;
                eth_accept_reg <= 1'b0;
            end else if (src_start) begin
                eth_accept_reg <= 1'b0;
                bit_cnt_reg  <= 7'd0;
                slot_cnt_reg <= 16'd0;
                shift_reg    <= 64'd0;
                if (can_arm) begin
                    busy_reg <= 1'b1;
                end else begin
                    busy_reg <= 1'b0;
                end
            end else if (busy_reg && src_valid) begin
                if (!slot_mode_eff) begin
                    // --- Standard Bit-Level Address / ID Mode ---
                    if (header_done) begin
                        capt_reg    <= next_shift;
                        busy_reg    <= 1'b0;
                        bit_cnt_reg <= nbits_eff;
                        if (bit_match || bcast_match) begin
                            match_sticky_reg <= 1'b1;
                            match_pulse_reg  <= 1'b1;
                            bcast_hit_reg    <= bcast_match;
                            eth_accept_reg   <= eth_mode_reg;
                            if (wake_en_reg) begin
                                wake_reg <= 1'b1;
                            end
                        end else begin
                            mismatch_sticky_reg <= 1'b1;
                        end
                    end else begin
                        shift_reg   <= next_shift;
                        bit_cnt_reg <= bit_cnt_reg + 7'd1;
                    end
                end else begin
                    // --- Slot-Counter Mode (e.g., DMX512) ---
                    if (header_done) begin
                        if (slot_match) begin
                            capt_reg         <= next_shift;
                            busy_reg         <= 1'b0;
                            match_sticky_reg <= 1'b1;
                            match_pulse_reg  <= 1'b1;
                            bcast_hit_reg    <= 1'b0;
                            if (wake_en_reg) begin
                                wake_reg <= 1'b1;
                            end
                        end else begin
                            slot_cnt_reg <= slot_cnt_reg + 16'd1;
                            bit_cnt_reg  <= 7'd0;
                            shift_reg    <= 64'd0;
                        end
                    end else begin
                        shift_reg   <= next_shift;
                        bit_cnt_reg <= bit_cnt_reg + 7'd1;
                    end
                end
            end

            // 4. A disabled block is always idle, even if a frame starts in the
            //    same cycle as the CTRL write that clears en
            if (!en_reg) begin
                busy_reg       <= 1'b0;
                wake_reg       <= 1'b0;
                eth_accept_reg <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Combinational APB Read Multiplexer
    // -------------------------------------------------------------------------
    always @(*) begin
        prdata = 16'd0;
        if (psel && !pwrite) begin
            case (reg_off)
                REG_CTRL:     prdata = {8'd0, bcast_en_reg, eth_mode_reg, slot_mode_reg, auto_rearm_reg,
                                        wake_en_reg, irq_en_reg, lsb_first_reg, en_reg};
                REG_NBITS:    prdata = {9'd0, nbits_reg};
                REG_STATUS:   prdata = {4'd0, bcast_hit_reg, bit_cnt_reg, wake_reg, busy_reg,
                                        mismatch_sticky_reg, match_sticky_reg};
                REG_SLOT_CNT: prdata = slot_cnt_reg;
                REG_ADDR0:    prdata = addr_reg[15:0];
                REG_ADDR1:    prdata = addr_reg[31:16];
                REG_ADDR2:    prdata = addr_reg[47:32];
                REG_ADDR3:    prdata = addr_reg[63:48];
                REG_MASK0:    prdata = mask_reg[15:0];
                REG_MASK1:    prdata = mask_reg[31:16];
                REG_MASK2:    prdata = mask_reg[47:32];
                REG_MASK3:    prdata = mask_reg[63:48];
                REG_CAPT0:    prdata = capt_reg[15:0];
                REG_CAPT1:    prdata = capt_reg[31:16];
                REG_CAPT2:    prdata = capt_reg[47:32];
                REG_CAPT3:    prdata = capt_reg[63:48];
                default:      prdata = 16'd0;
            endcase
        end
    end

endmodule