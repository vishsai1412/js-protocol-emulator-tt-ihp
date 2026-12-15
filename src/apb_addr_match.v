// =============================================================================
// Module      : apb_addr_match
// Description : Synthesisable Address Match + Wake block for the Protocol
//               Emulator ASIC. Supports 1-to-64 bit masked address/ID matching
//               (I2C, CAN, MAC, 1-Wire) and slot-counter matching (DMX512).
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

    // State Machine (SM0) & Interrupt (CFG+IRQ) Interface
    input  wire        sm_wake_ack,   // 1-cycle pulse from SM0 acknowledging wake
    output wire        wake_out,      // Level wake signal to SM0
    output wire        irq_out        // Interrupt request to CFG+IRQ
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

    // -------------------------------------------------------------------------
    // Configuration & Status Registers
    // -------------------------------------------------------------------------
    reg        en_reg;
    reg        lsb_first_reg;
    reg        irq_en_reg;
    reg        wake_en_reg;
    reg        auto_rearm_reg;
    reg        slot_mode_reg;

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
    wire [6:0]  nbits_eff  = (nbits_reg == 7'd0 || nbits_reg > 7'd64) ? 7'd64 : nbits_reg;
    wire [63:0] width_mask = (nbits_eff == 7'd64) ? 64'hFFFF_FFFF_FFFF_FFFF
                                                  : ((64'd1 << nbits_eff) - 64'd1);
    wire [63:0] eff_mask   = mask_reg & width_mask;

    // Right-align incoming bit regardless of MSB-first or LSB-first order
    wire [63:0] next_shift = lsb_first_reg
                             ? (shift_reg | ({63'd0, rx_bit} << bit_cnt_reg[5:0]))
                             : {shift_reg[62:0], rx_bit};

    wire        header_done = (bit_cnt_reg + 7'd1 == nbits_eff);
    wire        bit_match   = ((next_shift & eff_mask) == (addr_reg & eff_mask));
    wire        slot_match  = ((slot_cnt_reg & mask_reg[15:0]) == (addr_reg[15:0] & mask_reg[15:0]));

    // Allow arming on frame_start if enabled and either auto_rearm is set or not latched
    wire        can_arm     = en_reg && (auto_rearm_reg || !match_sticky_reg);

    // -------------------------------------------------------------------------
    // Outputs
    // -------------------------------------------------------------------------
    assign wake_out = wake_reg;
    assign irq_out  = irq_en_reg && match_sticky_reg;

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
        end else begin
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
                        if (!pwdata[0]) begin
                            busy_reg <= 1'b0;
                            wake_reg <= 1'b0;
                        end
                    end
                    REG_NBITS: nbits_reg       <= pwdata[6:0];
                    REG_STATUS: begin
                        // Write-1-to-Clear sticky flags
                        if (pwdata[0]) begin
                            match_sticky_reg <= 1'b0;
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
            if (frame_stop) begin
                busy_reg <= 1'b0;
                wake_reg <= 1'b0;
            end else if (frame_start) begin
                bit_cnt_reg  <= 7'd0;
                slot_cnt_reg <= 16'd0;
                shift_reg    <= 64'd0;
                if (can_arm) begin
                    busy_reg <= 1'b1;
                end else begin
                    busy_reg <= 1'b0;
                end
            end else if (busy_reg && rx_valid) begin
                if (!slot_mode_reg) begin
                    // --- Standard Bit-Level Address / ID Mode ---
                    if (header_done) begin
                        capt_reg    <= next_shift;
                        busy_reg    <= 1'b0;
                        bit_cnt_reg <= nbits_eff;
                        if (bit_match) begin
                            match_sticky_reg <= 1'b1;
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
        end
    end

    // -------------------------------------------------------------------------
    // Combinational APB Read Multiplexer
    // -------------------------------------------------------------------------
    always @(*) begin
        prdata = 16'd0;
        if (psel && !pwrite) begin
            case (reg_off)
                REG_CTRL:     prdata = {10'd0, slot_mode_reg, auto_rearm_reg,
                                        wake_en_reg, irq_en_reg, lsb_first_reg, en_reg};
                REG_NBITS:    prdata = {9'd0, nbits_reg};
                REG_STATUS:   prdata = {5'd0, bit_cnt_reg, wake_reg, busy_reg,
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
