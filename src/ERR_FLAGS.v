`default_nettype none

// ERR_FLAGS APB Slave (window 10'h130 - 10'h13F, 10-bit word addr, 16-bit data)
// Updated for JSVersion6:
//   - Bit  5: protocol helper OR USB bit-stuffing error (stuffing_err_i | usb_stuff_err_i)
//   - Bit 11: overflow flag (unchanged; set when any new error hits an active flag)
//   - Bit 12: USB bad PID error          (usb_pid_err_i)
//   - Bit 13: USB CRC5/CRC16 error       (usb_crc_err_i)
//   - Bit 14: Ethernet RX bad CRC32      (eth_crc_err_i)
//   - Bit 15: Ethernet RX dropped frame  (eth_drop_err_i)
module err_flags_apb_slave #(
    parameter [5:0] BASE_ADDR_PREFIX = 6'h13 // Matches 10-bit APB window 10'h130 - 10'h13F
) (
    // AMBA APB Slave Clock & Reset
    input  wire        PCLK,               // APB / system clock
    input  wire        PRESETn,            // Active-low asynchronous reset
    input  wire        ena_i,              // Global chip enable from top-level
    input  wire        clear_i,            // Level: clear all sticky flags (BLACKBOX clear_err during re-arm).
                                           // A new error in the same cycle still wins (set-over-clear).

    // AMBA APB Slave Bus Interface (10-bit word addr, 16-bit data)
    input  wire        PSEL,               // APB slave select
    input  wire        PENABLE,            // APB transfer enable (Access phase when high)
    input  wire        PWRITE,             // APB direction: 1=write, 0=read
    input  wire [9:0]  PADDR,              // 10-bit APB word address
    input  wire [15:0] PWDATA,             // 16-bit APB write data
    output reg  [15:0] PRDATA,             // 16-bit APB read data
    output wire        PREADY,             // APB slave ready (always 1 for 0-wait-state)
    output reg         PSLVERR,            // APB slave error (RO write or unmapped offset)

    // Single-cycle Error Strobe Inputs from Chip Subsystems (JS v5 + JS v6)
    input  wire        parity_err_i,       // Bit 0:  Parity unit mismatch
    input  wire        crc_err_i,          // Bit 1:  CRC engine checksum failure
    input  wire        nack_err_i,         // Bit 2:  Protocol helper / SM0 missing ACK
    input  wire        timeout_err_i,      // Bit 3:  Protocol timeout violation
    input  wire        framing_err_i,      // Bit 4:  Clock recovery / UART framing fault
    input  wire        stuffing_err_i,     // Bit 5:  Protocol helper bit-stuffing error
    input  wire        watch_timing_err_i, // Bit 6:  GREMLIN WATCH timing rule violation
    input  wire        dpll_unlock_err_i,  // Bit 7:  Clock recovery DPLL lock loss
    input  wire        rx_fifo_ovf_i,      // Bit 8:  FIFO bank RX overflow
    input  wire        tx_fifo_unf_i,      // Bit 9:  FIFO bank TX underflow
    input  wire        addr_arb_err_i,     // Bit 10: Address match / bus arbitration fault
    // JSVersion6 USB (slot 17) & Ethernet RX (slot 18) error strobes
    input  wire        usb_stuff_err_i,    // Bit 5 (OR): USB line layer bit-stuffing error
    input  wire        usb_pid_err_i,      // Bit 12: USB packet/protocol bad PID
    input  wire        usb_crc_err_i,      // Bit 13: USB packet/protocol CRC5/CRC16 failure
    input  wire        eth_crc_err_i,      // Bit 14: Ethernet RX bad CRC32
    input  wire        eth_drop_err_i,     // Bit 15: Ethernet RX dropped frame

    // Outputs to CFG+IRQ, BLACKBOX, and Trigger + Inject (slot 19)
    output wire        err_irq_o,          // Level-sensitive masked interrupt to CFG+IRQ (ext_irq_i[0])
    output wire        bb_trig_o,          // 1-cycle zero-skew freeze trigger to BLACKBOX / Trigger+Inject
    output wire [15:0] bb_err_vec_o        // Pre-registered status snapshot for BLACKBOX
);

    // Register Index Map (decoded from PADDR[2:0]; PADDR[3] must be 0)
    localparam [2:0] REG_STATUS   = 3'h0; // 0x0: R/W1C sticky error flags
    localparam [2:0] REG_IRQ_MASK = 3'h1; // 0x1: R/W IRQ enable mask
    localparam [2:0] REG_BB_MASK  = 3'h2; // 0x2: R/W BLACKBOX / trigger mask
    localparam [2:0] REG_RAW      = 3'h3; // 0x3: RO unlatched live error inputs
    localparam [2:0] REG_FORCE    = 3'h4; // 0x4: WO synthetic error pulse hook
    localparam [2:0] REG_CTRL     = 3'h5; // 0x5: R/W [0]=global_en

    // Implemented Bit Masks (JS v6 uses all 16 flag bits [15:0])
    localparam [15:0] VALID_FLAG_MASK = 16'hFFFF; // Bits [15:0] all implemented
    localparam [15:0] VALID_CTRL_MASK = 16'h0001; // Bits [15:1] reserved as 0 (bit1 byte_mode removed)

    // Internal 16-bit Registers
    reg  [15:0] err_status_q;   // Sticky fault flags
    reg  [15:0] err_irq_mask_q; // IRQ mask register
    reg  [15:0] err_bb_mask_q;  // BLACKBOX trigger mask register
    reg  [15:0] err_ctrl_q;     // Control register

    // APB Slave Decode & Transfer Phase Wires
    wire        slave_sel;      // High when PSEL and 10-bit prefix match
    wire [2:0]  reg_idx;        // 16-bit register selector
    wire        err_cond;       // Invalid access condition (write to RO or unmapped reg)
    wire        apb_access;     // APB Access phase (PSEL && PENABLE) for this slave
    wire        apb_wr_fire;    // Valid APB write commit in Access phase
    wire        apb_rd_fire;    // Valid APB read access in Access phase
    wire        ctrl_global_en; // Bit 0 of ERR_CTRL: enables hardware error capture

    // Error Aggregation & Next-State Signals
    wire        stuffing_err_eff; // Combined protocol helper + USB bit-stuffing error
    wire [10:0] raw_core_lo;      // Live hardware error inputs packed into [10:0]
    wire [3:0]  raw_core_hi;      // Live JS v6 USB/Ethernet error inputs packed into [15:12]
    wire [15:0] raw_err_word;     // Live error vector for ERR_RAW (bit 11 overflow = 0)
    wire [10:0] hw_err_lo;        // Gated hardware error strobes [10:0]
    wire [3:0]  hw_err_hi;        // Gated hardware error strobes [15:12]
    reg  [15:0] err_force_pulse;  // 1-cycle software-forced error strobes
    wire [10:0] eff_core_lo;      // Combined hardware + software core error strobes [10:0]
    wire [3:0]  eff_core_hi;      // Combined hardware + software core error strobes [15:12]
    wire        ovf_pulse;        // Bit 11 strobe: set if new error hits an active flag
    wire [15:0] eff_err_pulse;    // Complete 16-bit incoming error pulse vector
    reg  [15:0] w1c_mask;         // Active Write-1-to-Clear mask for ERR_STATUS
    wire [15:0] err_status_next;  // Next-cycle sticky status (Set-over-Clear priority)
    reg  [15:0] rd_reg_word;      // Selected 16-bit register word for read mux

    // APB Slave Decoding (zero wait states)
    assign slave_sel      = PSEL && (PADDR[9:4] == BASE_ADDR_PREFIX);
    assign reg_idx        = PADDR[2:0];
    assign PREADY         = 1'b1;
    assign err_cond       = PADDR[3] || (reg_idx > REG_CTRL) || ((reg_idx == REG_RAW) && PWRITE);
    assign apb_access     = slave_sel && PENABLE && PREADY;
    assign apb_wr_fire    = apb_access && PWRITE && !err_cond;
    assign apb_rd_fire    = apb_access && !PWRITE && !err_cond;

    // Control Bits
    assign ctrl_global_en = err_ctrl_q[0];

    // Pack Live Error Inputs
    assign stuffing_err_eff = stuffing_err_i | usb_stuff_err_i;
    assign raw_core_lo = {
        addr_arb_err_i,     // [10]
        tx_fifo_unf_i,      // [9]
        rx_fifo_ovf_i,      // [8]
        dpll_unlock_err_i,  // [7]
        watch_timing_err_i, // [6]
        stuffing_err_eff,   // [5]
        framing_err_i,      // [4]
        timeout_err_i,      // [3]
        nack_err_i,         // [2]
        crc_err_i,          // [1]
        parity_err_i        // [0]
    };
    assign raw_core_hi = {
        eth_drop_err_i,     // [15]
        eth_crc_err_i,      // [14]
        usb_crc_err_i,      // [13]
        usb_pid_err_i       // [12]
    };
    assign raw_err_word = {raw_core_hi, 1'b0, raw_core_lo};

    // Combinational W1C and Force Pulse Generation (active only during APB Access write)
    always @(*) begin
        w1c_mask        = 16'h0000;
        err_force_pulse = 16'h0000;
        if (apb_wr_fire && (reg_idx == REG_STATUS)) w1c_mask        = PWDATA & VALID_FLAG_MASK;
        if (clear_i)                                w1c_mask        = VALID_FLAG_MASK;
        if (apb_wr_fire && (reg_idx == REG_FORCE))  err_force_pulse = PWDATA & VALID_FLAG_MASK;
    end

    // Error Aggregation, Overflow Detection, and Set-over-Clear Priority
    assign hw_err_lo       = (ena_i && ctrl_global_en) ? raw_core_lo : 11'b0;
    assign hw_err_hi       = (ena_i && ctrl_global_en) ? raw_core_hi : 4'b0;
    assign eff_core_lo     = hw_err_lo | err_force_pulse[10:0];
    assign eff_core_hi     = hw_err_hi | err_force_pulse[15:12];
    assign ovf_pulse       = (|(eff_core_hi & err_status_q[15:12])) |
                             (|(eff_core_lo & err_status_q[10:0]))  |
                             err_force_pulse[11];
    assign eff_err_pulse   = {eff_core_hi, ovf_pulse, eff_core_lo};
    assign err_status_next = (eff_err_pulse | (err_status_q & ~w1c_mask)) & VALID_FLAG_MASK;

    // Combinational Read Register Mux
    always @(*) begin
        case (reg_idx)
            REG_STATUS:   rd_reg_word = err_status_q;
            REG_IRQ_MASK: rd_reg_word = err_irq_mask_q;
            REG_BB_MASK:  rd_reg_word = err_bb_mask_q;
            REG_RAW:      rd_reg_word = raw_err_word;
            REG_FORCE:    rd_reg_word = 16'h0000;
            REG_CTRL:     rd_reg_word = err_ctrl_q;
            default:      rd_reg_word = 16'h0000;
        endcase
    end

    // APB Slave Read Data & Slave Error Drive (active only in Access phase when selected)
    always @(*) begin
        PRDATA  = 16'h0000;
        PSLVERR = 1'b0;
        if (slave_sel && PENABLE) begin
            PSLVERR = err_cond;
            if (!PWRITE && !err_cond) PRDATA = rd_reg_word;
        end
    end

    // Sequential Register Updates
    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            err_status_q   <= 16'h0000;
            err_irq_mask_q <= 16'h0000;
            err_bb_mask_q  <= 16'h0000;
            err_ctrl_q     <= 16'h0001; // Default: global_en=1
        end else begin
            err_status_q <= err_status_next;
            if (apb_wr_fire) begin
                case (reg_idx)
                    REG_IRQ_MASK: err_irq_mask_q <= PWDATA & VALID_FLAG_MASK;
                    REG_BB_MASK:  err_bb_mask_q  <= PWDATA & VALID_FLAG_MASK;
                    REG_CTRL:     err_ctrl_q     <= PWDATA & VALID_CTRL_MASK;
                    default: ; // ERR_STATUS and ERR_FORCE are handled via combinational W1C/pulse paths
                endcase
            end
        end
    end

    // Downstream Interrupt and BLACKBOX / Trigger+Inject Outputs
    assign err_irq_o    = |(err_status_q & err_irq_mask_q);
    assign bb_trig_o    = |(eff_err_pulse & err_bb_mask_q);
    assign bb_err_vec_o = err_status_next;

endmodule

`default_nettype wire
