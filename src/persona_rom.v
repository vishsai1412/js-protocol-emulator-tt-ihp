// ============================================================================
// persona_rom.v - Pre-verified Protocol Persona ROM + IMEM Auto-Loader
//
// Project:  Jane Street Protocol Emulator ASIC (JS Version 5)
// Bus:      APB3 Slave, 10-bit word address (decodes paddr[3:0]), 16-bit data,
//           0-wait-state (pready = 1). Interconnect slot 4: 0x0A0-0x0AF (apb_interconnect.v).
// ISA:      16-bit RP2040-style PIO instructions matching rtl/decoder.v,
//           rtl/machine.v, and rtl/scratch.v (NOP = 16'hA042 = MOV Y, Y).
//
// Register Map (local offset paddr[3:0]):
//   Off   Name           Access  Bits
//   0x00  PERSONA_SEL    RW      [2:0]   Selected persona ID (0..NUM_PERSONAS-1)
//   0x01  PERSONA_CTRL   RW/W1P  [0]     START   (W1P: begin IMEM load; reads 0)
//                                [1]     ABORT   (W1P: abort active load; reads 0)
//                                [2]     PAD_NOP (RW, rst 1: pad unused slots with NOP)
//   0x02  PERSONA_STAT   R/W1C   [0]     BUSY         (RO: transfer in progress)
//                                [1]     DONE         (R/W1C: load completed)
//                                [2]     ERR_RUN_MODE (R/W1C: load_mode==0 fault)
//                                [3]     ABORTED      (R/W1C: aborted by host)
//                                [13:8]  WORDS_WRITTEN (RO: 0..32 words written)
//   0x03  PERSONA_INFO   RO      [7:0]   NUM_PERSONAS (8)
//                                [13:8]  PROG_LEN of selected persona (1..32)
//   0x04  REC_EXECCTRL   RO      [15:0]  Recommended SM EXECCTRL for selected persona
//   0x05  REC_SHIFTCTRL  RO      [15:0]  Recommended SM SHIFTCTRL for selected persona
//   0x06  PEEK_ADDR      RW      [4:0]   Instruction index (0..31) for ROM peek
//   0x07  PEEK_DATA      RO      [15:0]  16-bit ROM word at [PERSONA_SEL][PEEK_ADDR]
//
// Integration with apb_imem / imem:
//   When loader_active == 1, mux imem's write port (bus_sel, bus_write,
//   bus_addr[4:0], bus_data_in[15:0]) to (imem_wr_en, 1'b1, imem_wr_addr,
//   imem_wr_data). One 16-bit instruction is written per clock cycle (up to 32
//   cycles for a full padded load).
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module persona_rom #(
    parameter ADDR_W       = 10,
    parameter DATA_W       = 16,
    parameter IMEM_AW      = 5,
    parameter IMEM_DEPTH   = 32,
    parameter NUM_PERSONAS = 8
)(
    // ---- Clock & Reset -----------------------------------------------------
    input  wire                  clk,
    input  wire                  rst_n,

    // ---- Load Mode Gate (from load_reg: 1 = load mode, 0 = run mode) -------
    input  wire                  load_mode,

    // ---- APB3 Slave Interface (10-bit word addr, 16-bit data) --------------
    /* verilator lint_off UNUSEDSIGNAL */   // only paddr[3:0] is decoded; the slot is chosen by apb_interconnect
    input  wire [ADDR_W-1:0]     paddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                  psel,
    input  wire                  penable,
    input  wire                  pwrite,
    input  wire [DATA_W-1:0]     pwdata,
    output reg  [DATA_W-1:0]     prdata,
    output wire                  pready,
    output wire                  pslverr,

    // ---- IMEM Loader Master Write Port (to imem / apb_imem mux) ------------
    output wire                  loader_active,  // High while loader owns IMEM port
    output reg                   imem_wr_en,     // 1-cycle write strobe per word
    output reg  [IMEM_AW-1:0]    imem_wr_addr,   // Word address 0..31
    output reg  [DATA_W-1:0]     imem_wr_data,   // 16-bit instruction word

    // ---- Optional Status Pulse (to CFG+IRQ) --------------------------------
    output reg                   load_done_pulse // 1-cycle pulse on clean completion
);

    // ------------------------------------------------------------------------
    // Local Parameters
    // ------------------------------------------------------------------------
    localparam [3:0] OFF_SEL       = 4'h0;
    localparam [3:0] OFF_CTRL      = 4'h1;
    localparam [3:0] OFF_STAT      = 4'h2;
    localparam [3:0] OFF_INFO      = 4'h3;
    localparam [3:0] OFF_EXECCTRL  = 4'h4;
    localparam [3:0] OFF_SHIFTCTRL = 4'h5;
    localparam [3:0] OFF_PEEK_ADDR = 4'h6;
    localparam [3:0] OFF_PEEK_DATA = 4'h7;

    // Persona IDs
    localparam [2:0] P_UART_TX     = 3'd0;
    localparam [2:0] P_UART_RX     = 3'd1;
    localparam [2:0] P_SPI_M0      = 3'd2;
    localparam [2:0] P_I2C_MASTER  = 3'd3;
    localparam [2:0] P_I2C_TARGET  = 3'd4;
    localparam [2:0] P_JTAG_SHIFT  = 3'd5;
    localparam [2:0] P_MANCH_TX    = 3'd6;
    localparam [2:0] P_PWM_CLKGEN  = 3'd7;

    // PIO NOP instruction: MOV Y, Y (op=5, delay/side=0, op1=2, op2=2)
    localparam [15:0] PIO_NOP      = 16'hA042;

    // Loader FSM States
    localparam [1:0] ST_IDLE       = 2'd0;
    localparam [1:0] ST_LOAD       = 2'd1;
    localparam [1:0] ST_FINISH     = 2'd2;

    // ------------------------------------------------------------------------
    // APB Decode & Error Detection
    // ------------------------------------------------------------------------
    wire [3:0] off = paddr[3:0];
    wire       acc = psel & penable;
    wire       wr  = acc & pwrite;

    wire is_sel       = (off == OFF_SEL);
    wire is_ctrl      = (off == OFF_CTRL);
    wire is_stat      = (off == OFF_STAT);
    wire is_info      = (off == OFF_INFO);
    wire is_execctrl  = (off == OFF_EXECCTRL);
    wire is_shiftctrl = (off == OFF_SHIFTCTRL);
    wire is_peek_addr = (off == OFF_PEEK_ADDR);
    wire is_peek_data = (off == OFF_PEEK_DATA);

    wire known_off = is_sel | is_ctrl | is_stat | is_info |
                     is_execctrl | is_shiftctrl | is_peek_addr | is_peek_data;
    wire ro_reg    = is_info | is_execctrl | is_shiftctrl | is_peek_data;

    // ------------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------------
    reg  [1:0]         state;
    reg  [2:0]         persona_sel_q;
    reg                pad_nop_q;
    reg                done_q;
    reg                err_run_q;
    reg                abort_q;
    reg  [IMEM_AW-1:0] idx_q;
    reg  [5:0]         words_written_q;
    reg  [IMEM_AW-1:0] peek_addr_q;

    wire busy = (state != ST_IDLE);

    // Keep loader_active asserted across the final registered imem_wr_en cycle
    assign loader_active = (state == ST_LOAD) || imem_wr_en;

    // Control strobes
    wire do_start = wr && is_ctrl && pwdata[0];
    wire do_abort = wr && is_ctrl && pwdata[1];

    // Illegal APB access conditions
    wire sel_oob        = wr && is_sel && (pwdata >= NUM_PERSONAS);
    wire sel_while_busy = wr && is_sel && busy;
    wire start_blocked  = do_start && (busy || !load_mode);
    wire bad_access     = (~known_off) || (pwrite && ro_reg) ||
                          sel_oob || sel_while_busy || start_blocked;

    assign pready  = 1'b1;
    assign pslverr = acc & bad_access;

    // ------------------------------------------------------------------------
    // Persona Metadata Lookup (combinational)
    // ------------------------------------------------------------------------
    reg [5:0]  prog_len;
    reg [15:0] rec_execctrl;
    reg [15:0] rec_shiftctrl;

    always @(*) begin
        case (persona_sel_q)
            P_UART_TX: begin
                prog_len      = 6'd6;
                rec_execctrl  = 16'h00A0; // wrap_bot=0, wrap_top=5, side_en=0
                rec_shiftctrl = 16'h1008; // out_dir=1(LSB), pull_thr=8
            end
            P_UART_RX: begin
                prog_len      = 6'd10;
                rec_execctrl  = 16'h0120; // wrap_bot=0, wrap_top=9, side_en=0  (FIX F-PR-3)
                rec_shiftctrl = 16'h0084; // in_dir=1(LSB), push_thr=8
            end
            P_SPI_M0: begin
                prog_len      = 6'd2;
                rec_execctrl  = 16'h0020; // wrap_bot=0, wrap_top=1, side_count=1
                rec_shiftctrl = 16'h1083; // MSB-first, autopush=1, autopull=1, thr=8
            end
            P_I2C_MASTER: begin
                prog_len      = 6'd12;
                rec_execctrl  = 16'h0160; // wrap_bot=0, wrap_top=11, side_count=1(SCL)
                rec_shiftctrl = 16'h1010; // MSB-first, pull_thr=8, push_thr=1
            end
            P_I2C_TARGET: begin
                prog_len      = 6'd11;
                rec_execctrl  = 16'h0140; // wrap_bot=0, wrap_top=10, side_en=0
                rec_shiftctrl = 16'h1000; // MSB-first, pull_thr=8
            end
            P_JTAG_SHIFT: begin
                prog_len      = 6'd2;
                rec_execctrl  = 16'h0020; // wrap_bot=0, wrap_top=1, side_count=1(TCK)
                rec_shiftctrl = 16'h208F; // LSB-first, autopush=1, autopull=1
            end
            P_MANCH_TX: begin
                prog_len      = 6'd10;
                rec_execctrl  = 16'h0120; // wrap_bot=0, wrap_top=9, side_en=0
                rec_shiftctrl = 16'h2000; // 16-bit MSB-first, pull_thr=16
            end
            P_PWM_CLKGEN: begin
                prog_len      = 6'd8;
                rec_execctrl  = 16'h00E0; // wrap_bot=0, wrap_top=7, side_en=0
                rec_shiftctrl = 16'h2000; // 16-bit period word
            end
            default: begin
                prog_len      = 6'd1;
                rec_execctrl  = 16'h0000;
                rec_shiftctrl = 16'h0000;
            end
        endcase
    end

    // Last instruction index to write (31 if PAD_NOP=1, else prog_len-1)
    wire [IMEM_AW-1:0] last_idx = pad_nop_q ? (IMEM_DEPTH[IMEM_AW-1:0] - 5'd1)
                                            : (prog_len[IMEM_AW-1:0]   - 5'd1);

    // Shared ROM read address: loader takes priority while active, else APB peek
    wire [IMEM_AW-1:0] rom_addr = (state == ST_LOAD) ? idx_q : peek_addr_q;
    reg  [15:0]        rom_word;

    // ------------------------------------------------------------------------
    // Synthesizable Persona ROM (8 Personas x 32 Instructions x 16-bit)
    // All instructions assembled & verified against rtl/decoder.v & machine.v
    // ------------------------------------------------------------------------
    always @(*) begin
        rom_word = PIO_NOP; // Unused slots default to PIO NOP (MOV Y, Y)

        case (persona_sel_q)
            // ----------------------------------------------------------------
            // Persona 0: UART TX (8N1, 8 cycles/bit, LSB-first)
            // ----------------------------------------------------------------
            P_UART_TX: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h80A0; // PULL block        ; wait TX FIFO -> OSR
                    5'd1:    rom_word = 16'hE600; // SET pins, 0 [6]   ; start bit LOW (7+1=8 cyc)
                    5'd2:    rom_word = 16'hE027; // SET x, 7          ; 8 data bits counter
                    5'd3:    rom_word = 16'h6601; // OUT pins, 1 [6]   ; shift 1 data bit (7 cyc)
                    5'd4:    rom_word = 16'h0043; // JMP x--, 3        ; loop 8x (8 cyc/bit)
                    5'd5:    rom_word = 16'hE601; // SET pins, 1 [6]   ; stop bit HIGH (7+1=8 cyc)
                    default: rom_word = PIO_NOP;
                endcase
            end

            // ----------------------------------------------------------------
            // Persona 1: UART RX (8N1, 8 cycles/bit, LSB-first, framing check)
            // ----------------------------------------------------------------
            P_UART_RX: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h2020; // WAIT 0 pin, 0     ; wait start falling edge
                    5'd1:    rom_word = 16'hEA27; // SET x, 7 [10]     ; delay to mid-bit 0
                    5'd2:    rom_word = 16'h4001; // IN  pins, 1       ; sample 1 bit into ISR
                    5'd3:    rom_word = 16'h0642; // JMP x--, 2 [6]    ; loop 8x (8 cyc/bit)
                    5'd4:    rom_word = 16'h00C9; // JMP pin, 9        ; stop bit HIGH -> valid
                    5'd5:    rom_word = 16'hC000; // IRQ set, 0        ; stop bit LOW -> frame err
                    5'd6:    rom_word = 16'h20A0; // WAIT 1 pin, 0     ; wait for line idle HIGH
                    5'd7:    rom_word = 16'hA0C3; // MOV isr, null     ; FIX F-PR-3: drop the bad byte's bits
                    5'd8:    rom_word = 16'h0000; // JMP 0             ; discard bad frame
                    5'd9:    rom_word = 16'h8020; // PUSH block        ; push valid byte to RX
                    default: rom_word = PIO_NOP;
                endcase
            end

            // ----------------------------------------------------------------
            // Persona 2: SPI Master Mode 0 (CPOL=0, CPHA=0, side_count=1 SCLK)
            // ----------------------------------------------------------------
            P_SPI_M0: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h6101; // OUT pins, 1 side 0 [1] ; drive MOSI, SCLK=0
                    5'd1:    rom_word = 16'h5101; // IN  pins, 1 side 1 [1] ; sample MISO, SCLK=1
                    default: rom_word = PIO_NOP;
                endcase
            end

            // ----------------------------------------------------------------
            // Persona 3: I2C Master (Open-drain SDA/SCL, side_count=1 SCL)
            // ----------------------------------------------------------------
            P_I2C_MASTER: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h90A0; // PULL block  side 1     ; idle SCL=1, get byte
                    5'd1:    rom_word = 16'hF100; // SET pins, 0 side 1 [1] ; START: SDA=0, SCL=1
                    5'd2:    rom_word = 16'hE127; // SET x, 7    side 0 [1] ; SCL=0, 8-bit counter
                    5'd3:    rom_word = 16'h6101; // OUT pins, 1 side 0 [1] ; drive SDA bit, SCL=0
                    5'd4:    rom_word = 16'hB142; // NOP         side 1 [1] ; SCL=1 target samples
                    5'd5:    rom_word = 16'h0043; // JMP x--, 3  side 0     ; SCL=0, loop 8 bits
                    5'd6:    rom_word = 16'hE101; // SET pins, 1 side 0 [1] ; release SDA for ACK
                    5'd7:    rom_word = 16'h5101; // IN  pins, 1 side 1 [1] ; SCL=1, sample ACK
                    5'd8:    rom_word = 16'h8020; // PUSH block  side 0     ; push ACK to RX FIFO
                    5'd9:    rom_word = 16'hE100; // SET pins, 0 side 0 [1] ; prep STOP: SDA=0
                    5'd10:   rom_word = 16'hB142; // NOP         side 1 [1] ; SCL=1 while SDA=0
                    5'd11:   rom_word = 16'hF101; // SET pins, 1 side 1 [1] ; STOP: SDA=1, SCL=1
                    default: rom_word = PIO_NOP;
                endcase
            end

            // ----------------------------------------------------------------
            // Persona 4: I2C Target (Wake on Address Match IRQ0, ACK + TX)
            // ----------------------------------------------------------------
            P_I2C_TARGET: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h20C0; // WAIT 1 irq, 0     ; sleep until Addr Match IRQ0
                    5'd1:    rom_word = 16'hE000; // SET pins, 0       ; drive SDA LOW (ACK)
                    5'd2:    rom_word = 16'h20A1; // WAIT 1 pin, 1     ; wait master SCL HIGH
                    5'd3:    rom_word = 16'h2021; // WAIT 0 pin, 1     ; wait master SCL LOW
                    5'd4:    rom_word = 16'h80A0; // PULL block        ; get reply byte from TX
                    5'd5:    rom_word = 16'hE027; // SET x, 7          ; 8-bit counter
                    5'd6:    rom_word = 16'h6001; // OUT pins, 1       ; drive SDA bit, SCL=0
                    5'd7:    rom_word = 16'h20A1; // WAIT 1 pin, 1     ; wait master SCL HIGH
                    5'd8:    rom_word = 16'h2021; // WAIT 0 pin, 1     ; wait master SCL LOW
                    5'd9:    rom_word = 16'h0046; // JMP x--, 6        ; loop 8 bits
                    5'd10:   rom_word = 16'hE001; // SET pins, 1       ; release SDA
                    default: rom_word = PIO_NOP;
                endcase
            end

            // ----------------------------------------------------------------
            // Persona 5: JTAG Shift (TDI/TMS out, TDO in, side_count=1 TCK)
            // ----------------------------------------------------------------
            P_JTAG_SHIFT: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h6102; // OUT pins, 2 side 0 [1] ; drive TDI/TMS, TCK=0
                    5'd1:    rom_word = 16'h5101; // IN  pins, 1 side 1 [1] ; sample TDO, TCK=1
                    default: rom_word = PIO_NOP;
                endcase
            end

            // ----------------------------------------------------------------
            // Persona 6: Manchester TX (16-bit Bi-phase, balanced 5+5 cyc = 10 cyc/bit)
            // ----------------------------------------------------------------
            P_MANCH_TX: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h80A0; // PULL block        ; get 16-bit word -> OSR
                    5'd1:    rom_word = 16'hE02F; // SET x, 15         ; 16-bit counter
                    5'd2:    rom_word = 16'h6041; // OUT y, 1          ; pop next bit into Y
                    5'd3:    rom_word = 16'h0067; // JMP !y, 7         ; if bit==0 jump to 0->1
                    5'd4:    rom_word = 16'hE401; // SET pins, 1 [4]   ; bit 1: HIGH half (5 cyc)      FIX F-PR-1
                    5'd5:    rom_word = 16'hE000; // SET pins, 0       ; bit 1: LOW half (1+1+1+OUT+JMP = 5 cyc)
                    5'd6:    rom_word = 16'h0009; // JMP 9             ; jump to loop check
                    5'd7:    rom_word = 16'hE400; // SET pins, 0 [4]   ; bit 0: LOW half (5 cyc)       FIX F-PR-1
                    5'd8:    rom_word = 16'hE101; // SET pins, 1 [1]   ; bit 0: HIGH half (2+1+OUT+JMP = 5 cyc)
                    5'd9:    rom_word = 16'h0042; // JMP x--, 2        ; next bit
                    default: rom_word = PIO_NOP;
                endcase
            end

            // ----------------------------------------------------------------
            // Persona 7: PWM / Square-Wave Clock Generator (Bring-up / PROBE)
            // ----------------------------------------------------------------
            P_PWM_CLKGEN: begin
                case (rom_addr)
                    5'd0:    rom_word = 16'h8080; // PULL noblock      ; update period if TX ready
                    5'd1:    rom_word = 16'hA027; // MOV x, osr        ; store half-period in X
                    5'd2:    rom_word = 16'hA041; // MOV y, x          ; Y = X
                    5'd3:    rom_word = 16'hE201; // SET pins, 1 [2]   ; drive HIGH (+2 -> 50% duty, FIX F-PR-2)
                    5'd4:    rom_word = 16'h0084; // JMP y--, 4        ; HIGH total X+5 cycles
                    5'd5:    rom_word = 16'hA041; // MOV y, x          ; reload Y = X
                    5'd6:    rom_word = 16'hE000; // SET pins, 0       ; drive output LOW
                    5'd7:    rom_word = 16'h0087; // JMP y--, 7        ; LOW total X+5 cycles (incl. wrap)
                    default: rom_word = PIO_NOP;
                endcase
            end

            default: rom_word = PIO_NOP;
        endcase
    end

    // ------------------------------------------------------------------------
    // APB Read Mux
    // ------------------------------------------------------------------------
    always @(*) begin
        prdata = 16'h0000;
        case (off)
            OFF_SEL:       prdata = {13'd0, persona_sel_q};
            OFF_CTRL:      prdata = {13'd0, pad_nop_q, 2'b00};
            OFF_STAT:      prdata = {2'b00, words_written_q, 4'd0,
                                     abort_q, err_run_q, done_q, busy};
            OFF_INFO:      prdata = {2'b00, prog_len, NUM_PERSONAS[7:0]};
            OFF_EXECCTRL:  prdata = rec_execctrl;
            OFF_SHIFTCTRL: prdata = rec_shiftctrl;
            OFF_PEEK_ADDR: prdata = {11'd0, peek_addr_q};
            OFF_PEEK_DATA: prdata = rom_word;
            default:       prdata = 16'h0000;
        endcase
    end

    // ------------------------------------------------------------------------
    // Sequential Control & Loader FSM
    // ------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_IDLE;
            persona_sel_q   <= 3'd0;
            pad_nop_q       <= 1'b1;
            done_q          <= 1'b0;
            err_run_q       <= 1'b0;
            abort_q         <= 1'b0;
            idx_q           <= 5'd0;
            words_written_q <= 6'd0;
            peek_addr_q     <= 5'd0;
            imem_wr_en      <= 1'b0;
            imem_wr_addr    <= 5'd0;
            imem_wr_data    <= 16'h0000;
            load_done_pulse <= 1'b0;
        end else begin
            // Default single-cycle pulse de-assertions
            imem_wr_en      <= 1'b0;
            load_done_pulse <= 1'b0;

            // ---- APB Register Writes ---------------------------------------
            if (wr) begin
                if (is_sel && !busy && (pwdata < NUM_PERSONAS)) begin
                    persona_sel_q <= pwdata[2:0];
                end

                if (is_ctrl && !busy) begin
                    pad_nop_q <= pwdata[2];
                end

                if (is_stat) begin
                    if (pwdata[1]) done_q    <= 1'b0; // W1C
                    if (pwdata[2]) err_run_q <= 1'b0; // W1C
                    if (pwdata[3]) abort_q   <= 1'b0; // W1C
                end

                if (is_peek_addr) begin
                    peek_addr_q <= pwdata[IMEM_AW-1:0];
                end
            end

            // ---- Loader FSM ------------------------------------------------
            case (state)
                ST_IDLE: begin
                    if (do_start) begin
                        if (load_mode) begin
                            state           <= ST_LOAD;
                            idx_q           <= 5'd0;
                            words_written_q <= 6'd0;
                            done_q          <= 1'b0;
                            err_run_q       <= 1'b0;
                            abort_q         <= 1'b0;
                        end else begin
                            // Reject start while SM0 is in run mode
                            err_run_q       <= 1'b1;
                            done_q          <= 1'b0;
                        end
                    end
                end

                ST_LOAD: begin
                    if (!load_mode) begin
                        // Safe abort if host drops load_mode mid-transfer
                        state     <= ST_IDLE;
                        err_run_q <= 1'b1;
                    end else if (do_abort) begin
                        state     <= ST_IDLE;
                        abort_q   <= 1'b1;
                    end else begin
                        imem_wr_en      <= 1'b1;
                        imem_wr_addr    <= idx_q;
                        imem_wr_data    <= rom_word;
                        words_written_q <= words_written_q + 6'd1;

                        if (idx_q == last_idx) begin
                            state <= ST_FINISH;
                        end else begin
                            idx_q <= idx_q + 5'd1;
                        end
                    end
                end

                ST_FINISH: begin
                    // Last word is captured by imem on this rising clock edge
                    if (!load_mode) begin
                        err_run_q <= 1'b1;
                    end else begin
                        done_q          <= 1'b1;
                        load_done_pulse <= 1'b1;
                    end
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

`ifdef FORMAL
    // ---------------- Formal properties (L1: Prove) - SymbiYosys / yosys-smtbmc -------------
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);
    always @(*) begin
        if (rst_n) begin
            assert(state != 2'd3);                                  // no illegal FSM state
            if (imem_wr_en) assert(loader_active);                  // writes only while owning IMEM
            assert(words_written_q <= 6'd32);                       // never more than 32 words
            if (state == ST_LOAD) assert(idx_q <= last_idx || !pad_nop_q);
            if (!acc) assert(!pslverr);                             // errors only in ACCESS phase
            assert(pready);
            if (busy) assert(!(done_q && state == ST_LOAD));
        end
    end
    always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n)) begin
        if (imem_wr_en) assert($past(load_mode));                   // never writes IMEM in run mode
        if (imem_wr_en && $past(imem_wr_en)) assert(imem_wr_addr == $past(imem_wr_addr) + 5'd1); // in order
        if ($past(busy) && $past(wr && is_sel)) assert(persona_sel_q == $past(persona_sel_q));   // SEL locked
    end
`endif
endmodule
`default_nettype wire
