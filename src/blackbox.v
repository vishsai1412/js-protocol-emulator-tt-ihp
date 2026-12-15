// -----------------------------------------------------------------------------
// BLACKBOX: crash-snapshot block (flight recorder)
//
// FSM:  IDLE --(error)--> FREEZE --(host re-arm)--> ARM --(1 cycle)--> IDLE
//   IDLE   : waiting for an error. Snapshot is captured on the IDLE->FREEZE edge.
//   FREEZE : snapshot held, SCOPE locked. Further errors only set missed_err.
//   ARM    : cleanup (clear_err held, snapshot_valid/missed_err cleared). Stays here
//            until arm_done is high, so slow cleanup (ERR_FLAGS dropping, host finishing
//            a SCOPE read) can finish before the next capture. Tie arm_done to 1'b1 for
//            a one-cycle ARM.
//
// APB3 slave, 16-bit data. Offsets are word addresses inside the block's
// 32-word aperture (PADDR[4:0]); PSEL must be decoded outside (block = PADDR[9:5]).
//
//   0x00 CTRL    RW  [0] enable (resets to 1)
//                    [1] rearm          write 1 = 1-cycle pulse (only acts in FREEZE)
//                    [2] force_trigger  write 1 = 1-cycle pulse (test without a real error)
//                    rearm/force_trigger always read as 0
//   0x01 STATUS  RO  [1:0] state (0 IDLE, 1 FREEZE, 2 ARM), [2] snapshot_valid, [3] missed_err
//   0x02 SNAP_SM     RO  SM debug bundle at trigger
//   0x03 SNAP_ERR    RO  ERR vector at trigger
//   0x04 SNAP_WPTR   RO  SCOPE write pointer at trigger
//   0x05 SNAP_FIFO   RO  FIFO status at trigger
//   0x06 SNAP_PH     RO  protocol helper state at trigger
//   0x07 SNAP_CR     RO  clock recovery status at trigger
//
// Writes to RO/unmapped offsets and reads of unmapped offsets give PSLVERR.
//
// Integration requirements:
//   * ERR_FLAGS must clear its sticky flags synchronously on clear_err.
//   * arm_done must go high only after ERR_FLAG is low and any pending SCOPE read is done.
//   * SCOPE must stop writing and hold wr_ptr while scope_lock is high.
//   * All snapshot widths must be <= 16 (APB data width).
// -----------------------------------------------------------------------------
module blackbox #(
    parameter SM_W       = 16,
    parameter ERR_W      = 16,
    parameter FIFO_W     = 16,
    parameter P_HELPER_W = 16,
    parameter CLK_REC_W  = 16,
    parameter WPTR_W     = 16
)(
    input  wire                  clk,
    input  wire                  rst_n,          // active low, synchronous
    input  wire                  arm_done,       // cleanup finished: ARM -> IDLE

    // ---- capture inputs ----
    input  wire                  ERR_FLAG,       // bb_trig_o from ERR_FLAGS
    input  wire [ERR_W-1:0]      err_vec,        // bb_err_vec_o
    input  wire [SM_W-1:0]       sm_dbg,
    input  wire [WPTR_W-1:0]     scope_wptr,
    input  wire [FIFO_W-1:0]     fifo_status,
    input  wire [P_HELPER_W-1:0] ph_state,
    input  wire [CLK_REC_W-1:0]  cr_status,

    // ---- control outputs ----
    output wire [1:0]            state_o,
    output wire                  scope_lock,     // to SCOPE: freeze buffer + wr_ptr
    output wire                  clear_err,      // to ERR_FLAGS: clear sticky flags
    output reg                   snapshot_valid,
    output reg                   missed_err,

    // ---- APB3 slave ----
    input  wire                  PSEL,
    input  wire                  PENABLE,
    input  wire                  PWRITE,
    input  wire [4:0]            PADDR,          // word offset within the aperture
    input  wire [15:0]           PWDATA,
    output reg  [15:0]           PRDATA,
    output wire                  PREADY,
    output wire                  PSLVERR
);

    // ------------------------------------------------------------------
    // Declarations (all before first use)
    // ------------------------------------------------------------------
    localparam [1:0] IDLE   = 2'b00,
                     FREEZE = 2'b01,
                     ARM    = 2'b10;

    localparam [4:0] A_CTRL     = 5'h00,
                     A_STATUS   = 5'h01,
                     A_SM       = 5'h02,
                     A_ERR      = 5'h03,
                     A_WPTR     = 5'h04,
                     A_FIFO     = 5'h05,
                     A_PH       = 5'h06,
                     A_CR       = 5'h07;

    reg [1:0] current_state;
    reg [1:0] next_state;

    reg  host_en;          // CTRL[0]
    reg  rearm_pulse;      // CTRL[1] (self-clearing)
    reg  force_pulse;      // CTRL[2] (self-clearing)

    reg [SM_W-1:0]       snapshot_sm;
    reg [ERR_W-1:0]      snapshot_err;
    reg [WPTR_W-1:0]     snapshot_scope_wr;
    reg [FIFO_W-1:0]     snapshot_fifo;
    reg [P_HELPER_W-1:0] snapshot_protocol_helper;
    reg [CLK_REC_W-1:0]  snapshot_clock_recovery;

    // ------------------------------------------------------------------
    // Trigger: enabled, in IDLE, and a real error or a forced one
    // ------------------------------------------------------------------
    wire trigger = host_en && (current_state == IDLE) && (ERR_FLAG || force_pulse);

    // A new error = an ERR bit set now that was not set in the snapshot.
    // (ERR flags are sticky, so ERR_FLAG alone stays high after the trigger.)
    wire new_err = |(err_vec & ~snapshot_err);

    // ------------------------------------------------------------------
    // FSM
    // ------------------------------------------------------------------
    always @(posedge clk) begin : STATE_MEMORY
        if (!rst_n) current_state <= IDLE;
        else        current_state <= next_state;
    end

    always @(*) begin : NEXT_STATE_LOGIC
        next_state = current_state;
        case (current_state)
            IDLE:    if (trigger)     next_state = FREEZE;
            FREEZE:  if (rearm_pulse) next_state = ARM;
            ARM:     if (arm_done)    next_state = IDLE;  // wait for cleanup to finish
            default:                  next_state = IDLE;
        endcase
    end

    assign state_o    = current_state;
    assign clear_err  = (current_state == ARM);
    // locks on the trigger edge itself and stays locked until back in IDLE
    assign scope_lock = trigger || (current_state != IDLE);

    // ------------------------------------------------------------------
    // Snapshot capture: same clock edge as IDLE -> FREEZE
    // ------------------------------------------------------------------
    always @(posedge clk) begin : SNAPSHOT
        if (!rst_n) begin
            snapshot_valid           <= 1'b0;
            missed_err               <= 1'b0;
            snapshot_sm              <= {SM_W{1'b0}};
            snapshot_err             <= {ERR_W{1'b0}};
            snapshot_scope_wr        <= {WPTR_W{1'b0}};
            snapshot_fifo            <= {FIFO_W{1'b0}};
            snapshot_protocol_helper <= {P_HELPER_W{1'b0}};
            snapshot_clock_recovery  <= {CLK_REC_W{1'b0}};
        end else if (trigger) begin
            snapshot_sm              <= sm_dbg;
            snapshot_err             <= err_vec;
            snapshot_scope_wr        <= scope_wptr;
            snapshot_fifo            <= fifo_status;
            snapshot_protocol_helper <= ph_state;
            snapshot_clock_recovery  <= cr_status;
            snapshot_valid           <= 1'b1;
        end else if ((current_state == FREEZE) && new_err) begin
            missed_err               <= 1'b1;
        end else if (current_state == ARM) begin
            missed_err               <= 1'b0;
            snapshot_valid           <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // APB3 slave (zero wait state)
    // ------------------------------------------------------------------
    assign PREADY = 1'b1;

    wire apb_access = PSEL && PENABLE;
    wire apb_wr     = apb_access &&  PWRITE;
    wire apb_rd     = apb_access && !PWRITE;

    // CTRL is the only writable register
    wire wr_ctrl = apb_wr && (PADDR == A_CTRL);

    always @(posedge clk) begin : CTRL_REG
        if (!rst_n) begin
            host_en     <= 1'b1;      // BLACKBOX is on out of reset
            rearm_pulse <= 1'b0;
            force_pulse <= 1'b0;
        end else begin
            rearm_pulse <= wr_ctrl & PWDATA[1];   // 1-cycle pulses
            force_pulse <= wr_ctrl & PWDATA[2];
            if (wr_ctrl) host_en <= PWDATA[0];
        end
    end

    // read mux
    reg rd_valid;
    always @(*) begin : READ_MUX
        PRDATA   = 16'h0000;
        rd_valid = 1'b1;
        case (PADDR)
            A_CTRL:   PRDATA = {15'b0, host_en};
            A_STATUS: PRDATA = {12'b0, missed_err, snapshot_valid, current_state};
            A_SM:     PRDATA = {{(16 - SM_W){1'b0}},       snapshot_sm};
            A_ERR:    PRDATA = {{(16 - ERR_W){1'b0}},      snapshot_err};
            A_WPTR:   PRDATA = {{(16 - WPTR_W){1'b0}},     snapshot_scope_wr};
            A_FIFO:   PRDATA = {{(16 - FIFO_W){1'b0}},     snapshot_fifo};
            A_PH:     PRDATA = {{(16 - P_HELPER_W){1'b0}}, snapshot_protocol_helper};
            A_CR:     PRDATA = {{(16 - CLK_REC_W){1'b0}},  snapshot_clock_recovery};
            default:  rd_valid = 1'b0;
        endcase
    end

    assign PSLVERR = (apb_wr && (PADDR != A_CTRL)) ||
                     (apb_rd && !rd_valid);

endmodule
