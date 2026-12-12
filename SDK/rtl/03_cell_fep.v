// ============================================================================
// File        : 03_cell_fep.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : Single Free-Energy Principle (FEP) Cell.
//               - 16-bit (2-byte) hot state register:
//                 [15:8] = 8-bit Surprise Counter (SC) with >> 1 decay
//                 [7:3]  = 5-bit Von Neumann state (32 states)
//                 [2:0]  = 3-bit Cell Role ID (LE, SR, SC, HM, PF, BG, EN)
//               - 1-cycle combinational Delta-F error & zero-overshoot clamp.
//               - Instant SR safety bypass wire (0-cycle propagation).
// ============================================================================

`include "01_guardrail_params.vh"

module cell_fep #(
    parameter [2:0] CELL_ROLE = `CELL_LE
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cell_en_i,
    input  wire [15:0] sensor_val_i,     // Current physical reading (Q8.8)
    input  wire [15:0] target_val_i,     // Desired nominal setpoint (Q8.8)
    input  wire [15:0] safe_min_i,       // Lower safety boundary (Q8.8)
    input  wire [15:0] safe_max_i,       // Upper safety boundary (Q8.8)
    input  wire [15:0] drift_thresh_i,   // Programmable drift threshold
    input  wire [15:0] kill_thresh_i,    // Programmable hardware kill limit
    input  wire        neighbor_alert_i, // Mesh alert from adjacent cell
    input  wire        decay_tick_i,     // N3 bus slot >> 1 evaporation strobe
    output reg  [15:0] hot_state_o,      // 2-byte hot state flip-flop
    output wire [15:0] delta_f_o,        // Instant Free-Energy gradient |e|
    output reg  [15:0] pwm_trim_o,       // Deterministic control correction
    output wire        sr_bypass_o,      // Combinational instant SR alert
    output wire        hw_kill_o,        // Unconditional safety kill
    output wire        dirty_flag_o      // High when state changed -> DMA log
);
    // Hot state bit-fields (exact 16-bit layout)
    wire [7:0] sc_val   = hot_state_o[15:8];
    wire [4:0] vn_state = hot_state_o[7:3];

    // Combinational Free-Energy Delta-F (absolute prediction error)
    wire        sign_err;
    wire [15:0] signed_diff;
    wire [15:0] abs_err;
    wire        bound_violation;
    wire        shock_detected;
    wire        kill_detected;

    assign signed_diff = target_val_i - sensor_val_i;
    assign sign_err    = (sensor_val_i > target_val_i);
    assign abs_err     = sign_err ? (sensor_val_i - target_val_i)
                                  : (target_val_i - sensor_val_i);
    assign delta_f_o   = abs_err;

    // Instant boundary & shock comparators (zero memory fetch)
    assign bound_violation = (sensor_val_i < safe_min_i) ||
                             (sensor_val_i > safe_max_i);
    assign shock_detected  = (abs_err >= `FEP_SHOCK_THRESH);
    assign kill_detected   = (abs_err >= kill_thresh_i) ||
                             (bound_violation && (CELL_ROLE == `CELL_BG));

    // Combinational instant SR bypass (never waits for clock edge)
    assign sr_bypass_o = cell_en_i && (
                            ((CELL_ROLE == `CELL_SR) && (shock_detected || bound_violation)) ||
                            ((CELL_ROLE == `CELL_BG) && bound_violation) ||
                            neighbor_alert_i
                         );

    assign hw_kill_o   = cell_en_i && kill_detected;

    // Next-state computation
    reg [7:0]  next_sc;
    reg [4:0]  next_vn;
    reg [15:0] next_trim;

    always @(*) begin
        next_sc   = sc_val;
        next_vn   = vn_state;
        next_trim = 16'h0000;

        if (!cell_en_i) begin
            next_vn = `VN_IDLE_GATED;
        end else begin
            // 1. Surprise Counter (SC): spike to 255 on shock, else >> 1 decay
            if (shock_detected || bound_violation) begin
                next_sc = `SC_MAX_SURPRISE;
            end else if (abs_err >= drift_thresh_i) begin
                // Saturating bump on sustained drift
                next_sc = (sc_val > 8'hC0) ? 8'hFF : (sc_val + 8'd64);
            end else if (decay_tick_i) begin
                // Deterministic digital evaporation (replaces analog capacitor)
                next_sc = sc_val >> 1;
            end

            // 2. Von Neumann 32-state deterministic transition
            if (kill_detected) begin
                next_vn = `VN_HARDWARE_KILL;
            end else if (shock_detected && bound_violation) begin
                next_vn = `VN_INTERSECT_CRIT;
            end else if (neighbor_alert_i) begin
                next_vn = `VN_INTERSECT_WARN;
            end else if (shock_detected) begin
                next_vn = `VN_SPIKE_ABSORB;
            end else if (abs_err >= drift_thresh_i) begin
                next_vn = `VN_DRIFT_WATCH;
            end else if (sc_val > 8'd16) begin
                next_vn = `VN_DECAY_COOLING;
            end else if (abs_err <= `FEP_DEADBAND_Q88) begin
                next_vn = `VN_TRACK_NOMINAL;
            end else begin
                next_vn = `VN_TRACK_FINE;
            end

            // 3. Zero-overshoot proportional-damped fixed-point trim
            // Shift-based gain (no multiplier needed, 0% overshoot)
            if (abs_err <= `FEP_DEADBAND_Q88) begin
                next_trim = 16'h0000;
            end else if (sign_err) begin
                // Sensor above target -> reduce drive (negative trim)
                next_trim = -(abs_err >> 1) - (abs_err >> 3);
            end else begin
                // Sensor below target -> boost drive (positive trim)
                next_trim = (abs_err >> 1) + (abs_err >> 3);
            end
        end
    end

    // Dirty flag asserted whenever surprise or state shifts significantly
    reg [7:0] prev_sc;
    reg [4:0] prev_vn;
    assign dirty_flag_o = (sc_val != prev_sc) || (vn_state != prev_vn);

    // Synchronous 1-cycle state update
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hot_state_o <= {8'h00, `VN_UNEXCITED, CELL_ROLE};
            pwm_trim_o  <= 16'h0000;
            prev_sc     <= 8'h00;
            prev_vn     <= `VN_UNEXCITED;
        end else begin
            hot_state_o <= {next_sc, next_vn, CELL_ROLE};
            pwm_trim_o  <= next_trim;
            prev_sc     <= sc_val;
            prev_vn     <= vn_state;
        end
    end
endmodule
