// ============================================================================
// File        : 04_colony_unit.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : Complete 7-Cell Colony Unit (1 Colony per Subsystem).
//               Contains: LE, SR, SC, HM, PF, BG, EN cells, per-colony ICG
//               clock gating, 4-wire time-slotted Pheromone Bus (N0..N3), and
//               local SR/Kill OR-reduction trees.
// ============================================================================

`include "01_guardrail_params.vh"

module colony_unit #(
    parameter [4:0] COLONY_ID = 5'd0
)(
    input  wire        clk_sys,
    input  wire        rst_n,
    input  wire        colony_en_i,      // From SPI colony enable mask
    input  wire        scan_test_en_i,
    input  wire [1:0]  bus_slot_i,       // 2-bit global slot N0..N3
    input  wire [15:0] sensor_val_i,     // Subsystem sensor input (Q8.8)
    input  wire [15:0] target_val_i,     // Target setpoint (Q8.8)
    input  wire [15:0] safe_min_i,       // TMR ROM min bound
    input  wire [15:0] safe_max_i,       // TMR ROM max bound
    input  wire [15:0] drift_thresh_i,
    input  wire [15:0] kill_thresh_i,
    input  wire        mesh_alert_in_i,  // Neighbor colony alert bit
    output wire [3:0]  pheromone_bus_o,  // 4-wire time-slotted bus [N3:N0]
    output wire [15:0] control_trim_o,   // Aggregated deterministic trim
    output wire [7:0]  colony_sc_o,      // Max surprise counter in colony
    output wire [4:0]  colony_vn_o,      // Dominant Von Neumann state
    output wire        sr_alert_o,       // Instant local SR alert
    output wire        hw_kill_o,        // Unconditional subsystem kill
    output wire        colony_dirty_o    // Bit for 32-bit dirty_bitmap
);
    // ------------------------------------------------------------------------
    // Per-Colony Clock Gating (saves >90% dynamic power when subsystem idle)
    // ------------------------------------------------------------------------
    wire clk_colony;
    wire active_wake = colony_en_i || mesh_alert_in_i;

    guardrail_icg u_colony_icg (
        .clk_in(clk_sys),
        .enable_i(active_wake),
        .scan_test_en(scan_test_en_i),
        .clk_out(clk_colony)
    );

    // Decay strobe fires during Bus Slot N3
    wire decay_tick = (bus_slot_i == `BUS_SLOT_N3);

    // ------------------------------------------------------------------------
    // Instantiate 7 Complete Specialized Cells: LE, SR, SC, HM, PF, BG, EN
    // ------------------------------------------------------------------------
    wire [15:0] hot_state [0:6];
    wire [15:0] delta_f   [0:6];
    wire [15:0] pwm_trim  [0:6];
    wire [6:0]  cell_sr;
    wire [6:0]  cell_kill;
    wire [6:0]  cell_dirty;

    // Cross-cell local mesh alerts inside the colony
    wire sr_chain_to_bg = cell_sr[`CELL_SR];
    wire bg_chain_to_en = cell_sr[`CELL_BG] | sr_chain_to_bg;

    cell_fep #(.CELL_ROLE(`CELL_LE)) u_cell_le (
        .clk(clk_colony), .rst_n(rst_n), .cell_en_i(colony_en_i),
        .sensor_val_i(sensor_val_i), .target_val_i(target_val_i),
        .safe_min_i(safe_min_i), .safe_max_i(safe_max_i),
        .drift_thresh_i(drift_thresh_i), .kill_thresh_i(kill_thresh_i),
        .neighbor_alert_i(mesh_alert_in_i), .decay_tick_i(decay_tick),
        .hot_state_o(hot_state[0]), .delta_f_o(delta_f[0]),
        .pwm_trim_o(pwm_trim[0]), .sr_bypass_o(cell_sr[0]),
        .hw_kill_o(cell_kill[0]), .dirty_flag_o(cell_dirty[0])
    );

    cell_fep #(.CELL_ROLE(`CELL_SR)) u_cell_sr (
        .clk(clk_colony), .rst_n(rst_n), .cell_en_i(colony_en_i),
        .sensor_val_i(sensor_val_i), .target_val_i(target_val_i),
        .safe_min_i(safe_min_i), .safe_max_i(safe_max_i),
        .drift_thresh_i(drift_thresh_i), .kill_thresh_i(kill_thresh_i),
        .neighbor_alert_i(mesh_alert_in_i), .decay_tick_i(decay_tick),
        .hot_state_o(hot_state[1]), .delta_f_o(delta_f[1]),
        .pwm_trim_o(pwm_trim[1]), .sr_bypass_o(cell_sr[1]),
        .hw_kill_o(cell_kill[1]), .dirty_flag_o(cell_dirty[1])
    );

    cell_fep #(.CELL_ROLE(`CELL_SC)) u_cell_sc (
        .clk(clk_colony), .rst_n(rst_n), .cell_en_i(colony_en_i),
        .sensor_val_i(sensor_val_i), .target_val_i(target_val_i),
        .safe_min_i(safe_min_i), .safe_max_i(safe_max_i),
        .drift_thresh_i(drift_thresh_i), .kill_thresh_i(kill_thresh_i),
        .neighbor_alert_i(sr_chain_to_bg), .decay_tick_i(decay_tick),
        .hot_state_o(hot_state[2]), .delta_f_o(delta_f[2]),
        .pwm_trim_o(pwm_trim[2]), .sr_bypass_o(cell_sr[2]),
        .hw_kill_o(cell_kill[2]), .dirty_flag_o(cell_dirty[2])
    );

    cell_fep #(.CELL_ROLE(`CELL_HM)) u_cell_hm (
        .clk(clk_colony), .rst_n(rst_n), .cell_en_i(colony_en_i),
        .sensor_val_i(sensor_val_i), .target_val_i(target_val_i),
        .safe_min_i(safe_min_i), .safe_max_i(safe_max_i),
        .drift_thresh_i(drift_thresh_i), .kill_thresh_i(kill_thresh_i),
        .neighbor_alert_i(mesh_alert_in_i), .decay_tick_i(decay_tick),
        .hot_state_o(hot_state[3]), .delta_f_o(delta_f[3]),
        .pwm_trim_o(pwm_trim[3]), .sr_bypass_o(cell_sr[3]),
        .hw_kill_o(cell_kill[3]), .dirty_flag_o(cell_dirty[3])
    );

    cell_fep #(.CELL_ROLE(`CELL_PF)) u_cell_pf (
        .clk(clk_colony), .rst_n(rst_n), .cell_en_i(colony_en_i),
        .sensor_val_i(sensor_val_i), .target_val_i(target_val_i),
        .safe_min_i(safe_min_i), .safe_max_i(safe_max_i),
        .drift_thresh_i(drift_thresh_i), .kill_thresh_i(kill_thresh_i),
        .neighbor_alert_i(sr_chain_to_bg), .decay_tick_i(decay_tick),
        .hot_state_o(hot_state[4]), .delta_f_o(delta_f[4]),
        .pwm_trim_o(pwm_trim[4]), .sr_bypass_o(cell_sr[4]),
        .hw_kill_o(cell_kill[4]), .dirty_flag_o(cell_dirty[4])
    );

    cell_fep #(.CELL_ROLE(`CELL_BG)) u_cell_bg (
        .clk(clk_colony), .rst_n(rst_n), .cell_en_i(colony_en_i),
        .sensor_val_i(sensor_val_i), .target_val_i(target_val_i),
        .safe_min_i(safe_min_i), .safe_max_i(safe_max_i),
        .drift_thresh_i(drift_thresh_i), .kill_thresh_i(kill_thresh_i),
        .neighbor_alert_i(sr_chain_to_bg), .decay_tick_i(decay_tick),
        .hot_state_o(hot_state[5]), .delta_f_o(delta_f[5]),
        .pwm_trim_o(pwm_trim[5]), .sr_bypass_o(cell_sr[5]),
        .hw_kill_o(cell_kill[5]), .dirty_flag_o(cell_dirty[5])
    );

    cell_fep #(.CELL_ROLE(`CELL_EN)) u_cell_en (
        .clk(clk_colony), .rst_n(rst_n), .cell_en_i(colony_en_i),
        .sensor_val_i(sensor_val_i), .target_val_i(target_val_i),
        .safe_min_i(safe_min_i), .safe_max_i(safe_max_i),
        .drift_thresh_i(drift_thresh_i), .kill_thresh_i(kill_thresh_i),
        .neighbor_alert_i(bg_chain_to_en), .decay_tick_i(decay_tick),
        .hot_state_o(hot_state[6]), .delta_f_o(delta_f[6]),
        .pwm_trim_o(pwm_trim[6]), .sr_bypass_o(cell_sr[6]),
        .hw_kill_o(cell_kill[6]), .dirty_flag_o(cell_dirty[6])
    );

    // ------------------------------------------------------------------------
    // Colony Reductions & 4-Wire Time-Slotted Pheromone Bus
    // N0: SR Alert | N1: Delta-F Active | N2: Control Trim | N3: EN Decay Sync
    // ------------------------------------------------------------------------
    assign sr_alert_o     = |cell_sr;
    assign hw_kill_o      = |cell_kill;
    assign colony_dirty_o = |cell_dirty;
    assign colony_sc_o    = hot_state[`CELL_SC][15:8];
    assign colony_vn_o    = (|cell_kill) ? `VN_HARDWARE_KILL :
                            (|cell_sr)   ? `VN_INTERSECT_CRIT :
                                           hot_state[`CELL_LE][7:3];
    assign control_trim_o = hw_kill_o ? 16'h0000 : pwm_trim[`CELL_LE];

    wire n0_wire = sr_alert_o;
    wire n1_wire = (delta_f[`CELL_LE] >= drift_thresh_i);
    wire n2_wire = (pwm_trim[`CELL_LE] != 16'h0000);
    wire n3_wire = decay_tick && (colony_sc_o != 8'h00);

    // Time-slotted serialized view + direct combinational lanes
    reg [3:0] bus_mux;
    always @(*) begin
        case (bus_slot_i)
            `BUS_SLOT_N0: bus_mux = {3'b000, n0_wire};
            `BUS_SLOT_N1: bus_mux = {2'b00,  n1_wire, n0_wire};
            `BUS_SLOT_N2: bus_mux = {1'b0,   n2_wire, n1_wire, n0_wire};
            `BUS_SLOT_N3: bus_mux = {n3_wire, n2_wire, n1_wire, n0_wire};
            default:      bus_mux = 4'b0000;
        endcase
    end

    assign pheromone_bus_o = bus_mux;
endmodule
