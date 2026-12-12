// ============================================================================
// File        : 05_colony_array_32.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : 32-Colony Array (224 Cells Total) with Bit-Serial 2D Mesh
//               interconnection, Global 32-bit Dirty-Bitmap Register, and
//               Hardware Kill / Watchdog Bypass reduction tree.
// ============================================================================

`include "01_guardrail_params.vh"

module colony_array_32 (
    input  wire        clk_sys,
    input  wire        rst_n,
    input  wire [31:0] colony_en_mask_i,
    input  wire        scan_test_en_i,
    input  wire [4:0]  active_sensor_id_i, // Time-multiplexed sensor channel
    input  wire [15:0] sensor_val_i,
    input  wire [15:0] target_val_i,
    input  wire [15:0] safe_min_i,
    input  wire [15:0] safe_max_i,
    input  wire [15:0] drift_thresh_i,
    input  wire [15:0] kill_thresh_i,
    input  wire        dirty_clear_pulse_i, // Cleared after DMA Black-Box read
    output reg  [1:0]  bus_slot_o,          // N0..N3 global slot counter
    output wire [31:0] sr_alert_vec_o,      // Direct SR alert per colony
    output wire [31:0] hw_kill_vec_o,       // Direct Kill alert per colony
    output wire        global_sr_alert_o,   // Wired-OR global SR alert
    output wire        global_hw_kill_o,    // Wired-OR global Hardware Kill
    output reg  [31:0] dirty_bitmap_o,      // Exact 32-bit dirty-bitmap reg
    output wire [15:0] selected_trim_o,     // Active colony PWM/DShot trim
    output wire [7:0]  selected_sc_o,       // Active colony Surprise Counter
    output wire [4:0]  selected_vn_o,       // Active colony Von Neumann state
    output wire [3:0]  global_pheromone_o   // OR-merged 4-wire Pheromone Bus
);
    // Global 4-slot Pheromone Bus scheduler (N0 -> N1 -> N2 -> N3)
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            bus_slot_o <= `BUS_SLOT_N0;
        end else begin
            bus_slot_o <= bus_slot_o + 2'd1;
        end
    end

    // Latched sensor bank per colony (fed by I3C/SPI TDM scanner)
    reg [15:0] colony_sensor_reg [0:31];
    integer s_idx;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            for (s_idx = 0; s_idx < 32; s_idx = s_idx + 1) begin
                colony_sensor_reg[s_idx] <= 16'h6400; // Nominal 100.0 at reset
            end
        end else begin
            colony_sensor_reg[active_sensor_id_i] <= sensor_val_i;
        end
    end

    // ------------------------------------------------------------------------
    // Bit-Serial 2D Mesh (8x4 Grid) + 32 Colonies via Verilog generate
    // ------------------------------------------------------------------------
    wire [3:0]  col_bus   [0:31];
    wire [15:0] col_trim  [0:31];
    wire [7:0]  col_sc    [0:31];
    wire [4:0]  col_vn    [0:31];
    wire [31:0] col_dirty_pulse;

    // Registered 2D mesh state to break combinational SR feedback loop
    reg [31:0] sr_mesh_q;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sr_mesh_q <= 32'h0000_0000;
        end else begin
            sr_mesh_q <= sr_alert_vec_o;
        end
    end

    genvar c;
    generate
        for (c = 0; c < 32; c = c + 1) begin : gen_colonies
            // 2D Mesh neighbor indices on 8x4 topology (East/West/North/South)
            localparam integer EAST  = ((c % 8) == 7) ? (c - 7) : (c + 1);
            localparam integer WEST  = ((c % 8) == 0) ? (c + 7) : (c - 1);
            localparam integer SOUTH = (c >= 24) ? (c - 24) : (c + 8);
            localparam integer NORTH = (c < 8)   ? (c + 24) : (c - 8);
            localparam [4:0] CID   = c;

            // Bit-serial 1-bit mesh alert from 4 Manhattan neighbors
            wire mesh_neighbor_alert = sr_mesh_q[EAST]  |
                                       sr_mesh_q[WEST]  |
                                       sr_mesh_q[NORTH] |
                                       sr_mesh_q[SOUTH];

            colony_unit #(
                .COLONY_ID(CID)
            ) u_colony (
                .clk_sys(clk_sys),
                .rst_n(rst_n),
                .colony_en_i(colony_en_mask_i[c]),
                .scan_test_en_i(scan_test_en_i),
                .bus_slot_i(bus_slot_o),
                .sensor_val_i(colony_sensor_reg[c]),
                .target_val_i(target_val_i),
                .safe_min_i(safe_min_i),
                .safe_max_i(safe_max_i),
                .drift_thresh_i(drift_thresh_i),
                .kill_thresh_i(kill_thresh_i),
                .mesh_alert_in_i(mesh_neighbor_alert),
                .pheromone_bus_o(col_bus[c]),
                .control_trim_o(col_trim[c]),
                .colony_sc_o(col_sc[c]),
                .colony_vn_o(col_vn[c]),
                .sr_alert_o(sr_alert_vec_o[c]),
                .hw_kill_o(hw_kill_vec_o[c]),
                .colony_dirty_o(col_dirty_pulse[c])
            );
        end
    endgenerate

    // Global Hardware Kill & SR Reflex OR-tree
    assign global_sr_alert_o = |sr_alert_vec_o;
    assign global_hw_kill_o  = |hw_kill_vec_o;

    // Active colony telemetry mux
    assign selected_trim_o = col_trim[active_sensor_id_i];
    assign selected_sc_o   = col_sc[active_sensor_id_i];
    assign selected_vn_o   = col_vn[active_sensor_id_i];

    // Global 4-wire Pheromone Bus reduction
    reg [3:0] bus_or;
    integer b_idx;
    always @(*) begin
        bus_or = 4'b0000;
        for (b_idx = 0; b_idx < 32; b_idx = b_idx + 1) begin
            bus_or = bus_or | col_bus[b_idx];
        end
    end
    assign global_pheromone_o = bus_or;

    // Sticky 32-bit Dirty-Bitmap Register (latch until DMA flushes to FRAM)
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            dirty_bitmap_o <= 32'h0000_0000;
        end else if (dirty_clear_pulse_i) begin
            dirty_bitmap_o <= col_dirty_pulse;
        end else begin
            dirty_bitmap_o <= dirty_bitmap_o | col_dirty_pulse;
        end
    end
endmodule
