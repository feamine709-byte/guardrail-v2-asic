// ============================================================================
// File        : 01_guardrail_params.vh
// Project     : Hardware Guardrail ASIC V2.0 (40nm LP, 1.5x1.5mm, QFN-48)
// Standard    : IEEE 1364-2005 (Verilog-2005)
// Description : Global architectural parameters, 32-state Von Neumann codes,
//               7-cell colony indexing, 4-wire Pheromone Bus time-slots, and
//               fixed-point Q8.8 Free-Energy Principle (FEP) constants.
// ============================================================================

`ifndef GUARDRAIL_PARAMS_VH
`define GUARDRAIL_PARAMS_VH

// --- Chip-Wide Topology Constants ------------------------------------------
`define NUM_COLONIES        32          // Hard cap: 32 subsystems max
`define COLONY_ID_WIDTH     5           // 5-bit Colony ID (0..31)
`define CELLS_PER_COLONY    7           // LE, SR, SC, HM, PF, BG, EN
`define CELL_ID_WIDTH       3           // 3-bit Cell ID (0..6)
`define TOTAL_CELLS         224         // 32 * 7 = 224 cells max
`define HOT_STATE_WIDTH     16          // 2 bytes hot state per cell (448B total)
`define ECC_DATA_WIDTH      16          // 16-bit payload in ECC SRAM
`define ECC_CODE_WIDTH      22          // SECDED Hamming(22,16) width

// --- 7-Cell Functional Roles Inside Each Colony ----------------------------
`define CELL_LE             3'd0        // Local Estimator (sensor tracking)
`define CELL_SR             3'd1        // Safety Reflex (instant bypass alert)
`define CELL_SC             3'd2        // Surprise Counter (>> 1 digital decay)
`define CELL_HM             3'd3        // Homeostasis Monitor (thermal/voltage)
`define CELL_PF             3'd4        // Pheromone Filter (bus arbitration)
`define CELL_BG             3'd5        // Boundary Guard (min/max clamp check)
`define CELL_EN             3'd6        // Energy/Healing Node (recovery & trim)

// --- 32-State Von Neumann Automaton (29 Physical + 3 Intersection) ---------
`define VN_STATE_WIDTH      5           // Exact 5-bit state encoding
// Physical quiescent & unexcited states (0..7)
`define VN_UNEXCITED        5'd0        // Dormant / reset state
`define VN_BOOT_SYNC        5'd1        // TMR ROM parameter load
`define VN_IDLE_GATED       5'd2        // Clock-gated low-power watch
`define VN_SENSE_READY      5'd3        // Sensor window armed
`define VN_TRACK_NOMINAL    5'd4        // Zero-overshoot nominal lock
`define VN_TRACK_FINE       5'd5        // Fine Q8.8 trim active
`define VN_DRIFT_WATCH      5'd6        // Minor free-energy drift observed
`define VN_DECAY_COOLING    5'd7        // >> 1 surprise decay in progress

// Confluent & transmission states (8..15)
`define VN_TX_ORD_0         5'd8        // Ordinary signal phase 0
`define VN_TX_ORD_1         5'd9        // Ordinary signal phase 1
`define VN_TX_ORD_2         5'd10       // Ordinary signal phase 2
`define VN_TX_ORD_3         5'd11       // Ordinary signal phase 3
`define VN_TX_SPEC_0        5'd12       // Special high-priority reflex 0
`define VN_TX_SPEC_1        5'd13       // Special high-priority reflex 1
`define VN_CONFLUENT_0      5'd14       // Confluent AND-gate bridge 0
`define VN_CONFLUENT_1      5'd15       // Confluent AND-gate bridge 1

// Sensitized & repair states (16..28)
`define VN_SENS_1           5'd16       // Sensitized step 1
`define VN_SENS_2           5'd17       // Sensitized step 2
`define VN_SENS_3           5'd18       // Sensitized step 3
`define VN_SENS_4           5'd19       // Sensitized step 4
`define VN_HEAL_REQ         5'd20       // EN healing pulse requested
`define VN_HEAL_ACTIVE      5'd21       // Colony self-healing active
`define VN_PWM_CLAMP        5'd22       // Actuator output clamped safe
`define VN_SPIKE_ABSORB     5'd23       // Transient shock absorption
`define VN_TMR_RECOVER      5'd24       // TMR vote mismatch corrected
`define VN_ECC_SCRUB        5'd25       // Single-bit SRAM error scrubbed
`define VN_DMA_FLUSH        5'd26       // Black-box ring buffer flush
`define VN_CAN_ALERT        5'd27       // CAN-FD emergency frame queued
`define VN_QUARANTINE       5'd28       // Faulty cell isolated via mesh

// 3 Intersection / Critical Bypass States (29..31)
`define VN_INTERSECT_WARN   5'd29       // Multi-colony cross-alert
`define VN_INTERSECT_CRIT   5'd30       // SR Reflex + Boundary violation
`define VN_HARDWARE_KILL    5'd31       // Unconditional Watchdog Kill

// --- 4-Wire Time-Slotted Pheromone Bus Slots (N0..N3) ----------------------
`define BUS_SLOT_N0         2'd0        // N0: SR Alert (highest priority)
`define BUS_SLOT_N1         2'd1        // N1: Delta-F (Free-Energy gradient)
`define BUS_SLOT_N2         2'd2        // N2: Control / PWM Trim command
`define BUS_SLOT_N3         2'd3        // N3: EN Healing & >> 1 Decay sync

// --- Fixed-Point Q8.8 Free-Energy Thresholds -------------------------------
`define FEP_DEADBAND_Q88    16'h0010    // 0.0625 tolerance deadband
`define FEP_DRIFT_THRESH    16'h0180    // 1.5000 drift warning threshold
`define FEP_SHOCK_THRESH    16'h0600    // 6.0000 critical shock threshold
`define FEP_KILL_THRESH     16'h0C00    // 12.000 immediate hardware kill
`define SC_MAX_SURPRISE     8'hFF       // 255 peak surprise saturation

// --- Black-Box & External FRAM Constants -----------------------------------
`define RING_LOG_DEPTH      256         // 256 delayed event entries
`define RING_ADDR_WIDTH     8           // 2^8 = 256
`define QSPI_CMD_WRITE      8'h02       // Standard FRAM page write opcode
`define QSPI_CMD_READ       8'h03       // Standard FRAM read opcode
`define QSPI_CMD_WREN       8'h06       // FRAM Write Enable

// --- SPI Host Configuration Register Map -----------------------------------
`define REG_CTRL_STATUS     8'h00       // Global enable, soft-reset, status
`define REG_COLONY_MASK_L   8'h01       // Enable mask colonies [15:0]
`define REG_COLONY_MASK_H   8'h02       // Enable mask colonies [31:16]
`define REG_DIRTY_MAP_L     8'h03       // Read-only dirty_bitmap[15:0]
`define REG_DIRTY_MAP_H     8'h04       // Read-only dirty_bitmap[31:16]
`define REG_TARGET_SETPOINT 8'h05       // Active colony target Q8.8
`define REG_DRIFT_LIMIT     8'h06       // Programmable drift limit
`define REG_KILL_LIMIT      8'h07       // Programmable kill limit
`define REG_COLONY_SELECT   8'h08       // Colony index [4:0] for config
`define REG_DMA_FLUSH_CMD   8'h09       // Trigger manual Black-Box flush
`define REG_SHA_DIGEST_0    8'h10       // First 16-bit word of SHA-256

`endif
