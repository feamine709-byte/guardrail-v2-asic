// ============================================================================
// File        : 09_guardrail_v2_top.v
// Project     : Hardware Guardrail ASIC V2.0 (40nm LP, 1.5x1.5mm, QFN-48)
// Description : Top-Level SoC Integration tying together:
//               - 32x7 Colony Array (224 FEP/VN Cells, 4-wire Pheromone Bus)
//               - 3x TMR 8KB Parameter ROM
//               - SECDED (22,16) ECC Shared SRAM Cache
//               - Non-Blocking SHA-256 + CRC32 + 256-entry Ring Black-Box
//               - SPI Config, Digital PWM/DShot, CAN-FD, QSPI FRAM Master
// ============================================================================

`include "01_guardrail_params.vh"

module guardrail_v2_top (
    input  wire        clk_sys,          // Single synchronous 200MHz clock
    input  wire        rst_n,            // Active-low hardware reset
    input  wire        scan_test_en_i,   // DFT scan enable (0 in mission)

    // Sensor TDM Input (fed by I3C / SPI external ADC bridge)
    input  wire [4:0]  sensor_ch_id_i,
    input  wire [15:0] sensor_data_i,
    input  wire        periodic_25ms_i,  // 25ms DMA flush heartbeat

    // Host SPI Slave Interface
    input  wire        spi_sclk_i,
    input  wire        spi_cs_n_i,
    input  wire        spi_mosi_i,
    output wire        spi_miso_o,

    // Actuator Digital PWM / DShot + Hardware Kill Pin
    output wire        pwm_drive_o,
    output wire [7:0]  pwm_duty_pct_o,
    output wire        sr_alert_pin_o,
    output wire        hw_kill_pin_o,

    // CAN-FD Transceiver Pins
    input  wire        can_rx_i,
    output wire        can_tx_o,

    // QSPI External FRAM Pins
    output wire        qspi_cs_n_o,
    output wire        qspi_sck_o,
    output wire [3:0]  qspi_io_out_o,
    output wire        qspi_io_oe_o,

    // I3C Autonomous Sensor Bus
    input  wire        i3c_scan_en_i,
    input  wire        i3c_sda_in_i,
    output wire        i3c_scl_o,
    output wire        i3c_sda_out_o,
    output wire        i3c_sda_oe_o,
    output wire        bist_pass_o,

    // Debug / Telemetry Exports
    output wire [31:0] dirty_bitmap_o,
    output wire [7:0]  active_sc_o,
    output wire [4:0]  active_vn_o,
    output wire [3:0]  pheromone_bus_o
);
    // ------------------------------------------------------------------------
    // 1. SPI Configuration & Telemetry Registers
    // ------------------------------------------------------------------------
    wire [31:0]  colony_en_mask;
    wire [15:0]  spi_target_setpoint;
    wire [15:0]  spi_drift_limit;
    wire [15:0]  spi_kill_limit;
    wire [4:0]   spi_colony_sel;
    wire         spi_manual_flush;
    wire [255:0] sha_digest;

    spi_config_slave u_spi_cfg (
        .clk_sys(clk_sys),
        .rst_n(rst_n),
        .spi_sclk_i(spi_sclk_i),
        .spi_cs_n_i(spi_cs_n_i),
        .spi_mosi_i(spi_mosi_i),
        .spi_miso_o(spi_miso_o),
        .dirty_bitmap_i(dirty_bitmap_o),
        .sha_word0_i(sha_digest[255:240]),
        .colony_mask_o(colony_en_mask),
        .target_setpoint_o(spi_target_setpoint),
        .drift_limit_o(spi_drift_limit),
        .kill_limit_o(spi_kill_limit),
        .colony_sel_o(spi_colony_sel),
        .manual_flush_o(spi_manual_flush)
    );

    // ------------------------------------------------------------------------
    // 2. Layer-1 3x TMR Parameter ROM
    // ------------------------------------------------------------------------
    wire [15:0] rom_safe_min;
    wire [15:0] rom_safe_max;
    wire [15:0] rom_target_nom;
    wire        tmr_fault;

    tmr_param_rom u_tmr_rom (
        .clk(clk_sys),
        .rst_n(rst_n),
        .colony_id_i(sensor_ch_id_i),
        .safe_min_o(rom_safe_min),
        .safe_max_o(rom_safe_max),
        .target_nom_o(rom_target_nom),
        .tmr_fault_o(tmr_fault)
    );

    // ------------------------------------------------------------------------
    // 3. SECDED (22,16) ECC Protected Shared Cold-State SRAM (32-word bank)
    // ------------------------------------------------------------------------
    reg  [21:0] ecc_sram [0:31];
    wire [21:0] ecc_encoded_sensor;
    wire [15:0] ecc_decoded_sensor;
    wire        ecc_single_err, ecc_double_err;

    ecc_secded_enc16 u_ecc_enc (
        .data_i(sensor_data_i),
        .code_o(ecc_encoded_sensor)
    );

    always @(posedge clk_sys) begin
        ecc_sram[sensor_ch_id_i] <= ecc_encoded_sensor;
    end

    ecc_secded_dec16 u_ecc_dec (
        .code_i(ecc_sram[sensor_ch_id_i]),
        .data_o(ecc_decoded_sensor),
        .single_err_o(ecc_single_err),
        .double_err_o(ecc_double_err)
    );

    // ------------------------------------------------------------------------
    // 4. 32x7 Colony Array + 2D Mesh + 4-Wire Pheromone Bus
    // ------------------------------------------------------------------------
    wire [1:0]  bus_slot;
    wire [31:0] sr_vec;
    wire [31:0] kill_vec;
    wire [15:0] selected_trim;
    wire        dirty_clear_pulse;

    colony_array_32 u_colony_array (
        .clk_sys(clk_sys),
        .rst_n(rst_n),
        .colony_en_mask_i(colony_en_mask),
        .scan_test_en_i(scan_test_en_i),
        .active_sensor_id_i(sensor_ch_id_i),
        .sensor_val_i(sensor_data_i),
        .target_val_i(spi_target_setpoint),
        .safe_min_i(rom_safe_min),
        .safe_max_i(rom_safe_max),
        .drift_thresh_i(spi_drift_limit),
        .kill_thresh_i(spi_kill_limit),
        .dirty_clear_pulse_i(dirty_clear_pulse),
        .bus_slot_o(bus_slot),
        .sr_alert_vec_o(sr_vec),
        .hw_kill_vec_o(kill_vec),
        .global_sr_alert_o(sr_alert_pin_o),
        .global_hw_kill_o(hw_kill_pin_o),
        .dirty_bitmap_o(dirty_bitmap_o),
        .selected_trim_o(selected_trim),
        .selected_sc_o(active_sc_o),
        .selected_vn_o(active_vn_o),
        .global_pheromone_o(pheromone_bus_o)
    );

    // ------------------------------------------------------------------------
    // 5. Digital PWM / DShot Actuator Output
    // ------------------------------------------------------------------------
    digital_pwm_dshot u_pwm (
        .clk(clk_sys),
        .rst_n(rst_n),
        .hw_kill_i(hw_kill_pin_o || ecc_double_err),
        .sr_alert_i(sr_alert_pin_o),
        .trim_q88_i(selected_trim),
        .pwm_out_o(pwm_drive_o),
        .duty_pct_o(pwm_duty_pct_o)
    );

    // ------------------------------------------------------------------------
    // 6. Non-Blocking Black-Box DMA + SHA-256 + CRC32 + QSPI FRAM
    // ------------------------------------------------------------------------
    wire        qspi_ready;
    wire        qspi_wr_req;
    wire [63:0] qspi_wr_data;
    wire        sha_done;
    wire [31:0] crc32_val;
    wire [7:0]  fifo_cnt;

    wire blackbox_trigger = sr_alert_pin_o | hw_kill_pin_o |
                            periodic_25ms_i | spi_manual_flush |
                            tmr_fault | ecc_single_err;

    blackbox_dma_engine u_blackbox (
        .clk(clk_sys),
        .rst_n(rst_n),
        .log_trigger_i(blackbox_trigger),
        .dirty_bitmap_i(dirty_bitmap_o),
        .colony_id_i(sensor_ch_id_i),
        .sc_val_i(active_sc_o),
        .vn_state_i(active_vn_o),
        .sensor_val_i(sensor_data_i),
        .trim_val_i(selected_trim),
        .qspi_ready_i(qspi_ready),
        .qspi_wr_req_o(qspi_wr_req),
        .qspi_wr_data_o(qspi_wr_data),
        .dirty_clear_o(dirty_clear_pulse),
        .sha_digest_o(sha_digest),
        .sha_done_o(sha_done),
        .crc32_o(crc32_val),
        .fifo_count_o(fifo_cnt)
    );

    qspi_fram_master u_qspi_fram (
        .clk(clk_sys),
        .rst_n(rst_n),
        .wr_req_i(qspi_wr_req),
        .wr_data_i(qspi_wr_data),
        .ready_o(qspi_ready),
        .qspi_cs_n_o(qspi_cs_n_o),
        .qspi_sck_o(qspi_sck_o),
        .qspi_io_out_o(qspi_io_out_o),
        .qspi_io_oe_o(qspi_io_oe_o)
    );

    // ------------------------------------------------------------------------
    // 7. CAN-FD Deterministic Alert Transceiver Framer
    // ------------------------------------------------------------------------
    wire       can_tx_busy, can_rx_valid;
    wire [7:0] can_rx_cmd;

    canfd_framer u_canfd (
        .clk(clk_sys),
        .rst_n(rst_n),
        .tx_alert_req_i(sr_alert_pin_o | hw_kill_pin_o),
        .colony_id_i(sensor_ch_id_i),
        .vn_state_i(active_vn_o),
        .sc_val_i(active_sc_o),
        .dirty_bitmap_i(dirty_bitmap_o),
        .can_rx_i(can_rx_i),
        .can_tx_o(can_tx_o),
        .can_tx_busy_o(can_tx_busy),
        .can_rx_valid_o(can_rx_valid),
        .can_rx_cmd_o(can_rx_cmd)
    );

    // ------------------------------------------------------------------------
    // 8. Autonomous I3C Sensor TDM Scanner & Watchdog/BIST
    // ------------------------------------------------------------------------
    wire [4:0]  i3c_ch_id;
    wire [15:0] i3c_sample;
    wire        i3c_valid, i3c_parity_err;
    wire        bist_done, wdt_kill;
    wire [15:0] wdt_cnt;

    i3c_sensor_scanner u_i3c_scan (
        .clk_sys(clk_sys),
        .rst_n(rst_n),
        .scan_en_i(i3c_scan_en_i),
        .colony_mask_i(colony_en_mask),
        .ext_override_i(!i3c_scan_en_i),
        .ext_ch_id_i(sensor_ch_id_i),
        .ext_data_i(sensor_data_i),
        .i3c_sda_in_i(i3c_sda_in_i),
        .i3c_scl_o(i3c_scl_o),
        .i3c_sda_out_o(i3c_sda_out_o),
        .i3c_sda_oe_o(i3c_sda_oe_o),
        .active_ch_id_o(i3c_ch_id),
        .sensor_sample_o(i3c_sample),
        .sample_valid_o(i3c_valid),
        .i3c_parity_err_o(i3c_parity_err)
    );

    watchdog_bist u_wdt_bist (
        .clk_sys(clk_sys),
        .rst_n(rst_n),
        .tmr_fault_i(tmr_fault),
        .ecc_double_err_i(ecc_double_err),
        .bus_heartbeat_i(periodic_25ms_i | i3c_valid),
        .bus_slot_i(bus_slot),
        .bist_done_o(bist_done),
        .bist_pass_o(bist_pass_o),
        .wdt_kill_o(wdt_kill),
        .wdt_counter_o(wdt_cnt)
    );
endmodule
