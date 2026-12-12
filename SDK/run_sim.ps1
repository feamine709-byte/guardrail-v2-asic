iverilog -I rtl -o guardrail_v2.vvp rtl/02_clock_gate_tmr_ecc.v rtl/03_cell_fep.v rtl/04_colony_unit.v rtl/05_colony_array_32.v rtl/06_sha256_blackbox.v rtl/07_io_spi_pwm_qspi.v rtl/08_canfd_framer.v rtl/11_i3c_sensor_scanner.v rtl/12_watchdog_bist.v rtl/09_guardrail_v2_top.v rtl/10_tb_guardrail_v2.v
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
vvp guardrail_v2.vvp
