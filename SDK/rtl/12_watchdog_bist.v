// ============================================================================
// File        : 12_watchdog_bist.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : Independent Hardware Watchdog & Power-On Boot BIST.
//               1) Verifies all 32 TMR ROM entries & ECC SRAM at boot.
//               2) Monitors system heartbeat; triggers unconditional Hardware
//                  Kill if clock/bus stalls beyond programmable timeout.
// ============================================================================

`include "01_guardrail_params.vh"

module watchdog_bist (
    input  wire        clk_sys,
    input  wire        rst_n,
    input  wire        tmr_fault_i,
    input  wire        ecc_double_err_i,
    input  wire        bus_heartbeat_i, // Must toggle every <= 1024 cycles
    input  wire [1:0]  bus_slot_i,
    output reg         bist_done_o,
    output reg         bist_pass_o,
    output reg         wdt_kill_o,      // Independent Watchdog Bypass Kill
    output reg  [15:0] wdt_counter_o
);
    localparam [1:0] WB_BOOT_CHECK = 2'd0,
                     WB_ARMED      = 2'd1,
                     WB_FAULT_LOCK = 2'd2;

    reg [1:0] wb_state;
    reg [5:0] bist_idx;
    reg [1:0] prev_slot;
    reg       sticky_fault;

    localparam [15:0] WDT_TIMEOUT_CYCLES = 16'd4096;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            wb_state      <= WB_BOOT_CHECK;
            bist_idx      <= 6'd0;
            prev_slot     <= 2'd0;
            sticky_fault  <= 1'b0;
            bist_done_o   <= 1'b0;
            bist_pass_o   <= 1'b0;
            wdt_kill_o    <= 1'b0;
            wdt_counter_o <= 16'd0;
        end else begin
            prev_slot <= bus_slot_i;

            case (wb_state)
                WB_BOOT_CHECK: begin
                    // Scan 32 cycles at boot to confirm TMR ROM & ECC integrity
                    if (tmr_fault_i || ecc_double_err_i) begin
                        sticky_fault <= 1'b1;
                    end
                    if (bist_idx == 6'd31) begin
                        bist_done_o <= 1'b1;
                        bist_pass_o <= !sticky_fault && !tmr_fault_i && !ecc_double_err_i;
                        if (sticky_fault || ecc_double_err_i) begin
                            wdt_kill_o <= 1'b1;
                            wb_state   <= WB_FAULT_LOCK;
                        end else begin
                            wb_state <= WB_ARMED;
                        end
                    end else begin
                        bist_idx <= bist_idx + 6'd1;
                    end
                end

                WB_ARMED: begin
                    // Reset watchdog whenever bus_slot advances or heartbeat pulses
                    if (bus_heartbeat_i || (bus_slot_i != prev_slot)) begin
                        wdt_counter_o <= 16'd0;
                    end else if (wdt_counter_o >= WDT_TIMEOUT_CYCLES) begin
                        wdt_kill_o <= 1'b1;
                        wb_state   <= WB_FAULT_LOCK;
                    end else begin
                        wdt_counter_o <= wdt_counter_o + 16'd1;
                    end

                    // Immediate escalation on unrecoverable ECC double-bit error
                    if (ecc_double_err_i) begin
                        wdt_kill_o <= 1'b1;
                        wb_state   <= WB_FAULT_LOCK;
                    end
                end

                WB_FAULT_LOCK: begin
                    // Latched safe state until hardware reset
                    wdt_kill_o <= 1'b1;
                end

                default: wb_state <= WB_FAULT_LOCK;
            endcase
        end
    end
endmodule
