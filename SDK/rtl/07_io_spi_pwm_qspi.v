// ============================================================================
// File        : 07_io_spi_pwm_qspi.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : 1) SPI Slave Config & Telemetry Interface (replaces MIPI D-PHY)
//               2) Digital PWM / DShot Actuator Output with Hardware Kill Clamp
//               3) QSPI Master Controller for External FRAM Black-Box Storage
// ============================================================================

`include "01_guardrail_params.vh"

// ----------------------------------------------------------------------------
// Module 1: SPI Slave Configuration & Telemetry Register Bridge (Mode 0)
// ----------------------------------------------------------------------------
module spi_config_slave (
    input  wire        clk_sys,
    input  wire        rst_n,
    input  wire        spi_sclk_i,
    input  wire        spi_cs_n_i,
    input  wire        spi_mosi_i,
    output reg         spi_miso_o,
    input  wire [31:0] dirty_bitmap_i,
    input  wire [15:0] sha_word0_i,
    output reg  [31:0] colony_mask_o,
    output reg  [15:0] target_setpoint_o,
    output reg  [15:0] drift_limit_o,
    output reg  [15:0] kill_limit_o,
    output reg  [4:0]  colony_sel_o,
    output reg         manual_flush_o
);
    // Synchronize SPI signals to clk_sys domain (2-FF metastability guard)
    reg [2:0] sclk_sync, cs_sync;
    reg [1:0] mosi_sync;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            sclk_sync <= 3'b000;
            cs_sync   <= 3'b111;
            mosi_sync <= 2'b00;
        end else begin
            sclk_sync <= {sclk_sync[1:0], spi_sclk_i};
            cs_sync   <= {cs_sync[1:0],   spi_cs_n_i};
            mosi_sync <= {mosi_sync[0],   spi_mosi_i};
        end
    end

    wire cs_active  = !cs_sync[1];
    wire cs_negedge = cs_sync[2] && !cs_sync[1];
    wire sclk_rise  = !sclk_sync[2] && sclk_sync[1];
    wire sclk_fall  = sclk_sync[2] && !sclk_sync[1];

    // 24-bit SPI frame: [23] RW (1=Write, 0=Read), [22:16] Addr, [15:0] Data
    reg [4:0]  bit_cnt;
    reg [23:0] rx_shift;
    reg [15:0] tx_shift;
    reg [7:0]  cmd_byte;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            bit_cnt           <= 5'd0;
            rx_shift          <= 24'd0;
            tx_shift          <= 16'd0;
            cmd_byte          <= 8'd0;
            spi_miso_o        <= 1'b0;
            colony_mask_o     <= 32'h0000_0007; // Colonies 0..2 enabled at boot
            target_setpoint_o <= 16'h6400;      // 100.0 Q8.8
            drift_limit_o     <= `FEP_DRIFT_THRESH;
            kill_limit_o      <= `FEP_KILL_THRESH;
            colony_sel_o      <= 5'd0;
            manual_flush_o    <= 1'b0;
        end else begin
            manual_flush_o <= 1'b0;

            if (cs_negedge) begin
                bit_cnt  <= 5'd0;
                rx_shift <= 24'd0;
            end else if (cs_active) begin
                if (sclk_rise) begin
                    rx_shift <= {rx_shift[22:0], mosi_sync[1]};
                    bit_cnt  <= bit_cnt + 5'd1;

                    if (bit_cnt == 5'd7) begin
                        cmd_byte <= {rx_shift[6:0], mosi_sync[1]};
                        case ({1'b0, rx_shift[5:0], mosi_sync[1]})
                            `REG_COLONY_MASK_L  : tx_shift <= colony_mask_o[15:0];
                            `REG_COLONY_MASK_H  : tx_shift <= colony_mask_o[31:16];
                            `REG_DIRTY_MAP_L    : tx_shift <= dirty_bitmap_i[15:0];
                            `REG_DIRTY_MAP_H    : tx_shift <= dirty_bitmap_i[31:16];
                            `REG_TARGET_SETPOINT: tx_shift <= target_setpoint_o;
                            `REG_DRIFT_LIMIT    : tx_shift <= drift_limit_o;
                            `REG_KILL_LIMIT     : tx_shift <= kill_limit_o;
                            `REG_COLONY_SELECT  : tx_shift <= {11'd0, colony_sel_o};
                            `REG_SHA_DIGEST_0   : tx_shift <= sha_word0_i;
                            default             : tx_shift <= 16'hA55A;
                        endcase
                    end

                    // Commit write on 24th rising edge
                    if (bit_cnt == 5'd23 && rx_shift[22]) begin
                        case ({1'b0, rx_shift[21:15]})
                            `REG_COLONY_MASK_L   : colony_mask_o[15:0]   <= {rx_shift[14:0], mosi_sync[1]};
                            `REG_COLONY_MASK_H   : colony_mask_o[31:16]  <= {rx_shift[14:0], mosi_sync[1]};
                            `REG_TARGET_SETPOINT : target_setpoint_o     <= {rx_shift[14:0], mosi_sync[1]};
                            `REG_DRIFT_LIMIT     : drift_limit_o         <= {rx_shift[14:0], mosi_sync[1]};
                            `REG_KILL_LIMIT      : kill_limit_o          <= {rx_shift[14:0], mosi_sync[1]};
                            `REG_COLONY_SELECT   : colony_sel_o          <= {rx_shift[3:0],  mosi_sync[1]};
                            `REG_DMA_FLUSH_CMD   : manual_flush_o        <= 1'b1;
                            default: ;
                        endcase
                    end
                end

                if (sclk_fall && (bit_cnt >= 5'd8)) begin
                    spi_miso_o <= tx_shift[15];
                    tx_shift   <= {tx_shift[14:0], 1'b0};
                end
            end
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Module 2: Digital PWM / DShot Actuator Output Driver
// Clamps output to 0% immediately when global_hw_kill_i is asserted.
// ----------------------------------------------------------------------------
module digital_pwm_dshot (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               hw_kill_i,   // Unconditional zero-cycle clamp
    input  wire               sr_alert_i,  // Safe-mode throttle clamp
    input  wire signed [15:0] trim_q88_i,  // Signed FEP control correction
    output wire               pwm_out_o,
    output reg  [7:0]         duty_pct_o
);
    reg [7:0] pwm_cnt;
    reg [7:0] duty_thresh;

    // Base 50% duty (128/255) adjusted by Q8.8 trim, clamped to [0..255]
    wire signed [15:0] raw_duty = 16'sd128 + (trim_q88_i >>> 4);

    always @(*) begin
        if (hw_kill_i) begin
            duty_thresh = 8'd0;
            duty_pct_o  = 8'd0;
        end else if (sr_alert_i) begin
            duty_thresh = 8'd64; // 25% limp-home safe clamp
            duty_pct_o  = 8'd25;
        end else if (raw_duty <= 16'sd0) begin
            duty_thresh = 8'd0;
            duty_pct_o  = 8'd0;
        end else if (raw_duty >= 16'sd255) begin
            duty_thresh = 8'd255;
            duty_pct_o  = 8'd100;
        end else begin
            duty_thresh = raw_duty[7:0];
            duty_pct_o  = (raw_duty[7:0] * 8'd100) >> 8;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pwm_cnt <= 8'd0;
        end else begin
            pwm_cnt <= pwm_cnt + 8'd1;
        end
    end

    assign pwm_out_o = (!hw_kill_i) && (pwm_cnt < duty_thresh);
endmodule

// ----------------------------------------------------------------------------
// Module 3: QSPI Master Controller for External FRAM Black-Box Memory
// Streams 64-bit Black-Box telemetry frames over 4-bit Quad-SPI bus.
// ----------------------------------------------------------------------------
module qspi_fram_master (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        wr_req_i,
    input  wire [63:0] wr_data_i,
    output wire        ready_o,
    output reg         qspi_cs_n_o,
    output reg         qspi_sck_o,
    output reg  [3:0]  qspi_io_out_o,
    output reg         qspi_io_oe_o
);
    localparam [2:0] ST_IDLE = 3'd0,
                     ST_WREN = 3'd1,
                     ST_CMD  = 3'd2,
                     ST_ADDR = 3'd3,
                     ST_DATA = 3'd4,
                     ST_DONE = 3'd5;

    reg [2:0]  state;
    reg [4:0]  nibble_cnt;
    reg [63:0] data_latch;
    reg [23:0] fram_addr;
    reg [7:0]  cmd_shift;

    assign ready_o = (state == ST_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= ST_IDLE;
            nibble_cnt    <= 5'd0;
            data_latch    <= 64'd0;
            fram_addr     <= 24'h000000;
            cmd_shift     <= 8'd0;
            qspi_cs_n_o   <= 1'b1;
            qspi_sck_o    <= 1'b0;
            qspi_io_out_o <= 4'h0;
            qspi_io_oe_o  <= 1'b0;
        end else begin
            case (state)
                ST_IDLE: begin
                    qspi_cs_n_o  <= 1'b1;
                    qspi_sck_o   <= 1'b0;
                    qspi_io_oe_o <= 1'b0;
                    if (wr_req_i) begin
                        data_latch <= wr_data_i;
                        cmd_shift  <= `QSPI_CMD_WREN;
                        nibble_cnt <= 5'd0;
                        state      <= ST_WREN;
                    end
                end

                ST_WREN: begin
                    qspi_cs_n_o  <= 1'b0;
                    qspi_io_oe_o <= 1'b1;
                    qspi_sck_o   <= ~qspi_sck_o;
                    if (!qspi_sck_o) begin
                        qspi_io_out_o <= {3'b000, cmd_shift[7]};
                        cmd_shift     <= {cmd_shift[6:0], 1'b0};
                        if (nibble_cnt == 5'd7) begin
                            nibble_cnt <= 5'd0;
                            cmd_shift  <= `QSPI_CMD_WRITE;
                            state      <= ST_CMD;
                        end else begin
                            nibble_cnt <= nibble_cnt + 5'd1;
                        end
                    end
                end

                ST_CMD: begin
                    qspi_sck_o <= ~qspi_sck_o;
                    if (!qspi_sck_o) begin
                        qspi_io_out_o <= cmd_shift[7:4];
                        cmd_shift     <= {cmd_shift[3:0], 4'h0};
                        if (nibble_cnt == 5'd1) begin
                            nibble_cnt <= 5'd0;
                            state      <= ST_ADDR;
                        end else begin
                            nibble_cnt <= nibble_cnt + 5'd1;
                        end
                    end
                end

                ST_ADDR: begin
                    qspi_sck_o <= ~qspi_sck_o;
                    if (!qspi_sck_o) begin
                        qspi_io_out_o <= fram_addr[23 - nibble_cnt*4 -: 4];
                        if (nibble_cnt == 5'd5) begin
                            nibble_cnt <= 5'd0;
                            state      <= ST_DATA;
                        end else begin
                            nibble_cnt <= nibble_cnt + 5'd1;
                        end
                    end
                end

                ST_DATA: begin
                    qspi_sck_o <= ~qspi_sck_o;
                    if (!qspi_sck_o) begin
                        qspi_io_out_o <= data_latch[63 - nibble_cnt*4 -: 4];
                        if (nibble_cnt == 5'd15) begin
                            state <= ST_DONE;
                        end else begin
                            nibble_cnt <= nibble_cnt + 5'd1;
                        end
                    end
                end

                ST_DONE: begin
                    qspi_cs_n_o  <= 1'b1;
                    qspi_sck_o   <= 1'b0;
                    qspi_io_oe_o <= 1'b0;
                    fram_addr    <= fram_addr + 24'd8;
                    state        <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
