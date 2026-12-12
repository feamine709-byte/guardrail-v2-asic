// ============================================================================
// File        : 08_canfd_framer.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : Deterministic CAN-FD TX/RX Alert & Telemetry Controller.
//               Connects to external CAN-FD PHY transceiver (TX/RX pins).
//               Computes hardware CRC-17 for payloads up to 16 bytes.
// ============================================================================

`include "01_guardrail_params.vh"

module canfd_framer (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        tx_alert_req_i,   // Immediate SR or Kill alert
    input  wire [4:0]  colony_id_i,
    input  wire [4:0]  vn_state_i,
    input  wire [7:0]  sc_val_i,
    input  wire [31:0] dirty_bitmap_i,
    input  wire        can_rx_i,         // From external CAN-FD transceiver
    output reg         can_tx_o,         // To external CAN-FD transceiver
    output reg         can_tx_busy_o,
    output reg         can_rx_valid_o,
    output reg  [7:0]  can_rx_cmd_o
);
    localparam [2:0] CAN_IDLE = 3'd0,
                     CAN_SOF  = 3'd1,
                     CAN_ID   = 3'd2,
                     CAN_DATA = 3'd3,
                     CAN_CRC  = 3'd4,
                     CAN_EOF  = 3'd5;

    // Bit-timing prescaler (nominal 1 Mbps / FD data 4 Mbps @ 200MHz ref)
    reg [7:0] bit_timer;
    wire      bit_tick = (bit_timer == 8'd49);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bit_timer <= 8'd0;
        end else if (bit_tick) begin
            bit_timer <= 8'd0;
        end else begin
            bit_timer <= bit_timer + 8'd1;
        end
    end

    // CRC-17 polynomial for CAN-FD (x^17 + x^16 + x^14 + x^13 + x^11 + x^6 + x^4 + x^3 + x^1 + 1)
    localparam [16:0] CAN_CRC17_POLY = 17'h1685B;
    reg [16:0] crc17_reg;
    reg [2:0]  tx_state;
    reg [6:0]  bit_idx;
    reg [10:0] frame_id;
    reg [63:0] payload_shift;

    wire next_crc_bit = payload_shift[63];
    wire crc_fb       = crc17_reg[16] ^ next_crc_bit;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_state      <= CAN_IDLE;
            can_tx_o      <= 1'b1; // Recessive idle
            can_tx_busy_o <= 1'b0;
            bit_idx       <= 7'd0;
            frame_id      <= 11'h100;
            payload_shift <= 64'd0;
            crc17_reg     <= 17'd0;
        end else begin
            case (tx_state)
                CAN_IDLE: begin
                    can_tx_o      <= 1'b1;
                    can_tx_busy_o <= 1'b0;
                    if (tx_alert_req_i) begin
                        // High-priority CAN ID 0x010 + colony_id
                        frame_id      <= {6'b000001, colony_id_i};
                        payload_shift <= {
                            3'b000, colony_id_i,
                            3'b000, vn_state_i,
                            sc_val_i,
                            8'hA5,
                            dirty_bitmap_i
                        };
                        crc17_reg     <= 17'd0;
                        can_tx_busy_o <= 1'b1;
                        tx_state      <= CAN_SOF;
                    end
                end

                CAN_SOF: if (bit_tick) begin
                    can_tx_o <= 1'b0; // Dominant Start-of-Frame
                    bit_idx  <= 7'd0;
                    tx_state <= CAN_ID;
                end

                CAN_ID: if (bit_tick) begin
                    can_tx_o <= frame_id[10 - bit_idx[3:0]];
                    if (bit_idx == 7'd10) begin
                        bit_idx  <= 7'd0;
                        tx_state <= CAN_DATA;
                    end else begin
                        bit_idx <= bit_idx + 7'd1;
                    end
                end

                CAN_DATA: if (bit_tick) begin
                    can_tx_o      <= payload_shift[63];
                    payload_shift <= {payload_shift[62:0], 1'b0};
                    crc17_reg     <= crc_fb ? ({crc17_reg[15:0], 1'b0} ^ CAN_CRC17_POLY)
                                            : {crc17_reg[15:0], 1'b0};
                    if (bit_idx == 7'd63) begin
                        bit_idx  <= 7'd0;
                        tx_state <= CAN_CRC;
                    end else begin
                        bit_idx <= bit_idx + 7'd1;
                    end
                end

                CAN_CRC: if (bit_tick) begin
                    can_tx_o  <= crc17_reg[16];
                    crc17_reg <= {crc17_reg[15:0], 1'b0};
                    if (bit_idx == 7'd16) begin
                        bit_idx  <= 7'd0;
                        tx_state <= CAN_EOF;
                    end else begin
                        bit_idx <= bit_idx + 7'd1;
                    end
                end

                CAN_EOF: if (bit_tick) begin
                    can_tx_o <= 1'b1; // 7 recessive EOF bits
                    if (bit_idx == 7'd6) begin
                        tx_state <= CAN_IDLE;
                    end else begin
                        bit_idx <= bit_idx + 7'd1;
                    end
                end

                default: tx_state <= CAN_IDLE;
            endcase
        end
    end

    // Lightweight RX command detector (looks for dominant SOF + 8-bit command)
    reg [3:0] rx_cnt;
    reg       rx_active;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_active      <= 1'b0;
            rx_cnt         <= 4'd0;
            can_rx_valid_o <= 1'b0;
            can_rx_cmd_o   <= 8'd0;
        end else begin
            can_rx_valid_o <= 1'b0;
            if (!rx_active) begin
                if (!can_rx_i && bit_tick) begin
                    rx_active <= 1'b1;
                    rx_cnt    <= 4'd0;
                end
            end else if (bit_tick) begin
                can_rx_cmd_o <= {can_rx_cmd_o[6:0], can_rx_i};
                if (rx_cnt == 4'd7) begin
                    rx_active      <= 1'b0;
                    can_rx_valid_o <= 1'b1;
                end else begin
                    rx_cnt <= rx_cnt + 4'd1;
                end
            end
        end
    end
endmodule
