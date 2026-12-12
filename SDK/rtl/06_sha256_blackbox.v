// ============================================================================
// File        : 06_sha256_blackbox.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : Non-Blocking Black-Box Engine:
//               1) 256-entry Delayed Ring-Buffer FIFO (64-bit event frames)
//               2) Real FIPS 180-4 64-Round SHA-256 Compression Core
//               3) IEEE 802.3 CRC32 Frame Integrity Checksum
//               4) Non-Blocking DMA Arbiter -> QSPI External FRAM
// ============================================================================

`include "01_guardrail_params.vh"

// ----------------------------------------------------------------------------
// Module 1: IEEE 802.3 CRC32 Full 64-Bit (8-Byte) Combinational Frame Step
// Processes all 8 bytes of packed_event[63:0] in a single cycle (MSB first).
// ----------------------------------------------------------------------------
module crc32_word64_step (
    input  wire [31:0] crc_in_i,
    input  wire [63:0] data_word_i,
    output reg  [31:0] crc_out_o
);
    integer b, i;
    reg [31:0] c;
    reg [7:0]  cur_byte;
    always @(*) begin
        c = crc_in_i;
        for (b = 7; b >= 0; b = b - 1) begin
            cur_byte = data_word_i[b*8 +: 8];
            c = c ^ {24'h000000, cur_byte};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[0])
                    c = (c >> 1) ^ 32'hEDB88320;
                else
                    c = (c >> 1);
            end
        end
        crc_out_o = c;
    end
endmodule

// ----------------------------------------------------------------------------
// Module 2: Full FIPS 180-4 64-Round SHA-256 Core (Single-Block 512-bit)
// ----------------------------------------------------------------------------
module sha256_core_64 (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         start_i,
    input  wire [511:0] block_i,
    output reg          busy_o,
    output reg          done_o,
    output reg  [255:0] digest_o
);
    // SHA-256 Round Constants K[0..63]
    function [31:0] sha_k;
        input [5:0] idx;
        begin
            case (idx)
                6'd0 : sha_k = 32'h428a2f98; 6'd1 : sha_k = 32'h71374491;
                6'd2 : sha_k = 32'hb5c0fbcf; 6'd3 : sha_k = 32'he9b5dba5;
                6'd4 : sha_k = 32'h3956c25b; 6'd5 : sha_k = 32'h59f111f1;
                6'd6 : sha_k = 32'h923f82a4; 6'd7 : sha_k = 32'hab1c5ed5;
                6'd8 : sha_k = 32'hd807aa98; 6'd9 : sha_k = 32'h12835b01;
                6'd10: sha_k = 32'h243185be; 6'd11: sha_k = 32'h550c7dc3;
                6'd12: sha_k = 32'h72be5d74; 6'd13: sha_k = 32'h80deb1fe;
                6'd14: sha_k = 32'h9bdc06a7; 6'd15: sha_k = 32'hc19bf174;
                6'd16: sha_k = 32'he49b69c1; 6'd17: sha_k = 32'hefbe4786;
                6'd18: sha_k = 32'h0fc19dc6; 6'd19: sha_k = 32'h240ca1cc;
                6'd20: sha_k = 32'h2de92c6f; 6'd21: sha_k = 32'h4a7484aa;
                6'd22: sha_k = 32'h5cb0a9dc; 6'd23: sha_k = 32'h76f988da;
                6'd24: sha_k = 32'h983e5152; 6'd25: sha_k = 32'ha831c66d;
                6'd26: sha_k = 32'hb00327c8; 6'd27: sha_k = 32'hbf597fc7;
                6'd28: sha_k = 32'hc6e00bf3; 6'd29: sha_k = 32'hd5a79147;
                6'd30: sha_k = 32'h06ca6351; 6'd31: sha_k = 32'h14292967;
                6'd32: sha_k = 32'h27b70a85; 6'd33: sha_k = 32'h2e1b2138;
                6'd34: sha_k = 32'h4d2c6dfc; 6'd35: sha_k = 32'h53380d13;
                6'd36: sha_k = 32'h650a7354; 6'd37: sha_k = 32'h766a0abb;
                6'd38: sha_k = 32'h81c2c92e; 6'd39: sha_k = 32'h92722c85;
                6'd40: sha_k = 32'ha2bfe8a1; 6'd41: sha_k = 32'ha81a664b;
                6'd42: sha_k = 32'hc24b8b70; 6'd43: sha_k = 32'hc76c51a3;
                6'd44: sha_k = 32'hd192e819; 6'd45: sha_k = 32'hd6990624;
                6'd46: sha_k = 32'hf40e3585; 6'd47: sha_k = 32'h106aa070;
                6'd48: sha_k = 32'h19a4c116; 6'd49: sha_k = 32'h1e376c08;
                6'd50: sha_k = 32'h2748774c; 6'd51: sha_k = 32'h34b0bcb5;
                6'd52: sha_k = 32'h391c0cb3; 6'd53: sha_k = 32'h4ed8aa4a;
                6'd54: sha_k = 32'h5b9cca4f; 6'd55: sha_k = 32'h682e6ff3;
                6'd56: sha_k = 32'h748f82ee; 6'd57: sha_k = 32'h78a5636f;
                6'd58: sha_k = 32'h84c87814; 6'd59: sha_k = 32'h8cc70208;
                6'd60: sha_k = 32'h90befffa; 6'd61: sha_k = 32'ha4506ceb;
                6'd62: sha_k = 32'hbef9a3f7; 6'd63: sha_k = 32'hc67178f2;
                default: sha_k = 32'h00000000;
            endcase
        end
    endfunction

    function [31:0] rotr32;
        input [31:0] x;
        input [4:0]  n;
        begin
            rotr32 = (x >> n) | (x << (6'd32 - {1'b0, n}));
        end
    endfunction

    reg [31:0] w [0:15];
    reg [31:0] a, b, c, d, e, f, g, h;
    reg [31:0] h0, h1, h2, h3, h4, h5, h6, h7;
    reg [6:0]  round_cnt;

    wire [31:0] s0_w = rotr32(w[1], 5'd7)   ^ rotr32(w[1], 5'd18)  ^ (w[1] >> 3);
    wire [31:0] s1_w = rotr32(w[14], 5'd17) ^ rotr32(w[14], 5'd19) ^ (w[14] >> 10);
    wire [31:0] w_next = w[0] + s0_w + w[9] + s1_w;
    wire [31:0] w_curr = (round_cnt < 7'd16) ? w[round_cnt[3:0]] : w_next;

    wire [31:0] S1    = rotr32(e, 5'd6) ^ rotr32(e, 5'd11) ^ rotr32(e, 5'd25);
    wire [31:0] ch    = (e & f) ^ ((~e) & g);
    wire [31:0] temp1 = h + S1 + ch + sha_k(round_cnt[5:0]) + w_curr;
    wire [31:0] S0    = rotr32(a, 5'd2) ^ rotr32(a, 5'd13) ^ rotr32(a, 5'd22);
    wire [31:0] maj   = (a & b) ^ (a & c) ^ (b & c);
    wire [31:0] temp2 = S0 + maj;

    integer k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_o    <= 1'b0;
            done_o    <= 1'b0;
            round_cnt <= 7'd0;
            digest_o  <= 256'd0;
            h0 <= 32'h6a09e667; h1 <= 32'hbb67ae85;
            h2 <= 32'h3c6ef372; h3 <= 32'ha54ff53a;
            h4 <= 32'h510e527f; h5 <= 32'h9b05688c;
            h6 <= 32'h1f83d9ab; h7 <= 32'h5be0cd19;
            a <= 32'd0; b <= 32'd0; c <= 32'd0; d <= 32'd0;
            e <= 32'd0; f <= 32'd0; g <= 32'd0; h <= 32'd0;
            for (k = 0; k < 16; k = k + 1) w[k] <= 32'd0;
        end else begin
            done_o <= 1'b0;
            if (start_i && !busy_o) begin
                busy_o    <= 1'b1;
                round_cnt <= 7'd0;
                h0 <= 32'h6a09e667; h1 <= 32'hbb67ae85;
                h2 <= 32'h3c6ef372; h3 <= 32'ha54ff53a;
                h4 <= 32'h510e527f; h5 <= 32'h9b05688c;
                h6 <= 32'h1f83d9ab; h7 <= 32'h5be0cd19;
                a <= 32'h6a09e667; b <= 32'hbb67ae85;
                c <= 32'h3c6ef372; d <= 32'ha54ff53a;
                e <= 32'h510e527f; f <= 32'h9b05688c;
                g <= 32'h1f83d9ab; h <= 32'h5be0cd19;
                for (k = 0; k < 16; k = k + 1) begin
                    w[k] <= block_i[511 - k*32 -: 32];
                end
            end else if (busy_o) begin
                if (round_cnt < 7'd64) begin
                    h <= g;
                    g <= f;
                    f <= e;
                    e <= d + temp1;
                    d <= c;
                    c <= b;
                    b <= a;
                    a <= temp1 + temp2;
                    if (round_cnt >= 7'd16) begin
                        for (k = 0; k < 15; k = k + 1) w[k] <= w[k+1];
                        w[15] <= w_next;
                    end
                    round_cnt <= round_cnt + 7'd1;
                end else begin
                    busy_o   <= 1'b0;
                    done_o   <= 1'b1;
                    digest_o <= {
                        h0 + a, h1 + b, h2 + c, h3 + d,
                        h4 + e, h5 + f, h6 + g, h7 + h
                    };
                end
            end
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Module 3: 256-Entry Ring-Buffer FIFO + Non-Blocking Black-Box DMA Controller
// ----------------------------------------------------------------------------
module blackbox_dma_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        log_trigger_i,   // Triggered on SR, Kill, or 25ms tick
    input  wire [31:0] dirty_bitmap_i,
    input  wire [4:0]  colony_id_i,
    input  wire [7:0]  sc_val_i,
    input  wire [4:0]  vn_state_i,
    input  wire [15:0] sensor_val_i,
    input  wire [15:0] trim_val_i,
    input  wire        qspi_ready_i,    // External FRAM QSPI ready
    output reg         qspi_wr_req_o,   // Non-blocking write request
    output reg  [63:0] qspi_wr_data_o,  // 64-bit Black-Box telemetry frame
    output reg         dirty_clear_o,   // Clears sticky dirty_bitmap
    output wire [255:0] sha_digest_o,
    output wire        sha_done_o,
    output wire [31:0] crc32_o,
    output wire [7:0]  fifo_count_o
);
    // 256-entry delayed ring buffer (64-bit per entry = 2KB local buffer)
    reg [63:0] ring_mem [0:255];
    reg [7:0]  wr_ptr;
    reg [7:0]  rd_ptr;
    reg [8:0]  entry_cnt;
    reg [31:0] timestamp_cnt;

    assign fifo_count_o = entry_cnt[7:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            timestamp_cnt <= 32'd0;
        end else begin
            timestamp_cnt <= timestamp_cnt + 32'd1;
        end
    end

    // Pack 64-bit event frame:
    // [63:48] timestamp[15:0] | [47:43] colony_id | [42:38] vn_state |
    // [37:30] sc_val | [29:16] sensor[13:0] | [15:0] dirty_bitmap[15:0]
    wire [63:0] packed_event = {
        timestamp_cnt[15:0],
        colony_id_i,
        vn_state_i,
        sc_val_i,
        sensor_val_i[13:0],
        dirty_bitmap_i[15:0]
    };

    // Streaming CRC32 over full 64-bit event frame (all 8 bytes)
    reg  [31:0] crc_reg;
    wire [31:0] crc_next;
    crc32_word64_step u_crc_step (
        .crc_in_i(crc_reg),
        .data_word_i(packed_event),
        .crc_out_o(crc_next)
    );
    assign crc32_o = ~crc_reg;

    // SHA-256 block builder (512-bit padded frame with dirty_bitmap + CRC32)
    reg         sha_start;
    wire        sha_busy;
    wire [511:0] sha_block = {
        packed_event,
        dirty_bitmap_i,
        crc32_o,
        trim_val_i,
        sensor_val_i,
        timestamp_cnt,
        320'h80000000_00000000_00000000_00000000_00000000_00000000_00000000_00000000_00000000_00000100
    };

    sha256_core_64 u_sha256 (
        .clk(clk),
        .rst_n(rst_n),
        .start_i(sha_start),
        .block_i(sha_block),
        .busy_o(sha_busy),
        .done_o(sha_done_o),
        .digest_o(sha_digest_o)
    );

    // Non-blocking FIFO write & DMA drain state machine
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr         <= 8'd0;
            rd_ptr         <= 8'd0;
            entry_cnt      <= 9'd0;
            crc_reg        <= 32'hFFFF_FFFF;
            sha_start      <= 1'b0;
            qspi_wr_req_o  <= 1'b0;
            qspi_wr_data_o <= 64'd0;
            dirty_clear_o  <= 1'b0;
        end else begin
            sha_start     <= 1'b0;
            qspi_wr_req_o <= 1'b0;
            dirty_clear_o <= 1'b0;

            // Push event into ring buffer (overwrites oldest if full -> non-blocking)
            if (log_trigger_i) begin
                ring_mem[wr_ptr] <= packed_event;
                wr_ptr           <= wr_ptr + 8'd1;
                crc_reg          <= crc_next;
                dirty_clear_o    <= 1'b1;
                if (entry_cnt < 9'd256) begin
                    entry_cnt <= entry_cnt + 9'd1;
                end else begin
                    rd_ptr <= rd_ptr + 8'd1; // Advance tail on ring wrap
                end
                if (!sha_busy) begin
                    sha_start <= 1'b1;
                end
            end

            // Drain ring buffer to external FRAM via QSPI whenever ready
            if ((entry_cnt > 9'd0) && qspi_ready_i && !qspi_wr_req_o) begin
                qspi_wr_data_o <= ring_mem[rd_ptr];
                qspi_wr_req_o  <= 1'b1;
                rd_ptr         <= rd_ptr + 8'd1;
                if (!log_trigger_i) begin
                    entry_cnt <= entry_cnt - 9'd1;
                end
            end
        end
    end
endmodule
