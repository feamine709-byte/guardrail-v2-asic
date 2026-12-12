// ============================================================================
// File        : 02_clock_gate_tmr_ecc.v
// Project     : Hardware Guardrail ASIC V2.0
// Description : 1) Integrated Clock Gating (ICG) cell for per-colony power save.
//               2) 3x Triple Modular Redundancy (TMR) Voter for Layer-1 ROM.
//               3) Hamming (22,16) SECDED ECC Encoder & Decoder for shared SRAM.
// ============================================================================

`include "01_guardrail_params.vh"

// ----------------------------------------------------------------------------
// Module 1: Glitch-Free Behavioral Integrated Clock Gating (ICG) Cell
// Note: In 40nm LP tape-out, replace body with foundry standard cell ICG_X2.
// ----------------------------------------------------------------------------
module guardrail_icg (
    input  wire clk_in,
    input  wire enable_i,
    input  wire scan_test_en,
    output wire clk_out
);
    reg latch_en = 1'b0;

    always @(*) begin
        if (!clk_in) begin
            latch_en = enable_i | scan_test_en;
        end
    end

    assign clk_out = clk_in & latch_en;
endmodule

// ----------------------------------------------------------------------------
// Module 2: 3x Triple Modular Redundancy (TMR) Majority Voter (16-bit)
// Protects Layer-1 critical thresholds stored in 3x TMR 8KB ROM.
// ----------------------------------------------------------------------------
module tmr_voter_16 (
    input  wire [15:0] copy_a_i,
    input  wire [15:0] copy_b_i,
    input  wire [15:0] copy_c_i,
    output wire [15:0] voted_o,
    output wire        mismatch_flag_o
);
    // Bitwise majority: (A & B) | (B & C) | (A & C)
    assign voted_o = (copy_a_i & copy_b_i) |
                     (copy_b_i & copy_c_i) |
                     (copy_a_i & copy_c_i);

    // Flag any single-copy corruption for VN_TMR_RECOVER telemetry
    assign mismatch_flag_o = (copy_a_i != copy_b_i) ||
                             (copy_b_i != copy_c_i) ||
                             (copy_a_i != copy_c_i);
endmodule

// ----------------------------------------------------------------------------
// Module 3: 3x TMR 8KB Parameter ROM Behavioral Bank
// Stores hard-coded safety limits across 3 independent physical banks.
// ----------------------------------------------------------------------------
module tmr_param_rom (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [4:0]  colony_id_i,
    output reg  [15:0] safe_min_o,
    output reg  [15:0] safe_max_o,
    output reg  [15:0] target_nom_o,
    output wire        tmr_fault_o
);
    // 32 entries x 3 parameters x 3 redundant banks
    reg [15:0] rom_a_min [0:31];
    reg [15:0] rom_b_min [0:31];
    reg [15:0] rom_c_min [0:31];

    reg [15:0] rom_a_max [0:31];
    reg [15:0] rom_b_max [0:31];
    reg [15:0] rom_c_max [0:31];

    reg [15:0] rom_a_nom [0:31];
    reg [15:0] rom_b_nom [0:31];
    reg [15:0] rom_c_nom [0:31];

    integer idx;
    initial begin
        for (idx = 0; idx < 32; idx = idx + 1) begin
            // Default Q8.8 limits: min = 0.0, nom = 100.0 (0x6400), max = 115.0 (0x7300)
            rom_a_min[idx] = 16'h0000;
            rom_b_min[idx] = 16'h0000;
            rom_c_min[idx] = 16'h0000;

            rom_a_max[idx] = 16'h7300;
            rom_b_max[idx] = 16'h7300;
            rom_c_max[idx] = 16'h7300;

            rom_a_nom[idx] = 16'h6400;
            rom_b_nom[idx] = 16'h6400;
            rom_c_nom[idx] = 16'h6400;
        end
    end

    wire [15:0] v_min, v_max, v_nom;
    wire        f_min, f_max, f_nom;

    tmr_voter_16 u_vote_min (
        .copy_a_i(rom_a_min[colony_id_i]),
        .copy_b_i(rom_b_min[colony_id_i]),
        .copy_c_i(rom_c_min[colony_id_i]),
        .voted_o(v_min),
        .mismatch_flag_o(f_min)
    );

    tmr_voter_16 u_vote_max (
        .copy_a_i(rom_a_max[colony_id_i]),
        .copy_b_i(rom_b_max[colony_id_i]),
        .copy_c_i(rom_c_max[colony_id_i]),
        .voted_o(v_max),
        .mismatch_flag_o(f_max)
    );

    tmr_voter_16 u_vote_nom (
        .copy_a_i(rom_a_nom[colony_id_i]),
        .copy_b_i(rom_b_nom[colony_id_i]),
        .copy_c_i(rom_c_nom[colony_id_i]),
        .voted_o(v_nom),
        .mismatch_flag_o(f_nom)
    );

    assign tmr_fault_o = f_min | f_max | f_nom;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            safe_min_o   <= 16'h0000;
            safe_max_o   <= 16'h7300;
            target_nom_o <= 16'h6400;
        end else begin
            safe_min_o   <= v_min;
            safe_max_o   <= v_max;
            target_nom_o <= v_nom;
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Module 4: SECDED Hamming (22,16) ECC Encoder
// Adds 5 Hamming parity bits + 1 overall even-parity bit for double-error detect.
// ----------------------------------------------------------------------------
module ecc_secded_enc16 (
    input  wire [15:0] data_i,
    output wire [21:0] code_o
);
    wire p1, p2, p4, p8, p16, p_all;

    // Standard Hamming positions for 16 data bits mapped into [20:0]
    assign p1  = data_i[0] ^ data_i[1] ^ data_i[3] ^ data_i[4] ^
                 data_i[6] ^ data_i[8] ^ data_i[10] ^ data_i[11] ^
                 data_i[13] ^ data_i[15];
    assign p2  = data_i[0] ^ data_i[2] ^ data_i[3] ^ data_i[5] ^
                 data_i[6] ^ data_i[9] ^ data_i[10] ^ data_i[12] ^
                 data_i[13];
    assign p4  = data_i[1] ^ data_i[2] ^ data_i[3] ^ data_i[7] ^
                 data_i[8] ^ data_i[9] ^ data_i[10] ^ data_i[14] ^
                 data_i[15];
    assign p8  = data_i[4] ^ data_i[5] ^ data_i[6] ^ data_i[7] ^
                 data_i[8] ^ data_i[9] ^ data_i[10];
    assign p16 = data_i[11] ^ data_i[12] ^ data_i[13] ^ data_i[14] ^
                 data_i[15];

    assign p_all = (^data_i) ^ p1 ^ p2 ^ p4 ^ p8 ^ p16;

    // Layout: {p_all, p16, p8, p4, p2, p1, data_i[15:0]}
    assign code_o = {p_all, p16, p8, p4, p2, p1, data_i};
endmodule

// ----------------------------------------------------------------------------
// Module 5: SECDED Hamming (22,16) ECC Decoder & Corrector
// Corrects 1-bit errors in 0 cycles (combinational) and flags 2-bit errors.
// ----------------------------------------------------------------------------
module ecc_secded_dec16 (
    input  wire [21:0] code_i,
    output reg  [15:0] data_o,
    output wire        single_err_o,
    output wire        double_err_o
);
    wire [15:0] d = code_i[15:0];
    wire p1_in   = code_i[16];
    wire p2_in   = code_i[17];
    wire p4_in   = code_i[18];
    wire p8_in   = code_i[19];
    wire p16_in  = code_i[20];
    wire pall_in = code_i[21];

    wire s1, s2, s4, s8, s16, overall_par;
    wire [4:0] syndrome;

    assign s1  = p1_in  ^ d[0] ^ d[1] ^ d[3] ^ d[4] ^ d[6] ^ d[8] ^
                 d[10] ^ d[11] ^ d[13] ^ d[15];
    assign s2  = p2_in  ^ d[0] ^ d[2] ^ d[3] ^ d[5] ^ d[6] ^ d[9] ^
                 d[10] ^ d[12] ^ d[13];
    assign s4  = p4_in  ^ d[1] ^ d[2] ^ d[3] ^ d[7] ^ d[8] ^ d[9] ^
                 d[10] ^ d[14] ^ d[15];
    assign s8  = p8_in  ^ d[4] ^ d[5] ^ d[6] ^ d[7] ^ d[8] ^ d[9] ^
                 d[10];
    assign s16 = p16_in ^ d[11] ^ d[12] ^ d[13] ^ d[14] ^ d[15];

    assign syndrome    = {s16, s8, s4, s2, s1};
    assign overall_par = (^code_i);

    assign single_err_o = (syndrome != 5'd0) && overall_par;
    assign double_err_o = (syndrome != 5'd0) && !overall_par;

    always @(*) begin
        data_o = d;
        if (single_err_o) begin
            case (syndrome)
                5'd3 : data_o[0]  = ~d[0];
                5'd5 : data_o[1]  = ~d[1];
                5'd6 : data_o[2]  = ~d[2];
                5'd7 : data_o[3]  = ~d[3];
                5'd9 : data_o[4]  = ~d[4];
                5'd10 : data_o[5]  = ~d[5];
                5'd11 : data_o[6]  = ~d[6];
                5'd12 : data_o[7]  = ~d[7];
                5'd13 : data_o[8]  = ~d[8];
                5'd14 : data_o[9]  = ~d[9];
                5'd15 : data_o[10] = ~d[10];
                5'd17 : data_o[11] = ~d[11];
                5'd18 : data_o[12] = ~d[12];
                5'd19 : data_o[13] = ~d[13];
                5'd20 : data_o[14] = ~d[14];
                5'd21 : data_o[15] = ~d[15];
                default: data_o = d; // Error was in parity bit itself
            endcase
        end
    end
endmodule
