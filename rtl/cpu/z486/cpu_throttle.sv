// Modified by Umberto Parisi (rmonic79) for rm-FMTownsIIMX_MiSTer, 2026:
// this file differs from z486 by nand2mario (commit 53dc450,
// github.com/nand2mario/z486). Licensed, like the original, under the
// Apache License 2.0 (LICENSE and LICENSE-SCOPE.md in this folder).

// Fixed-clock architectural execution-rate controller. Memory and peripherals
// continue at clk speed while execution cycles accrue and repay rate debt.
//
// FM Towns: the clock and the targets are in THIRDS OF A MHZ, so that the
// 66.666667 MHz clock (200) and the 33.333 MHz model (100) are exact integers.
// speed_sel: 0 = full speed (66.67 MHz), 1 = 33.33, 2 = 25, 3 = 20, 4 = 16 MHz.
// The unit only has to be the same for CLOCK_RATE_MHZ and the targets: the
// controller works on their ratio (T/C of the issue cycles are active).
module cpu_throttle #(
    parameter logic [7:0] CLOCK_RATE_MHZ = 8'd200
)(
    input  logic       clk,
    input  logic       reset_n,
    input  logic [2:0] speed_sel,
    input  logic       active_cycle,
    output logic       hold,
    output logic       release_cycle,
    output logic       full_speed
);

logic [15:0] debt;
logic  [2:0] speed_r;
logic        release_r;

wire  [7:0] target_mhz = speed_r == 3'd1 ? 8'd100 :   // 33.33 MHz
                         speed_r == 3'd2 ? 8'd75  :   // 25 MHz
                         speed_r == 3'd3 ? 8'd60  :   // 20 MHz
                         speed_r == 3'd4 ? 8'd48  :   // 16 MHz
                                           8'd200;    // full speed
wire [15:0] target = {8'd0, target_mhz};
wire  [7:0] charge = CLOCK_RATE_MHZ - target_mhz;
wire [16:0] target_twice = {target, 1'b0};
wire [16:0] debt_sum = {1'b0, debt} + {9'd0, charge};
wire [15:0] debt_repaid = debt - target;
// The next debt, chosen first: charge saturated on an active cycle, repaid
// on a hold cycle. hold and release are then two comparisons on it instead
// of two on each candidate (the saturated sum compares as the raw one did:
// 16'hffff is >= target and never < 2*target, both below 401).
wire [15:0] debt_next = active_cycle ? (debt_sum[16] ? 16'hffff : debt_sum[15:0])
                                     : debt_repaid;
wire        hold_next = debt_next >= target;

assign full_speed = speed_r == 3'd0 || target_mhz >= CLOCK_RATE_MHZ;
assign release_cycle = release_r;

always_ff @(posedge clk) begin
    if (!reset_n) begin
        debt      <= 16'd0;
        speed_r   <= 3'd0;
        hold      <= 1'b0;
        release_r <= 1'b0;
    end else if (speed_sel != speed_r) begin
        debt      <= 16'd0;
        speed_r   <= speed_sel;
        hold      <= 1'b0;
        release_r <= 1'b0;
    end else if (full_speed) begin
        debt      <= 16'd0;
        hold      <= 1'b0;
        release_r <= 1'b0;
    end else if (active_cycle || hold) begin
        debt      <= debt_next;
        hold      <= hold_next;
        release_r <= hold_next && {1'b0, debt_next} < target_twice;
    end
end

endmodule
