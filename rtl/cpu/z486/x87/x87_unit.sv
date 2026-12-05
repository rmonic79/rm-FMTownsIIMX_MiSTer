// Modified by Umberto Parisi (rmonic79) for rm-FMTownsIIMX_MiSTer, 2026:
// this file differs from z486 by nand2mario (commit 53dc450,
// github.com/nand2mario/z486). Licensed, like the original, under the
// Apache License 2.0 (LICENSE and LICENSE-SCOPE.md in this folder).

// CPU-facing x87 adapter. In z486 it owns the 386-compatible port bridge and
// the direct m32 demand-read transport; paging/cache arbitration remains in
// z486. Here the bridge is not present (see below).
module x87_unit #(
    parameter ENABLE_X87 = 0
)(
    input  logic        clk,
    input  logic        reset_n,

    input  logic        req_valid,          // Paging presents an x87 I/O cycle.
    input  logic        req_data_port,      // 0=f8 command/status; 1=fc operand data.
    input  logic        req_write,          // Direction of the CPU-side cycle.
    input  logic [3:0]  req_be,
    input  logic [31:0] req_wdata,
    output logic        req_accepted,       // Bridge captured the request.
    output logic        req_complete,       // Bridge completed the protocol action.
    output logic        req_read_complete,
    output logic [31:0] req_rdata,

    input  logic        direct_launch,      // Instruction issue checks the m32 overlay.
    input  logic        direct_candidate,   // Recipe is an eligible m32 x87 form.
    input  logic        direct_allowed,     // CR0 and runtime policy permit x87 use.
    input  logic [10:0] direct_fop,         // FOP paired with the direct operand.
    output logic        direct_active,      // One direct transport owns instruction issue.
    output logic        direct_mem_req,     // Launch fault-checked demand read through paging.
    output logic        direct_stall,       // Hold retirement until control accepts the operand.

    input  logic        mem_accepted,
    input  logic [1:0]  mem_addr_low,
    input  logic        mem_read_complete,
    input  logic        mem_servicing,
    input  logic [31:0] mem_rdata,
    input  logic [31:0] split_rdata,
    input  logic        cancel,             // Fault, interrupt, or frontend squash.

    output logic        busy_n,
    output logic        pereq,
    output logic        error_n,
    output logic [31:0] debug_state
);

logic        queue_safe;           // Masked-exception mode permits one queued command.
logic        direct_ready;         // In z486, x87_control can take the FOP/data pair; here 0.
logic        direct_issued_r;      // Demand read has crossed the paging handshake.
logic        direct_crossing_r;    // Dword spans two naturally aligned memory words.
logic        direct_data_valid_r;  // Complete fault-checked operand is buffered.
logic [31:0] direct_data_r;        // Buffered direct m32 operand.
wire         direct_valid = direct_active && direct_data_valid_r;
wire         direct_release = direct_valid && direct_ready;

assign direct_mem_req = direct_active && !direct_issued_r && !direct_data_valid_r;
assign direct_stall = direct_active && !direct_release;

// This release of the core has no x87 coprocessor. The outputs are those
// of the original with ENABLE_X87 0: the CPU sees no coprocessor (BUSY#
// and ERROR# inactive, no PEREQ) and no coprocessor cycle is accepted.
assign req_accepted = 1'b0;
assign req_complete = 1'b0;
assign req_read_complete = 1'b0;
assign req_rdata = 32'h0;
assign busy_n = 1'b1;
assign pereq = 1'b0;
assign error_n = 1'b1;
assign queue_safe = 1'b0;
assign direct_ready = 1'b0;
assign debug_state = 32'h8000_0000;

always_ff @(posedge clk) begin
    if (!reset_n) begin
        direct_active       <= 1'b0;
        direct_issued_r     <= 1'b0;
        direct_crossing_r   <= 1'b0;
        direct_data_valid_r <= 1'b0;
        direct_data_r       <= 32'h0;
    end else begin
        if (direct_release) begin
            direct_active       <= 1'b0;
            direct_issued_r     <= 1'b0;
            direct_data_valid_r <= 1'b0;
        end

        if (direct_launch) begin
            direct_active       <= ENABLE_X87 && direct_candidate &&
                                 direct_allowed && queue_safe;
            direct_issued_r     <= 1'b0;
            direct_crossing_r   <= 1'b0;
            direct_data_valid_r <= 1'b0;
        end

        if (direct_mem_req && mem_accepted) begin
            direct_issued_r   <= 1'b1;
            direct_crossing_r <= mem_addr_low != 2'b00;
        end

        if (direct_issued_r && !direct_crossing_r && mem_read_complete) begin
            direct_data_r       <= mem_rdata;
            direct_data_valid_r <= 1'b1;
        end else if (direct_issued_r && direct_crossing_r && !mem_servicing) begin
            direct_data_r       <= split_rdata;
            direct_data_valid_r <= 1'b1;
        end

        if (cancel) begin
            direct_active       <= 1'b0;
            direct_issued_r     <= 1'b0;
            direct_data_valid_r <= 1'b0;
        end
    end
end

endmodule
