// SPDX-License-Identifier: GPL-3.0-or-later
/*  This file is part of rm-FMTownsIIMX_MiSTer.

    rm-FMTownsIIMX_MiSTer is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    rm-FMTownsIIMX_MiSTer is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with rm-FMTownsIIMX_MiSTer.  If not, see <http://www.gnu.org/licenses/>.

    Author: Umberto Parisi (rmonic79), derived from the FM Towns VHDL of puu (fpga8801.seesaa.net)
    Version: 1.0
    Date: 2026

*/

//============================================================================
// PATRAM -- the sprite RAM (0x20000 bytes) with three fast read ports.
//
// From the original VHDL, ports identical name by name and in the same order.
//
// The memory is one, seen in three ways:
//   lane[0..3] all 32768 dwords, one dual-port block per byte (see THE
//              PATTERN RAM below): it is the real memory, and it is read back
//              from here
//   IRAM0..7   copy of the first 8 KB: the sprite entries, four words per
//              index, served to the `index` port in one go
//   CRAM0..3   copy of the next 8 KB: the colour table, served to the
//              `ctno`/`cno` port
// The copies exist because the sprite engine must read entry and colour
// while the CPU writes: they are separate ports, not a second bank.
//
// Downstream: `sprite_engine` reads both the index port and the pattern port.
//============================================================================

module PATRAM
(
	input      [14:0] addr,
	input       [2:0] blen,
	input             rd,
	input             wr,
	input       [3:0] bsel,
	output     [31:0] rdat,
	output reg        rval,
	input      [31:0] wdat,

	input       [9:0] index,
	output     [15:0] posX,
	output     [15:0] posY,
	output     [15:0] attr,
	output     [15:0] ctable,

	input       [7:0] ctno,
	input       [3:0] cno,
	output     [15:0] palout,

	input      [14:0] paddr,
	output     [31:0] pdat,

	input             clk,
	input             vclk,
	input             rstn
);

reg [7:0] IRAM0 [0:1023];
reg [7:0] IRAM1 [0:1023];
reg [7:0] IRAM2 [0:1023];
reg [7:0] IRAM3 [0:1023];
reg [7:0] IRAM4 [0:1023];
reg [7:0] IRAM5 [0:1023];
reg [7:0] IRAM6 [0:1023];
reg [7:0] IRAM7 [0:1023];

reg [7:0] CRAM0 [0:2047];
reg [7:0] CRAM1 [0:2047];
reg [7:0] CRAM2 [0:2047];
reg [7:0] CRAM3 [0:2047];

localparam [1:0] ST_IDLE = 2'd0, ST_READ = 2'd1, ST_WRITE = 2'd2;

reg  [2:0] bcount;
reg [14:0] iaddr;
reg [10:0] icaddr;
reg        csel;
reg  [1:0] state;

wire [11:0] caddr = {ctno, cno};

//----------------------------------------------------------------------------
// RESET RELEASE, SYNCHRONISED PER DOMAIN.
// The module has logic on clk and on vclk but one reset port, which comes
// from yet another domain. The assertion stays asynchronous and immediate; the
// RELEASE is taken again by two flip-flops in the right domain, otherwise the
// registers of the two sides leave reset at unrelated moments.
//----------------------------------------------------------------------------
/* verilator lint_off SYNCASYNCNET */
reg [1:0] rstn_clk_sr, rstn_v_sr;
always @(posedge clk or negedge rstn) begin
	if(!rstn) rstn_clk_sr <= 2'b00;
	else      rstn_clk_sr <= {rstn_clk_sr[0], 1'b1};
end
always @(posedge vclk or negedge rstn) begin
	if(!rstn) rstn_v_sr <= 2'b00;
	else      rstn_v_sr <= {rstn_v_sr[0], 1'b1};
end
wire rstn_clk = rstn_clk_sr[1];
wire rstn_v   = rstn_v_sr[1];
/* verilator lint_on SYNCASYNCNET */

//----------------------------------------------------------------------------
// Fast read ports (vclk domain)
//----------------------------------------------------------------------------
// The index and pattern ports read the arrays as `q <= RAM[addr]`, the address
// taken at the edge and the data out in the clock after, as pcache in
// sprite_engine.sv. Before, a registered address indexed the array outside
// the clock: Quartus kept that register as the M10K address register, but had
// to add a bypass (write address compare and data mux) to every copy so that
// a read of the byte written in the same clock still saw the new value, as
// the array did. The data arrives in the same clock as before; only a read of
// the very byte written in that clock now returns the old value.
always @(posedge vclk or negedge rstn_v) begin
	if(!rstn_v) begin
		icaddr <= 11'd0;
		csel   <= 1'b0;
	end
	else begin
		icaddr <= caddr[11:1];
		csel   <= caddr[0];
	end
end

reg [7:0] ir0_q, ir1_q, ir2_q, ir3_q, ir4_q, ir5_q, ir6_q, ir7_q;

always @(posedge vclk) begin
	ir0_q <= IRAM0[index];
	ir1_q <= IRAM1[index];
	ir2_q <= IRAM2[index];
	ir3_q <= IRAM3[index];
	ir4_q <= IRAM4[index];
	ir5_q <= IRAM5[index];
	ir6_q <= IRAM6[index];
	ir7_q <= IRAM7[index];
end

assign posX   = {ir1_q, ir0_q};
assign posY   = {ir3_q, ir2_q};
assign attr   = {ir5_q, ir4_q};
assign ctable = {ir7_q, ir6_q};

assign palout = csel ? {CRAM3[icaddr], CRAM2[icaddr]}
                     : {CRAM1[icaddr], CRAM0[icaddr]};


//----------------------------------------------------------------------------
// Write port (clk domain), with burst
//----------------------------------------------------------------------------
reg [14:0] waddr;
reg [14:0] xaddr;
reg  [9:0] wiaddr;
reg [10:0] wcaddr;

// The write always goes to PRAM, and also to the fast copy of its area:
// below 2048 dwords are the entries (IRAM), from 2048 to 4095 the colour
// table (CRAM).
task automatic write_copies(input [14:0] wa, input [14:0] xa);
	begin
		if(wa < 15'd2048) begin
			wiaddr = xa[10:1];
			if(!xa[0]) begin
				if(bsel[0]) IRAM0[wiaddr] <= wdat[7:0];
				if(bsel[1]) IRAM1[wiaddr] <= wdat[15:8];
				if(bsel[2]) IRAM2[wiaddr] <= wdat[23:16];
				if(bsel[3]) IRAM3[wiaddr] <= wdat[31:24];
			end
			else begin
				if(bsel[0]) IRAM4[wiaddr] <= wdat[7:0];
				if(bsel[1]) IRAM5[wiaddr] <= wdat[15:8];
				if(bsel[2]) IRAM6[wiaddr] <= wdat[23:16];
				if(bsel[3]) IRAM7[wiaddr] <= wdat[31:24];
			end
		end
		else if(wa < 15'd4096) begin
			// DEFECT FIXED. The original computed wcaddr and then wrote the
			// colour table using **wiaddr**, which is NOT assigned in this
			// branch: it kept the index of the previous write in the entry
			// area. The sprite palette therefore ended at wrong addresses --
			// wrong colours, or never written. Now wcaddr is used, which is
			// the right index and matches the read port
			// (icaddr = caddr>>1, csel = caddr&1).
			wcaddr = xa[10:0];
			if(bsel[0]) CRAM0[wcaddr] <= wdat[7:0];
			if(bsel[1]) CRAM1[wcaddr] <= wdat[15:8];
			if(bsel[2]) CRAM2[wcaddr] <= wdat[23:16];
			if(bsel[3]) CRAM3[wcaddr] <= wdat[31:24];
		end
	end
endtask

// Avalon bursts:
// a write burst keeps `wr` high on EVERY beat with the address fixed at the
// first word; a read burst is one `rd` cycle followed by `blen` data beats.
//
// Two defects fixed here:
//  - write: every beat re-entered the `if(wr)` branch and wrote at `addr`, so
//    the second beat of a misaligned dword/word overwrote the first word
//    instead of going to addr+1. Now `wleft` counts the beats still due: a
//    beat with wleft==0 starts a burst at `addr`, the next ones go to
//    waddr_n (single DMA beats back to back each start their own burst).
//  - read: iaddr advanced on the cycle of the first rval, so a burst returned
//    a+1, a+2, a+3, a+3. Now rval rises together with iaddr=addr and the
//    address steps only between beats: a, a+1, a+2, a+3.
reg  [2:0] wleft;
reg [14:0] waddr_n;
// address of a write beat: addr at the first beat of a burst, then the next one
wire [14:0] waddr_c = (wleft == 3'd0) ? addr : waddr_n;

always @(posedge clk or negedge rstn_clk) begin
	if(!rstn_clk) begin
		iaddr   <= 15'd0;
		state   <= ST_IDLE;
		bcount  <= 3'd0;
		xaddr   <= 15'd0;
		wleft   <= 3'd0;
		waddr_n <= 15'd0;
		rval    <= 1'b0;
	end
	else begin
		rval <= 1'b0;
		if(wr) begin
			waddr = waddr_c;
			write_copies(waddr, waddr);
			xaddr   <= waddr;
			waddr_n <= waddr + 15'd1;
			if(wleft == 3'd0) wleft <= (blen > 3'd1) ? blen - 3'd1 : 3'd0;
			else              wleft <= wleft - 3'd1;
			state <= ST_WRITE;
		end
		else if(rd) begin
			state  <= ST_READ;
			bcount <= blen;
			iaddr  <= addr;
			rval   <= 1'b1;
		end
		else if(state == ST_READ && bcount > 3'd1) begin
			bcount <= bcount - 3'd1;
			iaddr  <= iaddr + 15'd1;
			rval   <= 1'b1;
		end
		else state <= ST_IDLE;
	end
end

// The CPU port reads the pattern RAM with the address iaddr takes at this edge,
// the branches of the machine above in their order: the data is on rdat
// together with rval, in the clock after, as before. During a write iaddr
// holds and rval falls, so the word written in that clock is never the one
// read back.
wire [14:0] iaddr_n = wr                                  ? iaddr :
                      rd                                  ? addr  :
                      (state == ST_READ && bcount > 3'd1) ? iaddr + 15'd1 : iaddr;

//----------------------------------------------------------------------------
// THE PATTERN RAM: one dual-port M10K block per byte lane, on one clock.
// It has three accesses, the CPU write, the CPU read and the pattern read of
// sprite_engine, and a block has two ports: written as arrays, Quartus kept
// every lane twice (PRAM*_rtl_0 and _rtl_1 in the fit report, 256 M10K for
// 128 KB). A write and a read of the CPU never fall in the same clock: the
// machine above takes wr first, and rval is low in the clock after a write,
// so the data of port A in a write clock is never taken (the CPU and the DMA
// read rdat only with rval: z486_towns.sv avm_readdatavalid, dmac.sv mrval).
// So they share port A, the address being the write address while wr is high
// and iaddr_n otherwise, and port B is the pattern port. Both ports take the
// address at the edge and give the data in the clock after, as the arrays
// did. Port B runs on clk: vclk and clk are both clk_sys (FmTowns.sv,
// ".ramclk(clk_sys)"), and on one clock a pattern read of the byte written in
// the same clock returns the old value (mixed ports OLD_DATA), as before. No
// write while the clk side is in reset, as before. Parameters of a dual-port
// altsyncram, without the port A register settings that the altsyncram of
// Quartus 17.0 does not have (port A always runs on clock0); power-up
// content zero as the arrays (dpram.v).
//----------------------------------------------------------------------------
wire [14:0] aaddr = wr ? waddr_c : iaddr_n;
wire [31:0] qa, qb;

genvar gl;
generate
	for(gl = 0; gl < 4; gl = gl + 1) begin : lane
		/* verilator lint_off PINMISSING */
		altsyncram #(
			.address_reg_b("CLOCK0"),
			.clock_enable_input_a("BYPASS"),
			.clock_enable_input_b("BYPASS"),
			.clock_enable_output_a("BYPASS"),
			.clock_enable_output_b("BYPASS"),
			.indata_reg_b("CLOCK0"),
			.intended_device_family("Cyclone V"),
			.lpm_type("altsyncram"),
			.numwords_a(32768),
			.numwords_b(32768),
			.operation_mode("BIDIR_DUAL_PORT"),
			.outdata_aclr_a("NONE"),
			.outdata_aclr_b("NONE"),
			.outdata_reg_a("UNREGISTERED"),
			.outdata_reg_b("UNREGISTERED"),
			.power_up_uninitialized("FALSE"),
			.ram_block_type("M10K"),
			.read_during_write_mode_port_a("NEW_DATA_NO_NBE_READ"),
			.read_during_write_mode_port_b("NEW_DATA_NO_NBE_READ"),
			.read_during_write_mode_mixed_ports("OLD_DATA"),
			.width_a(8),
			.width_b(8),
			.widthad_a(15),
			.widthad_b(15),
			.width_byteena_a(1),
			.width_byteena_b(1),
			.wrcontrol_wraddress_reg_b("CLOCK0")
		) ram (
			.clock0(clk),
			.address_a(aaddr),
			.address_b(paddr),
			.data_a(wdat[gl*8 +: 8]),
			.data_b(8'd0),
			.wren_a(wr & bsel[gl] & rstn_clk),
			.wren_b(1'b0),
			.q_a(qa[gl*8 +: 8]),
			.q_b(qb[gl*8 +: 8]),
			.aclr0(1'b0),
			.aclr1(1'b0),
			.addressstall_a(1'b0),
			.addressstall_b(1'b0),
			.byteena_a(1'b1),
			.byteena_b(1'b1),
			.clocken0(1'b1),
			.clocken1(1'b1),
			.clocken2(1'b1),
			.clocken3(1'b1),
			.eccstatus(),
			.rden_a(1'b1),
			.rden_b(1'b1)
		);
		/* verilator lint_on PINMISSING */
	end
endgenerate

assign rdat = qa;
assign pdat = qb;

endmodule
