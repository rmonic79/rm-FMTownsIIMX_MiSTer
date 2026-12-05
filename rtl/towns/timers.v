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

    Author: Umberto Parisi (rmonic79)
    Version: 1.0
    Date: 2026

*/

//============================================================================
// timers.v -- the three timing blocks outside the PTC:
//   freecount  free running counter read at 0x26
//   timerint   flags and enables of the PTC0 interrupts (0x60)
//   inttim2    interval timer with its own interrupt
//
// From the original VHDL (freecount, timerint, inttim2).
//
// It is VERILOG-2001, not SystemVerilog, for one reason: two of these modules
// have a port named `int`, a RESERVED WORD in SystemVerilog. Inside there is
// not one construct beyond Verilog-2001. Ports identical name by name and in
// the same order as the original.
//
// freecount is the most delicate of the three: the delay routine of the ROM
// (FC00:2ED2 = @1FEED2) is an "in ax,0x26" in a loop until the counter has
// advanced enough, and it is called INSIDE the CD wait loops (@1FDB7F and
// @1FDC0D). If that counter stopped, the BIOS would never leave those waits.
//============================================================================

//----------------------------------------------------------------------------
// freecount -- 16-bit free running counter, one step per sft pulse
//----------------------------------------------------------------------------
module freecount
(
	input             cs,
	input             rd,
	output     [15:0] odat,
	output            doe,

	input             sft,
	input             clk,
	input             rstn
);

reg [15:0] counter;

always @(posedge clk or negedge rstn) begin
	if(!rstn)     counter <= 16'd0;
	else if(sft)  counter <= counter + 16'd1;
end

assign odat = counter;
assign doe  = (cs && rd);

endmodule


//----------------------------------------------------------------------------
// timerint -- flags and enables of the interrupts of channels 0 and 1 of PTC0
//----------------------------------------------------------------------------
module timerint
(
	input            cs,
	input            rd,
	input            wr,
	output     [7:0] rddat,
	input      [7:0] wrdat,
	output           doe,
	output           int,
	output           snden,

	input            tout0,
	input            tout1,

	// read pulse of port 0x42 (counter of channel 1): it is what clears
	// TMOUT[1] in Tsugaru (timer.cpp:353).
	input            rdt1,
	// write strobe of port 0x42: in Tsugaru writing the channel 1 counter
	// clears TMOUT[1] too (timer.cpp:295-298). Without it a new wait started
	// on channel 1 found the flag of the previous one still up and ended at
	// once, or kept IRQ0 asserted.
	input            wrt1,

	input            clk,
	input            rstn
);

reg [1:0] inten;
reg       sndenb;
reg       int0, ltout0;
// Tsugaru's TMOUT[1] is a FLAG, not the level of the counter output: it rises
// on the RISING edge of OUT (timer.h:126-131, as channel 0) and clears ONLY
// on a read of port 0x42 (timer.cpp:353).
// Using raw tout1 was wrong: in mode 3 the output is a square wave, and with
// the PIC in level trigger -- as the ROM programs it -- the IRQ would have
// stayed asserted for half a period and come back right after every EOI.
reg       int1, ltout1;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		inten  <= 2'b00;
		sndenb <= 1'b0;
		int0   <= 1'b0; ltout0 <= 1'b0;
		int1   <= 1'b0; ltout1 <= 1'b0;
	end
	else begin
		if(cs && wr) begin
			inten  <= wrdat[1:0];
			sndenb <= wrdat[2];
			if(wrdat[7]) int0 <= 1'b0;
		end

		if(tout0 && !ltout0) int0 <= 1'b1;
		ltout0 <= tout0;

		if(tout1 && !ltout1) int1 <= 1'b1;
		ltout1 <= tout1;

		// the read wins over the edge, as in Tsugaru: first read, then clear
		if(rdt1) int1 <= 1'b0;
		// and so does the write (timer.cpp:295-298)
		if(wrt1) int1 <= 1'b0;
	end
end

assign snden = sndenb;
assign int   = (int1 && inten[1]) ? 1'b1 :
               (int0 && inten[0]) ? 1'b1 : 1'b0;
assign rddat = {3'b000, sndenb, inten, int1, int0};
assign doe   = (cs && rd);

endmodule


//----------------------------------------------------------------------------
// inttim2 -- interval timer: reloads from timval and raises int at terminal count
//----------------------------------------------------------------------------
module inttim2
(
	input             cs,
	input             rd,
	input             wr,
	input       [3:0] bsel,
	output     [31:0] rdat,
	input      [31:0] wdat,
	output            doe,
	output            int,

	input             sft,

	input             clk,
	input             rstn
);

reg [15:0] timval;
reg [15:0] count;
reg        enable;
reg        intb;
reg        ov;
reg        vwrite;
reg        lread;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		timval <= 16'd0;
		enable <= 1'b0;
		vwrite <= 1'b0;
	end
	else begin
		vwrite <= 1'b0;
		if(cs && wr) begin
			if(bsel[0]) enable <= ~wdat[7];
			if(bsel[2]) begin timval[7:0]  <= wdat[23:16]; vwrite <= 1'b1; end
			if(bsel[3]) begin timval[15:8] <= wdat[31:24]; vwrite <= 1'b1; end
		end
	end
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		count <= 16'd0;
		intb  <= 1'b0;
		ov    <= 1'b0;
		lread <= 1'b0;
	end
	else begin
		// The chain is by priority, not parallel, on purpose: the read takes
		// the cycle and the count skips. The access signal stays high two or
		// three cycles (iocont), so at most those cycles are lost -- and sft is
		// much slower, so no counting step is lost.
		if(vwrite)                       count <= timval;
		else if(cs && rd && bsel[0])     lread <= 1'b1;
		else if(lread) begin
			lread <= 1'b0;
			intb  <= 1'b0;
			ov    <= 1'b0;
		end
		else if(enable && sft) begin
			if(count == 16'h0001) begin
				intb <= 1'b1;
				if(intb) ov <= 1'b1;	// expired again before the read
				count <= timval;
			end
			else count <= count - 16'd1;
		end
	end
end

assign int  = intb;
assign rdat = {timval, 8'h00, enable, intb, ov, 5'b00000};
assign doe  = (cs && rd);

endmodule
