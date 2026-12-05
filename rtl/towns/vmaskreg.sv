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
//  Write mask of the native VRAM: ports 0x0458 (which word) and 0x045A/0x045B
//  (the two bytes of the chosen word).
//
//  From the original VHDL, same ports.
//
//  Compared with the reference, physmem.cpp:118-139 (write) and 243-248
//  (read). The mask has 32 bits; the latch picks the low (0) or high (1)
//  word, and the two data bytes write that word:
//      latch 0: 0x45A -> bits 7:0,   0x45B -> bits 15:8
//      latch 1: 0x45A -> bits 23:16, 0x45B -> bits 31:24
//  Reads: 0x458 = latch, 0x45A/0x45B = the two bytes of the chosen word.
//  At power-up the mask is all ones (physmem.h:381). It matches.
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: the latch of 0x0458 has ONE bit, not two.
//
//  The original kept bits 1:0 and with latch 2 or 3 ignored the data writes.
//  The reference keeps only bit 0, and says so (physmem.cpp:119):
//      state.nativeVRAMMaskRegisterLatch=data&1; // [2] pp.112 suggests lower
//      2 bits are effectve, but actually just 1.
//  So latch 2 behaves as 0 and latch 3 as 1, and the read back of 0x0458
//  returns only bit 0.
//  ----------------------------------------------------------------------
//
//  `mbsel` tells which bytes of the mask are not zero: memorymap uses it to
//  drop the masked bytes from the VRAM writes (byteen & vrammsel).
//============================================================================

module vmaskreg
(
	input             cs,
	input             wr,
	input             rd,
	input       [3:0] bsel,
	output     [31:0] rdat,
	input      [31:0] wdat,
	output            doe,

	output      [3:0] mbsel,
	output     [31:0] mask,

	input             clk,
	input             rstn
);

reg [31:0] mbuf;
reg        asel;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		mbuf <= 32'hFFFFFFFF;
		asel <= 1'b0;
	end
	else if(cs && wr) begin
		if(bsel[0]) asel <= wdat[0];
		if(bsel[2]) begin
			if(!asel) mbuf[7:0]   <= wdat[23:16];
			else      mbuf[23:16] <= wdat[23:16];
		end
		if(bsel[3]) begin
			if(!asel) mbuf[15:8]  <= wdat[31:24];
			else      mbuf[31:24] <= wdat[31:24];
		end
	end
end

assign mbsel[0] = (mbuf[7:0]   != 8'h00);
assign mbsel[1] = (mbuf[15:8]  != 8'h00);
assign mbsel[2] = (mbuf[23:16] != 8'h00);
assign mbsel[3] = (mbuf[31:24] != 8'h00);

assign mask = mbuf;

assign doe  = cs & rd;
assign rdat = {(asel ? mbuf[31:16] : mbuf[15:0]), 15'h0000, asel};

endmodule
