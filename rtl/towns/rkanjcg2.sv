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
//  Row register of the kanji generator: 0xCFF9C-0xCFF9F in memory,
//  0xFF9C-0xFF9F in I/O (TOWNSIO_KANJI_CG_ROW = 0xFF9E, databook p.803).
//
//  From the original VHDL, same ports.
//
//  Read: 0x9C-0x9D the current JIS code, 0x9E the row, 0x9F zero.
//  Write of byte 0x9E: sets the row (sline, with the lineset pulse).
//  Code and row come from rkanjcg and the row written goes back there.
//
//  Neither Tsugaru nor MAME implements this register (Tsugaru only names it in
//  townsdef.h), so there is no behaviour to copy. In the original top the
//  three row ports of rkanjcg were NOT connected, and the register read a
//  signal never driven: fixed in rkanjcg.sv and in the top.
//============================================================================

module rkanjcg2
(
	input             mcs,
	input       [3:0] mbsel,
	input             mrd,
	input             mwr,
	output     [31:0] mrdat,
	input      [31:0] mwdat,
	output            mrval,

	input             iocs,
	input       [3:0] iobsel,
	input             iord,
	input             iowr,
	output     [31:0] iordat,
	input      [31:0] iowdat,
	output            iodoe,

	input      [15:0] kjcode,
	input       [3:0] cline,
	output reg  [3:0] sline,
	output reg        lineset,

	input             clk,
	input             rstn
);

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		sline   <= 4'h0;
		lineset <= 1'b0;
	end
	else begin
		lineset <= 1'b0;
		if(mcs && mwr && mbsel[2]) begin
			sline   <= mwdat[19:16];
			lineset <= 1'b1;
		end
		else if(iocs && iowr && iobsel[2]) begin
			sline   <= iowdat[19:16];
			lineset <= 1'b1;
		end
	end
end

assign mrdat  = {12'h000, cline, kjcode};
assign iordat = {12'h000, cline, kjcode};
assign mrval  = mcs & mrd;
assign iodoe  = iocs & iord;

endmodule
