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
//  "Sifter" register (control of the video output): 0x0448 index, 0x044A data.
//
//  From the original VHDL, same ports.
//
//  Compared with the reference, crtc.cpp:
//  - reset values {0x15, 0x08, 0, 0} and index 0 (lines 218-223);
//  - write: index = data & 3, data into sifter[index] (lines 856-859);
//  - read: 0x448 = index, 0x44A = sifter[index] (lines 1465-1470);
//  - single page = bit 4 of sifter[0] at zero (lines 352-355);
//  - pages shown, computed when sifter[0] is written (lines 860-872):
//      single page: page 0 = bit 3, page 1 off;
//      two pages:   page 0 = bit 0, page 1 = bit 2.
//    The reference computes them at the time of the write with the value just
//    written; here they are combinational on the same register, so they always
//    hold the same thing. At reset (0x15, two pages) both are on, as
//    showPage0448 = {true, true} at line 243.
//  It matches.
//
//  The outputs CLMODE, YS and YM are not used by the top; PMODE, PLT and PR1
//  are.
//============================================================================

module VIDCREG
(
	input            cs,
	input            addr,
	input            wr,
	input      [7:0] wdat,
	input            rd,
	output     [7:0] odat,
	output           doe,

	output     [3:0] CLMODE,
	output           PMODE,

	output     [1:0] PLT,
	output           YS,
	output           YM,
	output           PR1,

	output           single_page,
	output           priority_page,
	output           showpage0,
	output           showpage1,

	input            clk,
	input            rstn
);

reg [1:0] siftaddr;
reg [7:0] sifter [0:3];

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		siftaddr  <= 2'd0;
		sifter[0] <= 8'h15;
		sifter[1] <= 8'h08;
		sifter[2] <= 8'h00;
		sifter[3] <= 8'h00;
	end
	else if(cs && wr) begin
		if(!addr) siftaddr         <= wdat[1:0];
		else      sifter[siftaddr] <= wdat;
	end
end

wire sp = ~sifter[0][4];

assign single_page   = sp;
assign priority_page = sifter[1][0];
assign showpage0     = sp ? sifter[0][3] : sifter[0][0];
assign showpage1     = sp ? 1'b0         : sifter[0][2];

assign CLMODE = sifter[0][3:0];
assign PMODE  = sifter[0][4];
assign PLT    = sifter[1][5:4];
assign YS     = sifter[1][3];
assign YM     = sifter[1][2];
assign PR1    = sifter[1][0];

assign odat = addr ? sifter[siftaddr] : {6'b000000, siftaddr};
assign doe  = cs & rd;

endmodule
