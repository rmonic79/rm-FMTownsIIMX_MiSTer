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
//  Port 0x05EC (TOWNSIO_FASTMODE).
//
//  From the original VHDL, same ports.
//
//  Behaviour: on write bit 0 turns HISPEED on only if HSPDEN is low; on read
//  bit 7 = HSPDEN, bit 0 = HISPEED. In the top HSPDEN is tied to 1 and HISPEED
//  is unconnected, so the port always reads 0x80.
//
//  THE REFERENCE DIFFERS. Tsugaru (townsio.cpp:257-272) returns 0x00/0x01 (the
//  FAST lamp) from the Towns II CX on, the MX included, and 0xFF for the
//  earlier models; on write bit 0 selects the memory waits (townsio.cpp:
//  153-165). The core declares itself an MX (0x30/0x31 = 0x0C02), so the
//  reference would give 0x00 or 0x01, where here bit 7 is 1. The software
//  looks at bit 7 (Towns System Software v2.1, offset 0x5F10: `in al,dx /
//  test al,80h`).
//============================================================================

module spcont
(
	input        cs,
	input        rd,
	input        wr,
	output [7:0] rddat,
	input  [7:0] wrdat,
	output       doe,

	output       HISPEED,
	input        HSPDEN,

	input        clk,
	input        rstn
);

reg HS;

always @(posedge clk or negedge rstn) begin
	if(!rstn)
		HS <= 1'b0;
	else if(cs && wr)
		HS <= !HSPDEN && wrdat[0];
end

assign rddat   = {HSPDEN, 6'b000000, HS};
assign HISPEED = HS;
assign doe     = cs & rd;

endmodule
