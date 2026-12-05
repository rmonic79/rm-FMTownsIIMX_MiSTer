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
//  JIS code -> code of the character in the font ROM.
//
//  From the original VHDL (used by rkanjcg.sv), same ports. The five low bits
//  pass straight through (registered); the eight high ones come out of the
//  table of the wizard `jis2rom` (jis2rom.mif), addressed by the seven bits
//  of the high byte and bits 6:5 of the low byte. Both paths have one cycle
//  of delay, so they stay aligned.
//
//  THE TABLE IS VERIFIED against the formula of the reference (physmem.h:
//  335-363, FontROMCode): every JIS code of rows 0x21-0x27 and 0x30-0x6F gives
//  the same ROM code. The only differences are in rows 0x28-0x2F and
//  0x70-0x7F, where Tsugaru's own formula leaves the ROM (subtraction below
//  zero, or a code above 8191 that gets truncated): there is no character to
//  compare there.
//============================================================================

module knjjis2rom
(
	input  [15:0] jiscode,

	output [12:0] romcode,
	input         clk
);

reg [4:0] rlow;

always @(posedge clk) begin
	rlow <= jiscode[4:0];
end

wire [8:0] tbladdr = {jiscode[14:8], jiscode[6:5]};

jis2rom tbl (
	.address(tbladdr),
	.clock(clk),
	.q(romcode[12:5])
);

assign romcode[4:0] = rlow;

endmodule
