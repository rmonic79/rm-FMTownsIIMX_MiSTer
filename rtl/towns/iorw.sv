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
//  8-bit readable and writable I/O register, with internal address decoding
//  and a mask of the bits that read back.
//
//  From the original VHDL, same ports.
//
//  The three instances of the top, compared with Tsugaru (physmem.cpp):
//  - 0x0404 (TOWNSIO_FMR_VRAM_OR_MAINRAM), mask 0x80: write
//    FMRVRAM = (data & 0x80) == 0, read FMRVRAM ? 0 : 0x80. It matches.
//  - 0x0480 (TOWNSIO_SYSROM_DICROM), mask 0x03: bit 1 = system ROM NOT
//    mapped, bit 0 = dictionary. Read: bit 1 if !sysRomMapping, bit 0 if
//    dicRom. It matches.
//  - 0x0484 (TOWNSIO_DICROM_BANK), mask 0x0F: DICROMBank = data & 0x0F, read
//    back the same. It matches.
//  All three at zero after reset, as the reference.
//
//  INTEGER PARAMETERS: `ioaddr` and `regen` were std_logic_vector in the
//  original.
//
//  The parameter `rstval` of the original is gone: the top never set it, so it
//  was always its default, zero.
//============================================================================

module iorw #(parameter int ioaddr = 0, parameter int regen = 0)
(
	input  [15:0] addr,
	input         rd,
	input         wr,
	output  [7:0] rdat,
	input   [7:0] wdat,
	output        doe,

	output        do0,
	output        do1,
	output        do2,
	output        do3,
	output        do4,
	output        do5,
	output        do6,
	output        do7,

	input         clk,
	input         rstn
);

wire cs = (addr == 16'(ioaddr));

reg [7:0] obuf;

always @(posedge clk or negedge rstn) begin
	if(!rstn)
		obuf <= 8'h00;
	else if(cs && wr)
		obuf <= wdat;
end

assign rdat = obuf & 8'(regen);
assign doe  = cs & rd;

assign {do7, do6, do5, do4, do3, do2, do1, do0} = obuf;

endmodule
