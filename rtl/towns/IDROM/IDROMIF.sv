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
//  Port 0x0032: the serial ROM with the identification of the machine.
//
//  From the original VHDL, same ports. The ROM and its counter are in
//  IDSROM.sv.
//
//  Write: bit 7 RESET, bit 6 CLOCK, bit 5 CS (active low).
//  Read: bits 7 and 6 = the last RESET and CLOCK written, bit 0 = the ROM bit
//  under the cursor. Compared with Tsugaru (townsio.cpp:49-61 and 232-242) and
//  with MAME (towns_system_r / _w, case 0x12).
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: bit 5 reads as zero.
//
//  The original read back in bit 5 the CS just written. Tsugaru returns only
//  `lastSerialROMCommand&0xC0` plus the data bit, MAME only data | CLK |
//  RESET: both give bit 5 at zero.
//  ----------------------------------------------------------------------
//
//  LEFT AS IT WAS, because the references do not agree on the protocol: here
//  the cursor goes back to zero while CLOCK and RESET are high together;
//  Tsugaru clears it on the FALLING edge of RESET, MAME on the RISING edge. In
//  a complete sequence (RESET high, one CLOCK pulse, RESET low) all three
//  clear it. The cursor advances on the rising edge of CLOCK with RESET low,
//  as in the reference.
//============================================================================

module IDROMIF
(
	input        cs,
	input        rd,
	input        wr,
	output [7:0] rdat,
	input  [7:0] wdat,
	output       doe,

	input        clk,
	input        rstn
);

reg  RESET;
reg  CLOCK;
reg  CSn;
wire DATA;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		RESET <= 1'b0;
		CLOCK <= 1'b0;
		CSn   <= 1'b0;
	end
	else if(cs && wr) begin
		RESET <= wdat[7];
		CLOCK <= wdat[6];
		CSn   <= wdat[5];
	end
end

assign rdat = {RESET, CLOCK, 5'b00000, DATA};
assign doe  = cs & rd;

IDSROM ROM (
	.RESET(RESET),
	.CLOCK(CLOCK),
	.CSn(CSn),
	.DATA(DATA),
	.clk(clk),
	.rstn(rstn)
);

endmodule
