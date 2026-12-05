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
//  Port 0x044C: digital palette modified, sprite busy, sprite page
//  (TOWNSIO_DPMD_SPRITEBUSY_SPRITEPAGE).
//
//  From the original VHDL, same ports.
//
//  Compared with the reference, crtc.cpp:1471-1476:
//      data=(true==state.DPMD ? 0x80 : 0);
//      data|=(true==spritePtr->SPD0() ? 2 : 0);
//      data|=(spritePtr->PAGE() ? 1 : 0);
//      state.DPMD=false;
//  - bit 7 `palmod`: rises at every write of the digital palette
//    (0xFD98-0xFD9F, crtc.cpp:816-825, here `palwr` = `wrote` of digpal) and
//    clears on read. Here it clears at the END of the read, so the value read
//    is the one from before: the same effect as the reference. A write that
//    comes in the cycle the read ends takes precedence and the flag stays
//    set: no change is lost.
//  - bit 1 `spbusy` = SPD0() = spriteBusy.
//  - bit 0 `sbpage` = PAGE().
//  It matches.
//============================================================================

module dpmreg
(
	input        cs,
	input        rd,
	output [7:0] rdat,
	output       doe,

	input        palwr,
	input        spbusy,
	input        sbpage,

	input        clk,
	input        rstn
);

reg lrd;
reg palmod;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		palmod <= 1'b0;
		lrd    <= 1'b0;
	end
	else begin
		if(palwr)
			palmod <= 1'b1;
		else if(lrd && !(cs && rd))
			palmod <= 1'b0;
		lrd <= cs & rd;
	end
end

assign rdat = {palmod, 5'b00000, spbusy, sbpage};
assign doe  = cs & rd;

endmodule
