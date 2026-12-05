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
//  Port 0x05C8: "the text VRAM has been written" (TOWNSIO_TVRAM_WRITE).
//
//  From the original VHDL, same ports.
//
//  The flag rises at every write to the text VRAM and clears on read.
//  Tsugaru: memaccess.cpp:418 (TVRAMWrite=true) and physmem.cpp:235-238 (read
//  and clear). MAME: towns_video_5c8_r.
//
//  THE VALUE: here 0x80 / 0x00, as MAME; Tsugaru returns 0xFF / 0x00. The
//  software looks only at bit 7 -- MS-DOS 3.1 (offset 0xD7C7: `in al,dx /
//  test al,80h`) and MS-DOS 6.2 (offset 0xE7F1-0xE7FA) -- so the two forms
//  are equivalent. Left as it was.
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: a write in the cycle the read ends was lost.
//
//  In the original the clear at the end of the read came AFTER the set in the
//  same process, so it won: a text VRAM write arriving in exactly that cycle
//  vanished, and the next read said "nothing written". In the reference the
//  read returns and clears, and every write after it sets the flag again:
//  none is lost. Now the set wins, as already in dpmreg.
//  ----------------------------------------------------------------------
//============================================================================

module tvwrote
(
	input        cs,
	input        rd,
	input        wr,
	output [7:0] rdat,
	output       doe,

	input        wrote,

	input        clk,
	input        rstn
);

reg wroteb;
reg lrd;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		wroteb <= 1'b0;
		lrd    <= 1'b0;
	end
	else begin
		if(wrote)
			wroteb <= 1'b1;
		else if(lrd && !(cs && rd))
			wroteb <= 1'b0;
		lrd <= cs & rd;
	end
end

assign rdat = {wroteb, 7'b0000000};
assign doe  = cs & rd;

endmodule
