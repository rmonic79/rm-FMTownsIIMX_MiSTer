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
//  NMI mask register, port 0x0028.
//
//  From the original VHDL, same ports name by name.
//
//  The port is right: in townsdef.h TOWNSIO_NMI_MASK = 0x28 and the high free
//  running timer is 0x27. (The comment "//0x28" next to FREERUN_TIMER_HIGH in
//  townsio.cpp:228 is wrong in the reference: the constant is what counts.)
//
//  The reference does NOT implement this register: 0x28 appears only in the
//  name map of the debugger (townsmap.cpp:17). Here the value is kept and read
//  back, and bit 0 is the mask. The register exists on the hardware, so this
//  module does more than the reference and there is nothing to align.
//============================================================================

module nmimskr
(
	input            cs,
	input            rd,
	input            wr,
	output     [7:0] rdat,
	input      [7:0] wdat,
	output           doe,
	output           nmimsk,
	input            clk,
	input            rstn
);

reg [7:0] regv;

always @(posedge clk or negedge rstn) begin
	if(!rstn)          regv <= 8'h00;
	else if(cs && wr)  regv <= wdat;
end

assign rdat   = regv;
assign doe    = cs & rd;
assign nmimsk = regv[0];

endmodule
