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
//  "Empty" memory area: it answers reads with the data valid signal one cycle
//  later, so the CPU does not wait for an answer no device would give.
//
//  From the original VHDL, same ports name by name.
//============================================================================

module dummyreg
(
	input      mcs,
	input      mrd,
	output reg mrval,
	input      clk,
	input      rstn
);

always @(posedge clk or negedge rstn) begin
	if(!rstn) mrval <= 1'b0;
	else      mrval <= mcs & mrd;
end

endmodule
