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
//  Synchronous set/reset flip-flop, the reset winning over the set.
//
//  From the original VHDL (used by e8251.sv for the error flags), same
//  ports.
//============================================================================

module g_srff
(
	input      set,
	input      reset,

	output reg q,

	input      clk,
	input      rstn
);

always @(posedge clk or negedge rstn) begin
	if(!rstn)       q <= 1'b0;
	else if(reset)  q <= 1'b0;
	else if(set)    q <= 1'b1;
end

endmodule
