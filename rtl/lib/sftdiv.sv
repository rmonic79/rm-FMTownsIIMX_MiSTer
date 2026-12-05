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
//  Pulse divider: one pulse out every (sel + 1) pulses in.
//
//  From the original VHDL (used by e8251.sv as the prescaler of the baud
//  clock), same ports.
//
//  DEFECT FIXED: `sftout` was not in the reset, so at power-up it was
//  undefined until the first input pulse. Now it starts at zero.
//============================================================================

module sftdiv #(parameter int width = 8)
(
	input  [width-1:0] sel,
	input              sftin,

	output reg         sftout,

	input              clk,
	input              rstn
);

reg [width-1:0] count;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		count  <= '0;
		sftout <= 1'b0;
	end
	else if(sftin) begin
		if(count == '0) begin
			sftout <= 1'b1;
			count  <= sel;
		end
		else begin
			sftout <= 1'b0;
			count  <= count - 1'b1;
		end
	end
	else
		sftout <= 1'b0;
end

endmodule
