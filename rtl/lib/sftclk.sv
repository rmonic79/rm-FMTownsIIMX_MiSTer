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
//  Shift pulse (SFT) generator, one pulse every N cycles.
//
//  From the original VHDL, same ports name by name.
//
//  The base divider is SYS_CLK/OUT_CLK. On top of it `sel` DIVIDES AGAIN: at
//  every expiry of the counter, if `selcounter` is zero the pulse comes out
//  and `selcounter` is reloaded with `sel`; otherwise it counts down by one
//  and no pulse comes out. So the real period is (SYS_CLK/OUT_CLK) * (sel+1)
//  cycles, not SYS_CLK/OUT_CLK: with sel=0 the pulse comes at every expiry.
//============================================================================

module SFTCLK #(
	parameter int SYS_CLK  = 20000,
	parameter int OUT_CLK  = 1600,
	parameter int selWIDTH = 2
)
(
	input  [selWIDTH-1:0] sel,
	output reg            SFT,

	input                 clk,
	input                 rstn
);

localparam int COUNT = SYS_CLK / OUT_CLK;
// The counter is as wide as COUNT-1 needs (8 bits for the 166 of the keyboard
// and the mouse at 66,67 MHz), not 32: the synthesis cannot see that the
// high bits of a 32-bit down counter reloaded with a constant never rise.
localparam int CW = (COUNT > 2) ? $clog2(COUNT) : 1;

reg [CW-1:0] counter;
reg [selWIDTH-1:0] selcounter;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		counter    <= CW'(COUNT - 1);
		SFT        <= 1'b0;
		selcounter <= {selWIDTH{1'b0}};
	end
	else begin
		if(counter == '0) begin
			if(selcounter == {selWIDTH{1'b0}}) begin
				selcounter <= sel;
				SFT        <= 1'b1;
			end
			else begin
				selcounter <= selcounter - {{(selWIDTH-1){1'b0}}, 1'b1};
				SFT        <= 1'b0;
			end
			counter <= CW'(COUNT - 1);
		end
		else begin
			SFT     <= 1'b0;
			counter <= counter - 1'd1;
		end
	end
end

endmodule
