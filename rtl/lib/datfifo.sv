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
//  Simple ring FIFO: one write pointer and one read pointer.
//
//  From the original VHDL, same ports name by name, with `clr` kept last
//  before clk/rstn as there.
//
//  The two pointers run over `depth` positions: empty when they are equal,
//  full when the write is about to reach the read. So one position always
//  stays free -- the price of telling empty from full with two pointers
//  only.
//
//  ON THE WIDTH. In the original the pointers were "integer range 0 to
//  depth-1": incrementing them past the end is an error in simulation, but in
//  synthesis the counter has exactly the bits it needs and wraps by itself.
//  Here they are vectors of $clog2(depth) bits, which does the same thing
//  explicitly -- and with depth a power of two, the case in use (32), nothing
//  changes.
//
//  `datnum` was "out integer range 0 to depth-1" in the original but held
//  wraddr-rdaddr, which is NEGATIVE when the read is ahead, that is outside
//  its own declared range. Its only user (KBCONV) leaves it unconnected.
//  Here it is a vector, so the subtraction simply wraps.
//============================================================================

module datfifo #(
	parameter int depth  = 32,
	parameter int dwidth = 8
)
(
	input  [dwidth-1:0] datin,
	input               datwr,

	output [dwidth-1:0] datout,
	input               datrd,

	output              indat,
	output              buffull,
	output [$clog2(depth)-1:0] datnum,

	input               clr,

	input               clk,
	input               rstn
);

localparam int AW = $clog2(depth);

reg [AW-1:0] wraddr;
reg [AW-1:0] rdaddr;
reg [dwidth-1:0] ram [0:depth-1];

always @(posedge clk or negedge rstn) begin
	if(!rstn) wraddr <= {AW{1'b0}};
	else begin
		if(clr) wraddr <= {AW{1'b0}};
		else if(datwr) begin
			ram[wraddr] <= datin;
			wraddr      <= wraddr + {{(AW-1){1'b0}}, 1'b1};
		end
	end
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) rdaddr <= {AW{1'b0}};
	else begin
		if(clr)        rdaddr <= {AW{1'b0}};
		else if(datrd) rdaddr <= rdaddr + {{(AW-1){1'b0}}, 1'b1};
	end
end

assign datout  = ram[rdaddr];
assign indat   = (wraddr != rdaddr);
assign buffull = ((wraddr + {{(AW-1){1'b0}}, 1'b1}) == rdaddr);
assign datnum  = wraddr - rdaddr;

endmodule
