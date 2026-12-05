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
//  Dual-clock RAM: one write port, one registered read port.
//
//  From the original VHDL (used by OPNFM.sv), same ports.
//
//  It is the textbook model Quartus recognises as a two-clock RAM (write on
//  wclk, registered read on rclk).
//============================================================================

module sram1wc1rc #(
	parameter int awidth = 8,
	parameter int dwidth = 8
)(
	input      [awidth-1:0] waddr,
	input      [dwidth-1:0] wdata,
	input                   wr,
	input                   wclk,

	input      [awidth-1:0] raddr,
	output reg [dwidth-1:0] rdata,
	input                   rclk
);

reg [dwidth-1:0] ram [0:(1<<awidth)-1];

always @(posedge wclk) begin
	if(wr) ram[waddr] <= wdata;
end

always @(posedge rclk) begin
	rdata <= ram[raddr];
end

endmodule
