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
//  8-bit read-only I/O register: samples eight inputs.
//
//  From the original VHDL, same ports.
//
//  Generic module: the values are chosen by the top, instance by instance, and
//  are to be checked there (0x048A, 0x05ED, 0x0024, 0xFDA0, 0xFDA2). The output
//  is registered, so the data follows the inputs one cycle later, and the CPU
//  read waits at least one more (iocont, read state).
//============================================================================

module iobin
(
	input            cs,
	input            rd,
	output reg [7:0] odat,
	output           doe,

	input            in0,
	input            in1,
	input            in2,
	input            in3,
	input            in4,
	input            in5,
	input            in6,
	input            in7,

	input            clk,
	input            rstn
);

always @(posedge clk or negedge rstn) begin
	if(!rstn) odat <= 8'h00;
	else      odat <= {in7, in6, in5, in4, in3, in2, in1, in0};
end

assign doe = cs & rd;

endmodule
