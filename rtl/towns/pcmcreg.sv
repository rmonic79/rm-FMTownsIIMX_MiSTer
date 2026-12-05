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
// pcmcreg -- bank/control register of the PCM.
//
// From the original VHDL, ports identical name by name and in the same order.
//
// One port is named `reg`, a Verilog keyword: the escaped identifier is used
// (backslash before the name, space after), whose name stays exactly `reg`.
//
// In the top `bank` and `reg` are left unconnected: the subsystem that would
// use them is not connected. The defect below is therefore inert, but it is
// still a defect.
//============================================================================

module pcmcreg
(
	input             cs,
	input             rd,
	input             wr,
	input       [1:0] ben,
	output     [15:0] rdat,
	input      [15:0] wdat,
	output            doe,

	output      [5:0] bank,
	output            \reg ,
	input             ver4,

	input             clk,
	input             rstn
);

reg [5:0] bankb;
reg       regb;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		// DEFECT FIXED: the original wrote "bank<=(others=>'0')", that is it
		// cleared the OUTPUT PORT instead of the register `bankb`. The result
		// was that `bank` was assigned ONLY at reset -- a latch stuck at zero,
		// which never carried out the bank written by the software -- while
		// `bankb`, the real register, was not reset at all. It was one of the
		// inferred latches of the original.
		bankb <= 6'd0;
		regb  <= 1'b0;
	end
	else if(cs && wr) begin
		if(ben[0]) bankb <= wdat[5:0];
		if(ben[1]) regb  <= wdat[8];
	end
end

assign bank   = bankb;
assign \reg   = regb;
assign rdat   = {ver4, 6'b000000, regb, 2'b00, bankb};
assign doe    = (cs && rd);

endmodule
