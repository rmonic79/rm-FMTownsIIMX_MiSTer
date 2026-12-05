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
//  8-bit write-only I/O register with a reset value.
//
//  From the original VHDL, same ports.
//
//  THE PARAMETER IS AN INTEGER: `RSTVAL` was a std_logic_vector(7 downto 0) in
//  the original.
//
//  One instance: `vlayw` (0xFDA0, CRT output). The register at 0x0020 is in
//  resetcont.sv.
//============================================================================

module iobout #(parameter int RSTVAL = 0)
(
	input       cs,
	input       wr,
	input [7:0] indat,

	output      out0,
	output      out1,
	output      out2,
	output      out3,
	output      out4,
	output      out5,
	output      out6,
	output      out7,

	input       clk,
	input       rstn
);

reg [7:0] oreg;

always @(posedge clk or negedge rstn) begin
	if(!rstn)
		oreg <= 8'(RSTVAL);
	else if(cs && wr)
		oreg <= indat;
end

assign {out7, out6, out5, out4, out3, out2, out1, out0} = oreg;

endmodule
