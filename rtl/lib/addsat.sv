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
//  Signed addition with saturation.
//
//  From the original VHDL (used by OPNFM.sv), same ports.
//
//  The sign is extended by one bit, the sum is taken, and the two top bits of
//  the result are looked at: 01 = positive overflow (the largest positive
//  value comes out, OFLOW), 10 = negative overflow (the smallest, UFLOW), 00
//  and 11 = exact result. It is the two's complement overflow rule.
//============================================================================

module addsat #(parameter int datwidth = 16)
(
	input  [datwidth-1:0] INA,
	input  [datwidth-1:0] INB,

	output [datwidth-1:0] OUTQ,
	output                OFLOW,
	output                UFLOW
);

wire [datwidth:0] SUM = {INA[datwidth-1], INA} + {INB[datwidth-1], INB};

assign OFLOW = (SUM[datwidth:datwidth-1] == 2'b01);
assign UFLOW = (SUM[datwidth:datwidth-1] == 2'b10);

assign OUTQ = OFLOW ? {1'b0, {(datwidth-1){1'b1}}} :
              UFLOW ? {1'b1, {(datwidth-1){1'b0}}} :
                      SUM[datwidth-1:0];

endmodule
