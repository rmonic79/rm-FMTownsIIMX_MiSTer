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
//  Average of two signed values: (A + B) / 2, rounded down.
//
//  From the original VHDL (used by OPN2.sv), same ports.
//
//  The sum is taken on one more bit with sign extension, then the low bit is
//  dropped: an arithmetic right shift, with no possible overflow.
//============================================================================

module average #(parameter int datwidth = 16)
(
	input  [datwidth-1:0] INA,
	input  [datwidth-1:0] INB,

	output [datwidth-1:0] OUTQ
);

wire [datwidth:0] SUM = {INA[datwidth-1], INA} + {INB[datwidth-1], INB};

assign OUTQ = SUM[datwidth:1];

endmodule
