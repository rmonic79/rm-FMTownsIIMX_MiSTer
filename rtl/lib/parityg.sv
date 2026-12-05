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
//  Parity generator: O_En xor all the bits of the data.
//
//  From the original VHDL (used by e8251.sv), same ports; the vector there was
//  ascending (0 to WIDTH-1), but for an xor of all the bits the order does
//  not matter.
//============================================================================

module PARITYG #(parameter int WIDTH = 8)
(
	input  [WIDTH-1:0] DAT,
	input              O_En,

	output             PAR
);

assign PAR = O_En ^ (^DAT);

endmodule
