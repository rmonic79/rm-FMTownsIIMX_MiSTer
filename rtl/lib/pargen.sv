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
//  Combinational parity generator.
//
//  From the original VHDL. PAR = O_En XOR (xor of all the bits): with
//  O_En = 0 it is EVEN parity, with O_En = 1 ODD parity.
//
//  Its only user is PS2IF, which takes "not PAR" to get the odd parity of
//  PS/2.
//
//  ON THE BIT ORDER. In the original the port was declared
//  "DAT :in std_logic_vector(0 to WIDTH-1)", that is ASCENDING, and it was
//  connected to TXDAT(8 downto 1), which is descending: the association was
//  by position, so TXDAT(8) went to DAT(0) and so on. Here the port is
//  descending like everything else. Nothing changes: the XOR does not depend
//  on the order.
//============================================================================

module PARGEN #(
	parameter int WIDTH = 8,
	parameter bit O_En  = 1'b0
)
(
	input  [WIDTH-1:0] DAT,
	output             PAR
);

assign PAR = O_En ^ (^DAT);

endmodule
