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
//  Detects the END of a read of an address and of some bytes: a one-cycle
//  pulse when the read closes.
//
//  From the original VHDL (used by sndreg.sv, to empty the FIFO and to clear
//  the PCM interrupt status after the CPU has read it), same ports.
//
//  The read counts only if at least one of the bytes read (`bytesel`) is
//  among those of interest (`bselmsk`). The pulse comes when the condition
//  turns false, that is AFTER the CPU has taken the data: so clearing the
//  status does not change the value read.
//============================================================================

module readdetect #(parameter int addrwidth = 8)
(
	input                 cs,
	input [addrwidth-1:0] addr,
	input [addrwidth-1:0] addrsel,
	input                 rd,
	input           [3:0] bytesel,
	input           [3:0] bselmsk,

	output reg            detect,
	input                 clk,
	input                 rstn
);

wire vrd = cs && (addr == addrsel) && ((bytesel & bselmsk) != 4'b0000) && rd;
reg  lrd;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		lrd    <= 1'b0;
		detect <= 1'b0;
	end
	else begin
		detect <= lrd && !vrd;
		lrd    <= vrd;
	end
end

endmodule
