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
//  Serial identification ROM: 32 bytes read one bit at a time.
//
//  From the original VHDL (used by IDROMIF.sv), same ports. The content is in
//  the ROM of the wizard `IDROM` (IDROM.v, IDROM.qip).
//
//  With CS low: CLOCK and RESET high together bring the cursor back to bit 0
//  of byte 0; every rising edge of CLOCK advances one bit, and after bit 7 it
//  moves to the next byte. DATA is the bit of the current byte, least
//  significant first. The ROM read is registered: the new bit comes out one
//  cycle after the shift, long before the CPU reads the port again. The
//  protocol is compared with the references in IDROMIF.sv.
//============================================================================

module IDSROM
(
	input  RESET,
	input  CLOCK,
	input  CSn,
	output DATA,

	input  clk,
	input  rstn
);

reg  [4:0] addr;
reg  [2:0] bitnum;
reg        lCLOCK;
wire [7:0] romdata;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		addr   <= 5'd0;
		bitnum <= 3'd0;
		lCLOCK <= 1'b0;
	end
	else begin
		if(!CSn && CLOCK && RESET) begin
			addr   <= 5'd0;
			bitnum <= 3'd0;
		end
		else if(!CSn && CLOCK && !lCLOCK) begin
			if(bitnum == 3'd7) begin
				addr   <= addr + 5'd1;
				bitnum <= 3'd0;
			end
			else
				bitnum <= bitnum + 3'd1;
		end
		lCLOCK <= CLOCK;
	end
end

IDROM ROM (
	.address(addr),
	.clock(clk),
	.q(romdata)
);

assign DATA = romdata[bitnum];

endmodule
