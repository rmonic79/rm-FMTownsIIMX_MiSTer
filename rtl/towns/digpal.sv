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
//  FMR digital palette: ports 0xFD98-0xFD9F, four bits per entry.
//
//  From the original VHDL, same ports.
//
//  Compared with the reference, crtc.cpp:816-825 (write) and 1453 (read):
//      state.FMRPalette[ioport&7]=(data&0x0F);
//      state.DPMD=true;
//      ...
//      return state.FMRPalette[ioport&7];
//  Write of the four low bits, `wrote` pulse to dpmreg (bit 7 of 0x044C),
//  read back: they match.
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: after reset entry i holds i.
//
//  The original did not clear the eight entries at reset: at power-up they
//  were zero, and a software reset left them as they were. The reference puts
//  them back to the identity sequence at every reset (crtc.cpp:202-205):
//      for(auto &i : FMRPalette)
//      {
//          i=(unsigned int)(&i-FMRPalette);
//      }
//  that is entry 0 = 0, entry 1 = 1, ... entry 7 = 7. Whoever reads the
//  palette back before writing it now finds those values.
//  ----------------------------------------------------------------------
//============================================================================

module digpal
(
	input            cs,
	input      [2:0] addr,
	input            rd,
	input            wr,
	output reg [7:0] rdat,
	input      [7:0] wdat,
	output           doe,
	output reg       wrote,

	input            clk,
	input            rstn
);

reg [3:0] REG [0:7];

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		rdat  <= 8'h00;
		wrote <= 1'b0;
		for(int i = 0; i < 8; i++)
			REG[i] <= 4'(i);
	end
	else begin
		wrote <= 1'b0;
		if(cs && wr) begin
			REG[addr] <= wdat[3:0];
			wrote     <= 1'b1;
		end
		rdat <= {4'h0, REG[addr]};
	end
end

assign doe = cs & rd;

endmodule
