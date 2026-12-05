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
//  Sprite registers: 0x0450 index, 0x0452 data.
//
//  From the original VHDL, same ports.
//
//  Compared with the reference, sprite.cpp:98-176 and State::Reset (29-40):
//  - index = data & 7;
//  - masks per register: CONTROL0 whole, CONTROL1 & 0x83 (bit 7 = SPEN,
//    bits 1:0 = high part of the count), OFFSET0 whole, OFFSET1 & 0x01,
//    DISPLAY_PAGE & 0x88, DUMMY always 0;
//  - read: 0x450 = index, 0x452 = register, except DISPLAY_PAGE which comes
//    back shifted by three bits ("DP1 write -> Bit7, DP1 read -> Bit 4");
//  - reset: everything to zero.
//  It matches.
//
//  Writes take effect on the rising edge of `cs & wr`, as in the original: a
//  strobe held high for more than one cycle (io_wait) writes once only.
//  The "SPEN turned off in the middle of rendering" case of the reference
//  (Shadow of the Beasts) concerns the sprite engine, not these registers.
//============================================================================

module spreg
(
	input            acs,
	input            dcs,
	input            rd,
	input            wr,
	output     [7:0] rddat,
	input      [7:0] wrdat,
	output           doe,

	output           spen,
	output     [9:0] spcount,
	output     [7:0] hofs0,
	output     [7:0] vofs0,
	output           hofs1,
	output           vofs1,
	output     [7:0] disppage,

	input            clk,
	input            rstn
);

reg [7:0] regs [0:7];
reg [2:0] alatch;
reg       lacs;
reg       ldcs;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		for(int i = 0; i < 8; i++)
			regs[i] <= 8'h00;
		alatch <= 3'd0;
		lacs   <= 1'b0;
		ldcs   <= 1'b0;
	end
	else begin
		lacs <= acs & wr;
		ldcs <= dcs & wr;
		if(acs && wr && !lacs)
			alatch <= wrdat[2:0];
		if(dcs && wr && !ldcs) begin
			case(alatch)
				3'd0: regs[0] <= wrdat;
				3'd1: regs[1] <= wrdat & 8'h83;
				3'd2: regs[2] <= wrdat;
				3'd3: regs[3] <= wrdat & 8'h01;
				3'd4: regs[4] <= wrdat;
				3'd5: regs[5] <= wrdat & 8'h01;
				3'd6: regs[6] <= wrdat & 8'h88;
				3'd7: regs[7] <= 8'h00;
			endcase
		end
	end
end

assign rddat = acs                       ? {5'b00000, alatch} :
               (dcs && alatch == 3'd6)   ? {3'b000, regs[6][7:3]} :
                                           regs[alatch];
assign doe   = (acs | dcs) & rd;

assign spen     = regs[1][7];
assign spcount  = {regs[1][1:0], regs[0]};
assign hofs0    = regs[2];
assign vofs0    = regs[4];
assign hofs1    = regs[3][0];
assign vofs1    = regs[5][0];
assign disppage = regs[6];

endmodule
