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
//  VSYNC interrupt (IRQ11), with the clear register at 0x05CA.
//
//  From the original VHDL, same ports name by name.
//  VERILOG-2001: there is a port named `int`, reserved in SystemVerilog.
//
//  Compared with the reference: Tsugaru turns the IRQ on at the START of VSYNC
//  and off at its END (crtc.h:389 TurnOnVSYNCIRQ, crtc.h:397 TurnOffVSYNCIRQ),
//  and also turns it off on a write to 0x5CA (crtc.cpp:1037). It matches,
//  including the automatic turn-off at the end of VSYNC: without it, with the
//  PIC in level trigger as TownsOS programs it, the line stayed high and fired
//  again right after every EOI.
//============================================================================

module vsint
(
	input      cs,
	input      wr,
	input      vsync,
	output reg int,
	input      clk,
	input      rstn
);

reg smeta;   // VSYNC, first stage
reg ssync;   // VSYNC sampled
reg lsync;   // VSYNC at the cycle before

// Two stages, as the sprite engine does: VSYNC comes from the pixel clock
// domain. With one stage the value the edge detector saw and the one lsync
// kept could differ, and an edge be lost.
always @(posedge clk) begin smeta <= vsync; ssync <= smeta; end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		int   <= 1'b0;
		lsync <= 1'b0;
	end
	else begin
		if(cs && wr)             int <= 1'b0;   // write of 0x5CA
		else if(ssync && !lsync) int <= 1'b1;   // start of VSYNC
		else if(!ssync)          int <= 1'b0;   // end of VSYNC
		lsync <= ssync;
	end
end

endmodule
