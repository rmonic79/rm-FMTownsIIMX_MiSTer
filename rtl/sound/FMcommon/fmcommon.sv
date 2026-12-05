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

    Author: Umberto Parisi (rmonic79)
    Version: 1.0
    Date: 2026

*/

//============================================================================
// fmcommon.sv -- the two common building blocks of the FM synthesis:
//   FMreg        register bank per channel/slot, one read and one write
//                per clock
//   muls16xu16   signed x unsigned multiplier, of which the high part is
//                kept
//
// From the original VHDL, ports identical name by name and in the same order.
//
// `MUL16x17` is a wrapper the Altera wizard generated around `lpm_mult`.
//============================================================================

//----------------------------------------------------------------------------
// FMreg -- registers indexed by channel and slot
//----------------------------------------------------------------------------
module FMreg #(
	parameter DWIDTH  = 16,
	parameter CHWIDTH = 2,
	parameter SLWIDTH = 2
)(
	input  [CHWIDTH-1:0] CH,
	input  [SLWIDTH-1:0] SL,
	output reg [DWIDTH-1:0] RDAT,
	input  [DWIDTH-1:0]  WDAT,
	input                WR,

	input                clk
);

localparam ADDRWIDTH = CHWIDTH + SLWIDTH;
localparam DATNUM    = 1 << ADDRWIDTH;

reg [DWIDTH-1:0] RAM [0:DATNUM-1];

wire [ADDRWIDTH-1:0] iaddr = {CH, SL};

// Read and write to the same address in the same clock: the read returns the
// OLD value, as in the original, where RDAT<=RAM(iADDR) comes before
// RAM(iADDR)<=WDAT and both assignments are deferred.
always @(posedge clk) begin
	RDAT <= RAM[iaddr];
	if(WR) RAM[iaddr] <= WDAT;
end

endmodule


//----------------------------------------------------------------------------
// muls16xu16 -- product of a signed value and an unsigned one.
// The second is extended to 17 bits with a leading zero, so the multiplier
// treats it as positive, and the high part is kept.
//----------------------------------------------------------------------------
module muls16xu16
(
	input      [15:0] ins,
	input      [15:0] inu,

	output     [15:0] q,

	input             clk
);

wire [16:0] inus = {1'b0, inu};
wire [32:0] qwid;

MUL16x17 mul (
	.clock(clk),
	.dataa(ins),
	.datab(inus),
	.result(qwid));

assign q = qwid[31:16];

endmodule
