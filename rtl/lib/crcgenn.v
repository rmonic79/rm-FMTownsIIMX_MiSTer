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
//  Shift-register CRC generator, polynomial and width chosen by parameter.
//
//  From the original VHDL, same ports.
//
//  Verilog-2001 and not SystemVerilog because its only user, MiST8877.v, is
//  analysed as Verilog-2001 (it has a port named `int`), and the lint must be
//  able to read both files in the same command.
//
//  USE IN THE CORE. MiST8877.v instantiates it for the CRC of the sector
//  header (READ ADDRESS): DATWIDTH=8, WIDTH=16, POLY=0x11021, DIR=0,
//  CLRDAT=0xFFFF, and feeds it A1 A1 A1 FE followed by the four ID bytes.
//
//  VERIFIED with a bit-level model of the original against the standard
//  CRC-CCITT (polynomial 0x1021, start 0xFFFF, most significant bit first):
//      "123456789"                 -> 0x29B1 (the known check value)
//      A1 A1 A1 FE 00 00 01 02     -> 0xCA6F
//      FE 05 01 09 02              -> 0xF05D
//  identical in all three cases. No defect.
//
//  DIR=1 shifts data and CRC from the least significant bit; DIR=0 reverses
//  them at input and output, that is it computes the CRC "from the high bit"
//  with the same register. BITWR loads a single bit instead of a byte.
//============================================================================

module CRCGENN #(
	parameter DATWIDTH = 10,
	parameter WIDTH    = 3
)(
	input      [WIDTH:0]    POLY,
	input      [DATWIDTH-1:0] DATA,
	input                   DIR,
	input                   WRITE,
	input                   BITIN,
	input                   BITWR,
	input                   CLR,
	input      [WIDTH-1:0]  CLRDAT,
	output     [WIDTH-1:0]  CRC,
	output                  BUSY,
	output reg              DONE,
	output                  CRCZERO,

	input                   clk,
	input                   rstn
);

reg  [WIDTH-1:0]    CRCbuf;
reg  [DATWIDTH-1:0] DATbuf;
reg  [15:0]         COUNT;
reg                 BUSYbuf;

wire [WIDTH-1:0]    CRCdir;
wire [WIDTH-1:0]    CLRDATdir;
wire [DATWIDTH-1:0] DATArev;

genvar g;
generate
	for(g = 0; g < WIDTH; g = g + 1) begin : rov_crc
		assign CRCdir[g]    = CRCbuf[WIDTH-1-g];
		assign CLRDATdir[g] = CLRDAT[WIDTH-1-g];
	end
	for(g = 0; g < DATWIDTH; g = g + 1) begin : rov_dat
		assign DATArev[g] = DATA[DATWIDTH-1-g];
	end
endgenerate

// one step of the register: feedback bit = low bit of the CRC xor data bit
wire             fb = CRCbuf[0] ^ DATbuf[0];
wire [WIDTH-1:0] CRCnext;
generate
	for(g = 0; g < WIDTH-1; g = g + 1) begin : crc_step
		assign CRCnext[g] = POLY[g+1] ? (CRCbuf[g+1] ^ fb) : CRCbuf[g+1];
	end
endgenerate
assign CRCnext[WIDTH-1] = (DATbuf[0] & POLY[WIDTH]) ^ CRCbuf[0];

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		CRCbuf  <= {WIDTH{1'b0}};
		DATbuf  <= {DATWIDTH{1'b0}};
		COUNT   <= 16'd0;
		DONE    <= 1'b0;
		BUSYbuf <= 1'b0;
	end
	else begin
		DONE <= 1'b0;
		if(CLR) begin
			CRCbuf <= CLRDATdir;
			COUNT  <= 16'd0;
		end
		else if(COUNT != 16'd0) begin
			CRCbuf <= CRCnext;
			COUNT  <= COUNT - 16'd1;
			DATbuf <= {1'b0, DATbuf[DATWIDTH-1:1]};
			if(COUNT == 16'd1) begin
				DONE    <= 1'b1;
				BUSYbuf <= 1'b0;
			end
		end
		// new data takes precedence, as in the original (assigned last)
		if(WRITE) begin
			DATbuf  <= DIR ? DATA : DATArev;
			COUNT   <= DATWIDTH;
			BUSYbuf <= 1'b1;
		end
		else if(BITWR) begin
			DATbuf  <= {{(DATWIDTH-1){1'b0}}, BITIN};
			COUNT   <= 16'd1;
			BUSYbuf <= 1'b1;
		end
	end
end

assign CRC     = DIR ? CRCbuf : CRCdir;
assign BUSY    = BUSYbuf | WRITE | BITWR;
assign CRCZERO = ~|CRCbuf;

endmodule
