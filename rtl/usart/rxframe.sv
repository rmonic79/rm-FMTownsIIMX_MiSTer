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
//  Receiver of an asynchronous serial frame (start bit, data, stop).
//
//  From the original VHDL (used only by e8251.sv).
//
//  LEN WAS AN `integer range 1 to maxlen` PORT: here it is a 4-bit vector.
//
//  HOW IT WORKS. At idle it waits for the start edge; once the start is found
//  it waits half a bit (to sample in the middle), then samples one bit every
//  WIDTH SFT pulses, LEN bits in all, and finally checks the stop: if it is
//  high DONE rises, if it is low STOPERR; in both cases the data goes to DATA.
//  The logic is that of the original, line by line.
//
//  The width WIDTH = 0 (which in the original meant 64) had the wrong half
//  bit -- it waited 64 pulses, that is a whole bit, and sampled on the edge
//  instead of in the middle. With the fix of the x64 factor in e8251.sv
//  WIDTH = 0 is no longer used; the case stays written as it was.
//============================================================================

module rxframe #(
	parameter int maxlen = 8,
	parameter int maxwid = 4
)(
	input                   SD,

	input                   SFT,
	input      [maxwid-1:0] WIDTH,
	input             [3:0] LEN,

	output reg [maxlen-1:0] DATA,
	output reg              DONE,

	output                  BUSY,
	output reg              STOPERR,
	input                   SFTRST,

	input                   clk,
	input                   rstn
);

localparam int BW = $clog2(maxlen + 2);
localparam int IW = $clog2(maxlen);

reg     [BW-1:0] BITCNT;
reg [maxlen-1:0] SFTBUF;
reg [maxwid-1:0] WCNT;
reg              WSTART;
reg              SDtr;

// position of the last bit received (LEN-1), as wide as the index of SFTBUF
wire [IW-1:0] lastbit = IW'(LEN - 4'd1);

always @(posedge clk or negedge rstn) begin
	if(!rstn) SDtr <= 1'b1;
	else      SDtr <= SD;
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		BITCNT  <= '0;
		SFTBUF  <= '0;
		WSTART  <= 1'b1;
		WCNT    <= '0;
		STOPERR <= 1'b0;
		DONE    <= 1'b0;
		DATA    <= '0;
	end
	else begin
		DONE    <= 1'b0;
		STOPERR <= 1'b0;
		if(SFTRST) begin
			BITCNT <= '0;
			SFTBUF <= '0;
			WSTART <= 1'b1;
			WCNT   <= '0;
		end
		else if(SFT) begin
			if(WCNT == '0) begin
				if(WSTART) begin
					if(!SDtr) begin
						// start: half a bit of wait to sample in the middle
						WSTART         <= 1'b0;
						SFTBUF         <= '0;
						WCNT[maxwid-1] <= (WIDTH == '0);
						if(WIDTH == maxwid'(1)) begin
							WCNT[maxwid-2:0] <= '0;
							BITCNT           <= BW'(LEN);
						end
						else begin
							WCNT[maxwid-2:0] <= WIDTH[maxwid-1:1] - 1'b1;
							BITCNT           <= BW'(LEN) + 1'b1;
						end
					end
				end
				else begin
					if(BITCNT == '0) begin
						if(!SDtr) STOPERR <= 1'b1;
						else      DONE    <= 1'b1;
						DATA   <= SFTBUF;
						WSTART <= 1'b1;
					end
					else begin
						SFTBUF[maxlen-2:0] <= SFTBUF[maxlen-1:1];
						SFTBUF[lastbit]    <= SDtr;
						WCNT               <= WIDTH - 1'b1;
					end
					BITCNT <= BITCNT - 1'b1;
				end
			end
			else
				WCNT <= WCNT - 1'b1;
		end
	end
end

assign BUSY = ~WSTART;

endmodule
