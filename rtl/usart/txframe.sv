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
//  Transmitter of an asynchronous serial frame.
//
//  From the original VHDL (used only by e8251.sv).
//
//  LEN and STPLEN WERE `integer` PORTS: here they are vectors (4 and 3 bits).
//
//  HOW IT WORKS. Written data goes to the buffer (NXTBUF). When the shift
//  register is empty the buffer enters it with the start bit in front and the
//  stops behind, and one bit is sent every WIDTH SFT pulses. The stops are
//  counted in HALF bits (STPLEN = 1, 2, 3, 4 = half, one, one and a half,
//  two): while BITCNT < STPLEN it also shifts at half width.
//
//  In the original BITCNT had range 0..maxlen+1 but received LEN+STPLEN, which
//  reaches 13: in synthesis it fitted in 4 bits anyway. Here it is declared
//  as 4 bits. Same logic as the original.
//============================================================================

module txframe #(
	parameter int maxlen = 8,
	parameter int maxwid = 4
)(
	output reg              SD,
	output reg              DRCNT,

	input                   SFT,
	input      [maxwid-1:0] WIDTH,
	input             [3:0] LEN,
	input             [2:0] STPLEN,

	input      [maxlen-1:0] DATA,
	input                   WRITE,
	output                  BUFEMP,

	input                   clk,
	input                   rstn
);

localparam int BW = $clog2(maxlen + 2);

reg [maxlen+1:0] SFTBUF;
reg [maxwid-1:0] WCNT;
reg [maxlen-1:0] NXTBUF;
reg     [BW-1:0] BITCNT;
reg              EXDATA;

// in the stops it also shifts at half width (half stop bits)
wire halfstop = (BITCNT < BW'(STPLEN)) && !WCNT[maxwid-1] &&
                (WCNT[maxwid-2:0] == WIDTH[maxwid-1:1]);

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		NXTBUF <= '0;
		EXDATA <= 1'b0;
		SFTBUF <= '0;
		BITCNT <= '0;
		SD     <= 1'b1;
		DRCNT  <= 1'b0;
		WCNT   <= '0;
	end
	else begin
		if(WRITE && !EXDATA) begin
			NXTBUF <= DATA;
			EXDATA <= 1'b1;
		end

		if(SFT) begin
			if(WCNT == '0 || halfstop) begin
				if(BITCNT == '0) begin
					if(EXDATA) begin
						SFTBUF[maxlen:1] <= NXTBUF;
						SFTBUF[LEN+1'b1] <= 1'b1;			// stop
						SFTBUF[0]        <= 1'b0;			// start
						BITCNT           <= BW'(LEN) + BW'(STPLEN);
						EXDATA           <= 1'b0;
						WCNT             <= WIDTH - 1'b1;
						DRCNT            <= 1'b1;
						SD               <= 1'b0;			// start bit
					end
					else
						DRCNT <= 1'b0;
				end
				else begin
					SD               <= SFTBUF[1];
					SFTBUF[maxlen:0] <= SFTBUF[maxlen+1:1];
					SFTBUF[LEN]      <= 1'b1;
					BITCNT           <= BITCNT - 1'b1;
					WCNT             <= WIDTH - 1'b1;
				end
			end
			else
				WCNT <= WCNT - 1'b1;
		end
	end
end

assign BUFEMP = ~EXDATA & ~WRITE;

endmodule
