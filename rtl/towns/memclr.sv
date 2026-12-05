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
//  Memory clear at power-up, by pages.
//
//  From the original VHDL, same ports name by name.
//
//  It writes one page of 2**COLSIZE at a time, starting from address 0, and
//  waits for WRDONE between one and the next. It ends when the address, adding
//  the page size, wraps to zero: the last page written is therefore
//  2**ADDRWIDTH - 2**COLSIZE, and none is skipped.
//
//  `ADDR` is not in the reset branch, here as in the original, but it is
//  assigned in the first state before any WR.
//============================================================================

module memclr #(
	parameter int ADDRWIDTH = 25,
	parameter int COLSIZE   = 9,
	// Range cleared, in pages: from FIRST up to LAST, LAST excluded. The
	// defaults (0, 0) are the whole memory: from 0 until the address wraps,
	// as before. Both are multiples of the page, 2**COLSIZE.
	parameter [ADDRWIDTH-1:0] FIRST = '0,
	parameter [ADDRWIDTH-1:0] LAST  = '0
)
(
	output reg [ADDRWIDTH-1:0] ADDR,
	output reg                 WR,
	input                      WRDONE,
	output reg                 DONE,

	input                      clk,
	input                      rstn
);

typedef enum logic [1:0] {
	ST_INIT,
	ST_BUSY,
	ST_DONE
} state_t;
state_t state;

reg  [ADDRWIDTH-1:0] curaddr;
wire [ADDRWIDTH-1:0] coladd = {{(ADDRWIDTH-1){1'b0}}, 1'b1} << COLSIZE;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		DONE    <= 1'b0;
		curaddr <= {ADDRWIDTH{1'b0}};
		WR      <= 1'b0;
		state   <= ST_INIT;
	end
	else begin
		WR <= 1'b0;
		case(state)
			ST_INIT: begin
				ADDR    <= FIRST;
				curaddr <= FIRST + coladd;
				WR      <= 1'b1;
				state   <= ST_BUSY;
			end

			ST_BUSY: begin
				if(WRDONE) begin
					if(curaddr == LAST) begin
						// the address has wrapped (LAST = 0) or is at the end of the range: done
						DONE  <= 1'b1;
						state <= ST_DONE;
					end
					else begin
						ADDR    <= curaddr;
						curaddr <= curaddr + coladd;
						WR      <= 1'b1;
					end
				end
			end

			default: ;
		endcase
	end
end

endmodule
