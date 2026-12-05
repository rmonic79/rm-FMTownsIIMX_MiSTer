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
//  ROM loader: takes the bytes the HPS sends with ioctl and assembles them
//  into 32-bit words for the SDRAM.
//
//  From the original VHDL, same ports in the same order.
//
//  HOW IT WORKS. The bytes come one at a time, each with its address. Bits 1:0
//  of the address tell in which position of the word the byte goes: 00, 01
//  and 10 accumulate in `wdat`, and on byte 11 the word is complete and the
//  write is requested (`wr`). It waits for the `ack` of the memory, gives the
//  ack to the HPS and waits for its strobe to drop before going on.
//
//  ----------------------------------------------------------------------
//  FOUND READING IT
//
//  1) THE BYTE PATH IS GONE: it was connected to nothing. The original had
//     three more outputs -- `bwaddr`, `bwdat`, `bwr` -- for a byte-by-byte
//     write in parallel with the word one, but its top did not connect them
//     and synthesis removed them anyway. Here the module has its 15 ports and
//     no more (the original had 18).
//
//  2) BYTES 0, 1 AND 2 ARE PROCESSED TWICE. For those three bytes the machine
//     gives the ack and stays in read without waiting for `ini_wr` to drop;
//     but in FmTowns.sv the strobe falls only the cycle AFTER seeing the ack
//     (edge detector on ldr_ack). In the cycle between, `ini_wr` is still high
//     with the same address, and the byte is written again. It is harmless --
//     same address, same data, the word does not change -- and the edge
//     detector still sees one edge only. Kept as it is. The fourth byte does
//     the full handshake (ST_WRITE -> ST_WAIT).
//
//  3) THE RESET IN THE MIDDLE OF A WORD IS CLOSED ELSEWHERE. The reset branch
//     clears `wdat`: a reset arriving between the first and the fourth byte
//     let a word with up to three zero bytes into the SDRAM. This module is on
//     `ldr_rstn`, which in TOWNSMiSTer.sv does not depend on the system reset
//     (ldr_rstn_raw = deprstn), so the reset of the OSD or of a mount does not
//     touch it.
//  ----------------------------------------------------------------------
//============================================================================

module inicopy #(parameter int AWIDTH = 20)
(
	input               ini_en,
	input  [AWIDTH-1:0] ini_addr,
	input               ini_oe,
	input         [7:0] ini_wdat,
	input               ini_wr,
	output reg          ini_ack,
	input               ini_done,

	output [AWIDTH-1:2] wraddr,
	output reg   [31:0] wdat,
	output              aen,
	output reg          wr,
	input               ack,
	output              done,

	input               clk,
	input               rstn
);

typedef enum logic [1:0] {
	ST_READ,
	ST_WRITE,
	ST_WAIT
} state_t;
state_t state;

assign aen    = ini_oe;
assign wraddr = ini_addr[AWIDTH-1:2];
assign done   = ini_done;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		wdat    <= 32'h00000000;
		state   <= ST_READ;
		wr      <= 1'b0;
		ini_ack <= 1'b0;
	end
	else begin
		wr      <= 1'b0;
		ini_ack <= 1'b0;
		case(state)
			ST_READ: begin
				if(ini_en && ini_wr) begin
					case(ini_addr[1:0])
						2'b00: begin wdat[7:0]   <= ini_wdat; ini_ack <= 1'b1; end
						2'b01: begin wdat[15:8]  <= ini_wdat; ini_ack <= 1'b1; end
						2'b10: begin wdat[23:16] <= ini_wdat; ini_ack <= 1'b1; end
						2'b11: begin
							// word complete: the write is requested
							wdat[31:24] <= ini_wdat;
							wr          <= 1'b1;
							state       <= ST_WRITE;
						end
					endcase
				end
			end

			ST_WRITE: begin
				if(ack) begin
					ini_ack <= 1'b1;
					state   <= ST_WAIT;
				end
			end

			ST_WAIT: begin
				// it goes on only once the HPS has lowered the strobe
				if(!ini_wr) state <= ST_READ;
			end

			default: state <= ST_READ;
		endcase
	end
end

endmodule
