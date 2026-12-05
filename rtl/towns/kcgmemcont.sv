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
//  Bridge between the bus of the kanji generator and the SDRAM: one read or
//  one write at a time, with handshake.
//
//  From the original VHDL, same ports.
//
//  Bus side: a read (bus_rd pulse) or a write (bus_wr, held in rx_wr until
//  done) waits for `bdone` from the RAM side, answers with `back`, and when
//  `bdone` drops gives bus_done. RAM side: the request is taken if it stays
//  seen for two cycles, mem_rd or mem_wr is launched, mem_done is waited for,
//  bdone stays high until `back`.
//
//  The two sides have their own clock ports (busclk, memclk), but in the core
//  they get the same clock: FmTowns.sv gives clk_sys to both sysclk and ramclk
//  of TOWNSMiSTer. The reset release is synchronised on each side.
//
//  There is no reference to compare with: it is a detail of the hardware of
//  the core, not of the machine. The parameter `addrlen` is not used in the
//  body.
//============================================================================

module kcgmemcont #(parameter int addrlen = 23)
(
	input      bus_rd,
	input      bus_wr,
	output reg bus_done,
	input      busclk,

	output reg mem_rd,
	output reg mem_wr,
	input      mem_done,
	input      memclk,

	input      rstn
);

// ---------------------------------------------------------------- reset per domain
// The register is synchronous and its output acts as asynchronous reset: it is
// the release synchroniser scheme, on purpose (as in tvideo.sv and
// videocont.sv).
/* verilator lint_off SYNCASYNCNET */
reg [1:0] rstn_bus_sr;
reg [1:0] rstn_mem_sr;

always @(posedge busclk or negedge rstn) begin
	if(!rstn) rstn_bus_sr <= 2'b00;
	else      rstn_bus_sr <= {rstn_bus_sr[0], 1'b1};
end
wire rstn_bus = rstn_bus_sr[1];

always @(posedge memclk or negedge rstn) begin
	if(!rstn) rstn_mem_sr <= 2'b00;
	else      rstn_mem_sr <= {rstn_mem_sr[0], 1'b1};
end
wire rstn_mem = rstn_mem_sr[1];
/* verilator lint_on SYNCASYNCNET */

// ---------------------------------------------------------------- RAM side
localparam [1:0] MST_IDLE  = 2'd0;
localparam [1:0] MST_READ  = 2'd1;
localparam [1:0] MST_WRITE = 2'd2;
localparam [1:0] MST_DONE  = 2'd3;

reg [1:0] mstate;
reg       lrd, lwr;
reg       bdone;
reg       back;
reg       rx_wr;
// A read is held as a level too, from the cycle the bus side takes it to the
// cycle the memory side has done it (bdone), as a write is. The memory side
// used to start a read only with bus_rd seen high at two edges of memclk in a
// row; bus_rd lasts one cycle of busclk (rkanjcg), which covers three edges
// of memclk at 25 and 75 MHz and one with the same clock on the two sides:
// there the read never started.
reg       rx_rd;

always @(posedge memclk or negedge rstn_mem) begin
	if(!rstn_mem) begin
		mstate <= MST_IDLE;
		lrd    <= 1'b0;
		lwr    <= 1'b0;
		mem_rd <= 1'b0;
		mem_wr <= 1'b0;
		bdone  <= 1'b0;
	end
	else begin
		mem_rd <= 1'b0;
		mem_wr <= 1'b0;
		case(mstate)
			MST_IDLE:
				if(lwr && rx_wr) begin
					mem_wr <= 1'b1;
					mstate <= MST_WRITE;
				end
				else if(lrd && rx_rd) begin
					mem_rd <= 1'b1;
					mstate <= MST_READ;
				end
			MST_READ, MST_WRITE:
				if(mem_done) begin
					bdone  <= 1'b1;
					mstate <= MST_DONE;
				end
			MST_DONE:
				if(back) begin
					bdone  <= 1'b0;
					mstate <= MST_IDLE;
				end
		endcase
		lrd <= rx_rd;
		lwr <= rx_wr;
	end
end

// ---------------------------------------------------------------- bus side
localparam [2:0] BST_IDLE  = 3'd0;
localparam [2:0] BST_RWAIT = 3'd1;
localparam [2:0] BST_READ  = 3'd2;
localparam [2:0] BST_WRITE = 3'd3;
localparam [2:0] BST_ACK   = 3'd4;

reg [2:0] bstate;

always @(posedge busclk or negedge rstn_bus) begin
	if(!rstn_bus) begin
		bstate   <= BST_IDLE;
		back     <= 1'b0;
		rx_wr    <= 1'b0;
		rx_rd    <= 1'b0;
		bus_done <= 1'b0;
	end
	else begin
		bus_done <= 1'b0;
		case(bstate)
			BST_IDLE:
				if(bus_rd) begin
					rx_rd  <= 1'b1;
					bstate <= BST_RWAIT;
				end
				else if(bus_wr) begin
					rx_wr  <= 1'b1;
					bstate <= BST_WRITE;
				end
			BST_RWAIT:
				if(bdone) begin
					rx_rd  <= 1'b0;
					back   <= 1'b1;
					bstate <= BST_READ;
				end
			BST_READ:
				if(!bdone) begin
					back     <= 1'b0;
					bus_done <= 1'b1;
					bstate   <= BST_IDLE;
				end
			BST_WRITE:
				if(bdone) begin
					rx_wr  <= 1'b0;
					back   <= 1'b1;
					bstate <= BST_ACK;
				end
			BST_ACK:
				if(!bdone) begin
					back     <= 1'b0;
					bus_done <= 1'b1;
					bstate   <= BST_IDLE;
				end
			default:
				bstate <= BST_IDLE;
		endcase
	end
end

endmodule
