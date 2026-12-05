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
//  One-sector buffer for the SCSI hard disk, with deferred write.
//
//  It keeps ONE sector in memory and writes it to the image only when
//  really needed: when moving to a different sector, or on an explicit
//  request of synchronisation. `wrote` is the flag "the sector held is
//  dirty". The image is read and written through the HPS (mist_* ports).
//  HPS and SCSI side share the single write port of the memory (below).
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  NOTE THE PARAMETER. `sectwidth` is not the size of the sector: it is the
//  WIDTH OF THE ADDRESS, and the size is 2**sectwidth. The top instantiates it
//  with 9 (`scsibuf #(.sectwidth(9)) HDD_B`), that is 512 bytes. The default
//  written in the original was 512, which would have meant 2**512: it was
//  never used because the top always passes its own, but as a default it is a
//  trap. Here the default is 9, consistent with the only instance there is.
//============================================================================

module scsibuf #(parameter int sectwidth = 9)
(
	output            indisk,
	output reg [63:0] capacity,
	input      [31:0] lba,
	input             rdreq,
	input             wrreq,
	input             syncreq,
	input  [sectwidth-1:0] sectaddr,
	output      [7:0] rddat,
	input       [7:0] wrdat,
	output reg        sectbusy,

	input             mist_mounted,
	input             mist_readonly,
	input      [63:0] mist_imgsize,
	output reg [31:0] mist_lba,
	output reg        mist_rd,
	output reg        mist_wr,
	input             mist_ack,
	input  [sectwidth-1:0] mist_buffaddr,
	input       [7:0] mist_buffdout,
	output      [7:0] mist_buffdin,
	input             mist_buffwr,

	output reg        mist_busyout,
	input             mist_busyin,

	input             clk,
	input             rstn
);

localparam int SECTSIZE = 2**sectwidth;

//----------------------------------------------------------------------------
// States. Each operation has three steps plus a wait:
//   *p  : the HPS interface is busy with another device, wait
//   *   : request raised, wait for the ack
//   *1  : wait for the ack to drop, and then close
// rwrite* is the compound case: first the dirty sector is written out, then
// the new one is read.
//----------------------------------------------------------------------------
typedef enum logic [3:0] {
	ST_IDLE,
	ST_RWRITEP, ST_RWRITE, ST_RWRITE1,
	ST_READP,   ST_READ,   ST_READ1,
	ST_WRITEP,  ST_WRITE,  ST_WRITE1,
	ST_SYNCP,   ST_SYNC,   ST_SYNC1
} state_t;
state_t state;

reg [31:0] curlba;     // sector currently held
reg        wrote;      // the sector held has been modified
reg        indiskb;    // an image is mounted
reg        sectwr;     // write pulse of one byte into the buffer
reg        rdonly;

// Sector memory. Read addresses REGISTERED on both ports: it is the form the
// synthesiser recognises as real memory. With combinational addresses it
// would become 2**sectwidth x 8 flip-flops.
reg  [7:0] ram [0:SECTSIZE-1];
reg [sectwidth-1:0] mist_addr;
reg [sectwidth-1:0] if_addr;

// MOUNT LATCH, OUTSIDE THE RESET. The mount pulse of the HPS lasts one cycle
// and can arrive while sysrstn is low: the CD mount holds the core in reset
// for 65536 cycles (FmTowns.sv, mnt_rst) and the HPS mounts the slots one
// after the other at start-up. Sampled inside the reset branch, as before,
// a mount landing in that window was lost and the HD stayed "absent" until
// mounted again. Same fix as the CD (cdif.sv, cd_size: "NOT cleared by
// rstn"): the latch neither needs nor sees the reset. A mount with size
// zero is the eject.
initial begin
	indiskb  = 1'b0;
	capacity = 64'd0;
	rdonly   = 1'b1;
end
always @(posedge clk) begin
	if(mist_mounted) begin
		indiskb  <= (mist_imgsize != 64'd0);
		capacity <= mist_imgsize;
		rdonly   <= (mist_imgsize == 64'd0) ? 1'b1 : mist_readonly;
	end
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		sectbusy     <= 1'b0;
		mist_lba     <= 32'd0;
		sectwr       <= 1'b0;
		mist_busyout <= 1'b0;
		mist_rd      <= 1'b0;
		mist_wr      <= 1'b0;
		state        <= ST_IDLE;
		// no valid sector in the buffer: a mount that arrives during the
		// reset is covered by this, one that arrives later by the line below
		curlba       <= 32'hffffffff;
	end
	else begin
		sectwr <= 1'b0;

		if(mist_mounted) curlba <= 32'hffffffff;

		case(state)
			ST_IDLE: begin
				mist_rd <= 1'b0;
				mist_wr <= 1'b0;
				if(rdreq && (lba != curlba) && indiskb) begin
					sectbusy <= 1'b1;
					if(wrote) begin
		// dirty sector: first written out, then read
						mist_lba <= curlba;
						if(mist_busyin) state <= ST_RWRITEP;
						else begin
							mist_wr      <= 1'b1;
							mist_busyout <= 1'b1;
							state        <= ST_RWRITE;
						end
					end
					else begin
						mist_lba <= lba;
						curlba   <= lba;
						if(mist_busyin) state <= ST_READP;
						else begin
							mist_rd      <= 1'b1;
							mist_busyout <= 1'b1;
							state        <= ST_READ;
						end
					end
				end
				else if(wrreq && !rdonly && indiskb) begin
					if((lba != curlba) && wrote) begin
						sectbusy <= 1'b1;
						mist_lba <= curlba;
						if(mist_busyin) state <= ST_WRITEP;
						else begin
							mist_wr      <= 1'b1;
							mist_busyout <= 1'b1;
							state        <= ST_WRITE;
						end
					end
					else begin
						curlba <= lba;
						sectwr <= 1'b1;
						wrote  <= 1'b1;
					end
				end
				else if(syncreq && indiskb && wrote) begin
					sectbusy <= 1'b1;
					mist_lba <= curlba;
					if(mist_busyin) state <= ST_SYNCP;
					else begin
						mist_wr      <= 1'b1;
						mist_busyout <= 1'b1;
						state        <= ST_SYNC;
					end
				end
			end

			ST_RWRITEP: if(!mist_busyin) begin
				mist_busyout <= 1'b1;
				mist_wr      <= 1'b1;
				state        <= ST_RWRITE;
			end

			ST_RWRITE: if(mist_ack) begin
				mist_wr <= 1'b0;
				state   <= ST_RWRITE1;
			end

			ST_RWRITE1: if(!mist_ack) begin
				mist_lba <= lba;
				mist_rd  <= 1'b1;
				state    <= ST_READ;
			end

			ST_READP: if(!mist_busyin) begin
				mist_busyout <= 1'b1;
				mist_rd      <= 1'b1;
				state        <= ST_READ;
			end

			ST_READ: if(mist_ack) begin
				mist_rd <= 1'b0;
				state   <= ST_READ1;
			end

			ST_READ1: if(!mist_ack) begin
				sectbusy     <= 1'b0;
				wrote        <= 1'b0;
				mist_busyout <= 1'b0;
				curlba       <= lba;
				state        <= ST_IDLE;
			end

			ST_WRITEP: if(!mist_busyin) begin
				mist_busyout <= 1'b1;
				mist_wr      <= 1'b1;
				state        <= ST_WRITE;
			end

			ST_WRITE: if(mist_ack) begin
				mist_wr <= 1'b0;
				state   <= ST_WRITE1;
			end

			ST_WRITE1: if(!mist_ack) begin
				curlba       <= lba;
				sectwr       <= 1'b1;
				wrote        <= 1'b1;
				sectbusy     <= 1'b0;
				mist_busyout <= 1'b0;
				state        <= ST_IDLE;
			end

			ST_SYNCP: if(!mist_busyin) begin
				mist_busyout <= 1'b1;
				mist_wr      <= 1'b1;
				state        <= ST_SYNC;
			end

			ST_SYNC: if(mist_ack) begin
				mist_wr <= 1'b0;
				state   <= ST_SYNC1;
			end

			ST_SYNC1: if(!mist_ack) begin
				// The buffer still holds curlba, now clean: it keeps its label.
				// The VHDL relabelled it with the requested lba, so that a
				// request arriving during the sync took the written sector as
				// its own.
				sectbusy     <= 1'b0;
				mist_busyout <= 1'b0;
				wrote        <= 1'b0;
				state        <= ST_IDLE;
			end

			default: state <= ST_IDLE;
		endcase
	end
end

// Single write port, shared between HPS and interface: the HPS has priority,
// as it was in the original (elsif).
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		mist_addr <= {sectwidth{1'b0}};
		if_addr   <= {sectwidth{1'b0}};
	end
	else begin
		// sd_buff_wr is shared by every hps_io slot: only the writes of this
		// slot's own transfer (its sd_ack) go into the buffer, as the MiSTer
		// framework does in sys/sd_card.sv:93 (wren_a(sd_ack & sd_buff_wr)).
		// Before, a floppy read from the HPS overwrote the HDD sector buffer.
		if(mist_buffwr && mist_ack) ram[mist_buffaddr] <= mist_buffdout;
		else if(sectwr)             ram[sectaddr]      <= wrdat;

		mist_addr <= mist_buffaddr;
		if_addr   <= sectaddr;
	end
end

assign mist_buffdin = ram[mist_addr];
assign rddat        = ram[if_addr];
assign indisk       = indiskb;

endmodule
