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
// cd_direct -- CD sectors read by the core itself from the image mounted in
// the CD slot, through the block interface of hps_io (sd_lba/sd_rd/sd_ack/
// sd_buff). It is the way the core read the CD before the ARM channel
// (commit 183c0eb): the fetch machine below is the one of cdif.sv at 183c0eb^,
// same states, same delay of 15 before every request, same receive window on
// the ack, same rule of closing the sector on the byte count.
//
// Towards cdif it offers the same signals as the ARM channel (cd_hps_ext plus
// the download index 252): cdif does not know which of the two is feeding it.
//   cd_out     request of cdif: first sector plus a toggle bit
//   cd_ack     the current request has been taken
//   cd_data_ready (from cdif) there is room in the ring and the read is open
//   cd_wr/cd_addr/cd_dat  the bytes of one 2352-byte sector, address from 0
//
// The main answers a read of the CD slot with ONE whole 2352-byte sector
// (blksz = 2352 for disk 2, arm/patches/0001-fmtowns-cd-sector-blocks.patch),
// so sd_blk_cnt stays 0 and sd_buff_addr is already the offset in the sector.
//============================================================================

module cd_direct #(
	parameter int CLKHZ = 66_666_667   // the system clock, Hz
)(
	input  [48:0] cd_out,
	output        cd_ack,
	input         cd_data_ready,
	output        cd_wr,
	output [13:0] cd_addr,
	output  [7:0] cd_dat,

	output [31:0] mist_lba,
	output        mist_rd,
	input         mist_ack,
	input  [13:0] mist_bufaddr,
	input   [7:0] mist_buffdout,
	input         mist_buffwr,

	input         clk,
	input         rstn
);

localparam int T_HPS      = CLKHZ/1000*167;   // longest wait for an HPS ack, 167 ms (11133222 cycles at 66,67 MHz)
localparam [12:0] SECBYTES = 13'd2352;

typedef enum logic [2:0] {
	FS_IDLE, FS_DELAY, FS_REQ, FS_ACK1, FS_ACK0
} fstate_t;
fstate_t   fs;

reg [31:0] fetch_lba;
reg        seen;              // toggle bit of the request being served
reg [12:0] rcv_cnt;
reg  [4:0] req_dly;
reg [23:0] wd_hps;
reg        mist_rd_r;
reg [31:0] mist_lba_r;

assign mist_lba = mist_lba_r;
assign mist_rd  = mist_rd_r;

// A request is taken only between two transactions: while one is in flight
// (FS_ACK1/FS_ACK0) its bytes belong to the previous request, and cd_ack low
// makes cdif drop them whole (dlv_ok is taken at the byte with address 0).
assign cd_ack = (seen == cd_out[48]);

// Receive window, from cdif.sv at 183c0eb^: the bus of sd_buff is shared by
// every slot, so only the ack of OUR slot says the bytes are ours; it is
// extended by 8 cycles because hps_io registers sd_buff_wr after the ack drops.
reg [7:0] ack_x;
always @(posedge clk or negedge rstn) begin
	if(!rstn) ack_x <= 8'h00;
	else      ack_x <= {ack_x[6:0], mist_ack};
end
wire ack_win = mist_ack | (|ack_x);

wire fill_en = ack_win &&
               ((fs == FS_DELAY) || (fs == FS_REQ) || (fs == FS_ACK1) || (fs == FS_ACK0));

assign cd_wr   = mist_buffwr && fill_en;
assign cd_addr = mist_bufaddr;
assign cd_dat  = mist_buffdout;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		fs         <= FS_IDLE;
		fetch_lba  <= 32'd0;
		seen       <= 1'b0;
		rcv_cnt    <= 13'd0;
		req_dly    <= 5'd0;
		wd_hps     <= 24'd0;
		mist_rd_r  <= 1'b0;
		mist_lba_r <= 32'd0;
	end
	else begin
		if(mist_buffwr && fill_en && rcv_cnt != SECBYTES) rcv_cnt <= rcv_cnt + 13'd1;

		case(fs)
			FS_IDLE: begin
				if(seen != cd_out[48]) begin
					// new read: start from its first sector
					seen      <= cd_out[48];
					fetch_lba <= cd_out[31:0];
				end
				else if(cd_data_ready) begin
					req_dly <= 5'd15;
					fs      <= FS_DELAY;
				end
			end

			FS_DELAY: begin
				if(seen != cd_out[48]) fs <= FS_IDLE;
				else if(!mist_ack) begin
					if(req_dly != 5'd0) req_dly <= req_dly - 5'd1;
					else                fs      <= FS_REQ;
				end
			end

			FS_REQ: begin
				if(seen != cd_out[48]) fs <= FS_IDLE;
				else begin
					mist_lba_r <= fetch_lba;
					rcv_cnt    <= 13'd0;
					mist_rd_r  <= 1'b1;
					wd_hps     <= T_HPS[23:0];
					fs         <= FS_ACK1;
				end
			end

			FS_ACK1: begin
				if(mist_ack) begin mist_rd_r <= 1'b0; fs <= FS_ACK0; end
				else if(wd_hps != 0) wd_hps <= wd_hps - 24'd1;
				else begin
					mist_rd_r <= 1'b0;
					req_dly   <= 5'd15;
					fs        <= FS_DELAY;
				end
			end

			FS_ACK0: begin
				if(rcv_cnt >= SECBYTES) begin
					if(seen == cd_out[48]) fetch_lba <= fetch_lba + 32'd1;
					fs <= FS_IDLE;
				end
				else if(!ack_win) begin
					// short transaction: the same sector again
					req_dly <= 5'd15;
					fs      <= FS_DELAY;
				end
			end

			default: fs <= FS_IDLE;
		endcase
	end
end

endmodule
