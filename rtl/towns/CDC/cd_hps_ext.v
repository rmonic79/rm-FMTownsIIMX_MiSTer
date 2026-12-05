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
//  CD mailbox to the HPS.
//
//  It is the way the CD cores of MiSTer talk to the ARM: not the sd_lba block
//  interface, but a channel of their OWN on the extension bus, with two user
//  commands.
//
//  How the full round goes:
//    1. the core puts in cd_out what it needs (sector number) and toggles the
//       handshake bit cd_out[48];
//    2. the ARM, at every round of user_io_poll(), queries UIO_CD_GET and
//       reads a request COUNTER: if it has changed, there is something to do;
//    3. the ARM reads the request (sub-command GET_CMD) and asks the core
//       whether it can deliver (sub-command GET_SEND_DATA -> data_ready);
//    4. the ARM reads the sector from the SD and PUSHES it into the core with
//       user_io_file_tx_data(), that is the normal loading path -- and it is
//       the one that makes the loading bar appear;
//    5. for the answer the ARM uses UIO_CD_SET and the core sees cd_in[48]
//       change.
//
//  The sector data does not go through here: only request and status. The
//  data comes from ioctl_download with a dedicated index.
//============================================================================

module cd_hps_ext
(
	input             clk_sys,
	inout      [35:0] EXT_BUS,

	// to the core: status/answer word from the ARM, bit 48 = handshake
	output reg [48:0] cd_in,
	// from the core: request, bit 48 = handshake (the core toggles it to ask)
	input      [48:0] cd_out,
	// the core is ready to receive a data sector / a CDDA block
	input             cd_data_ready,
	input             cdda_ready,
	// The ARM has already read the request that is now on cd_out.
	//
	// IT KEEPS THE CORE FROM TAKING A SECTOR OF AN EARLIER READ. The round of
	// the ARM is always the same (fmtowns_poll): it reads the request counter,
	// if it has changed it reads the request, then asks whether there is room,
	// then reads the sector from the card and pushes it. If a new read starts
	// AFTER it has asked whether there is room, the sector it is about to push
	// is the one from before, and the ring would take it for the first of the
	// new read: wrong data and no error.
	// With this the core knows that a delivery begun while cd_ack is high was
	// decided AFTER the current request was read, so it is its own.
	output            cd_ack
);

// Map of the extension bus, the same for every core that uses it.
wire [15:0] io_din   = EXT_BUS[31:16];
wire        io_strobe= EXT_BUS[33];
wire        io_enable= EXT_BUS[34];

reg  [15:0] io_dout;
reg         dout_en;
assign EXT_BUS[15:0] = io_dout;
assign EXT_BUS[32]   = dout_en;

localparam [15:0] CD_GET = 16'h34;   // ARM -> core: read request/status
localparam [15:0] CD_SET = 16'h35;   // ARM -> core: deliver response

// sub-commands of CD_GET
localparam [1:0] GET_CMD       = 2'd0;   // what the request is
localparam [1:0] GET_SEND_DATA = 2'd1;   // are you ready to receive

reg [15:0] cmd;
reg  [7:0] byte_cnt;
// request counter: it changes at every toggle of cd_out[48].
// It starts at zero like the handshake bit of the core, so at power-up the
// ARM does not see a request that was never made.
reg  [7:0] cd_req   = 8'd0;
reg        old_cd   = 1'b0;
reg  [1:0] sub;
reg        sub_type;
// Value of the counter when the ARM read the request, and copy of the request
// delivered: so the three words it reads are of the same instant even if the
// core changes one in the middle.
reg  [7:0] seen_req = 8'd0;
reg [47:0] cmd_shadow = 48'd0;

assign cd_ack = (seen_req == cd_req) && (old_cd == cd_out[48]);

always @(posedge clk_sys) begin
	// Every toggle of bit 48 is ONE new request. It is counted instead of held
	// in a flag, so the ARM notices even if two arrive between one of its
	// rounds and the next.
	old_cd <= cd_out[48];
	if(old_cd ^ cd_out[48]) cd_req <= cd_req + 8'd1;

	if(~io_enable) begin
		// End of the transaction. If it was a write from the ARM, the handshake
		// toggles HERE: the answer is complete and the core can read it all
		// together. It must be done before clearing cmd, otherwise the branch
		// is never reached.
		if(cmd == CD_SET) cd_in[48] <= ~cd_in[48];
		cmd      <= 16'd0;
		byte_cnt <= 8'd0;
		dout_en  <= 1'b0;
		io_dout  <= 16'd0;
	end
	else if(io_strobe) begin
		io_dout <= 16'd0;
		if(~&byte_cnt) byte_cnt <= byte_cnt + 8'd1;

		if(byte_cnt == 8'd0) begin
			cmd <= io_din;
			// the first answer byte to CD_GET is the counter: so the ARM sees
			// at once whether there is something to do
			dout_en <= (io_din == CD_GET) || (io_din == CD_SET);
			if(io_din == CD_GET) io_dout <= {8'd0, cd_req};
		end
		// Past the eighth word there is nothing more to read or write: without
		// this limit byte_cnt[2:0] would come back to 2 at the tenth round and
		// reload io_dout with a word already read. It is the same guard as the
		// other CD cores (byte_cnt[9:3] there, [7:3] here).
		else if(byte_cnt[7:3] == 5'd0) begin
			case(cmd)
				CD_GET: begin
					if(byte_cnt == 8'd1) begin
						// sub-command: bits 1:0 = which, bit 2 = data type
						sub      <= io_din[1:0];
						sub_type <= io_din[2];
					end
					else begin
						case(sub)
							GET_CMD: case(byte_cnt[2:0])
								3'd2: begin
									// The ARM is reading the request: from
									// here on what it delivers belongs to this
									// read. The copy serves the two words
									// that follow.
									io_dout    <= cd_out[15:0];
									cmd_shadow <= cd_out[47:0];
									seen_req   <= cd_req;
								end
								3'd3: io_dout <= cmd_shadow[31:16];
								3'd4: io_dout <= cmd_shadow[47:32];
								default: io_dout <= 16'd0;
							endcase
							GET_SEND_DATA:
								io_dout <= {15'd0, sub_type ? cd_data_ready : cdda_ready};
							default: io_dout <= 16'd0;
						endcase
					end
				end

				CD_SET: case(byte_cnt[2:0])
					3'd1: cd_in[15:0]  <= io_din;
					3'd2: cd_in[31:16] <= io_din;
					3'd3: cd_in[47:32] <= io_din;
					default: ;
				endcase

				default: ;
			endcase
		end
	end
end

endmodule
