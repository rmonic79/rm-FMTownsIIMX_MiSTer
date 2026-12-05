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
//  ucode_hex_loader -- a microcode image from the SD card into the control
//  store of z486.
//
//  The file is a control store image as text, in the format of rm486ucode.hex
//  (the image in the bitstream): one 40-bit word per line in 10 hex digits, LF
//  or CRLF line ends. On the SD card it is boot1.rom; Main_MiSTer sends it when
//  the core starts (index 0x40, before boot.rom), one byte per wr while dl is
//  high, and it replaces the image of the bitstream.
//
//  A hex digit (0-9, A-F, a-f) shifts into the word of the line, a line feed
//  ends the line, any other byte (the CR of CRLF) is skipped. A line with
//  digits is one word, written at the next address; the end of the download
//  ends a last line that has no line feed.
//
//  The write goes out in the cycle the line ends: the control store (an M10K,
//  ucode_rom) registers address, data and write enable itself, and in that
//  cycle acc still holds the line and nword its address. So there is no copy
//  of either. acc is not cleared between lines: a good line has exactly 10
//  digits, which shift every older one out.
//
//  ready rises at the end of the download only if the file is a control store
//  image: words of exactly 10 digits each, and either 4096 of them (the whole
//  store) or 2560 (as rm486ucode.hex, which leaves the last 1536 words of the
//  store unwritten). Another file, a truncated or a longer one leaves ready
//  low. z486_towns waits for ready only with UCODE_ONBOARD = 0; with the image
//  in the bitstream (UCODE_ONBOARD = 1) the CPU leaves reset when the download
//  ends, ready or not. A new download drops ready until it ends.
//============================================================================
module ucode_hex_loader (
	input             clk,
	input             dl,        // download of the image in progress
	input             wr,        // one byte of it
	input       [7:0] din,
	output            we,
	output     [11:0] waddr,
	output     [39:0] wdata,
	output reg        ready = 1'b0
);

localparam [12:0] WORDS     = 13'd4096;   // depth of the control store (ucode_rom)
localparam [12:0] WORDS_PUB = 13'd2560;   // length of the published file

reg        dl_d  = 1'b0;
reg [39:0] acc   = 40'd0;   // digits of the current line
reg  [3:0] ndig  = 4'd0;    // digits in the current line, stops at 11
reg [12:0] nword = 13'd0;   // lines ended in this download: the next address; stops at WORDS
reg        bad   = 1'b0;    // a line of other than 10 digits, or past WORDS

wire       is_dig = ((din >= 8'h30) && (din <= 8'h39)) ||   // 0-9
                    ((din >= 8'h41) && (din <= 8'h46)) ||   // A-F
                    ((din >= 8'h61) && (din <= 8'h66));     // a-f
wire [3:0] nib    = (din <= 8'h39) ? din[3:0] : (din[3:0] + 4'd9);

wire dl_end   = ~dl & dl_d;
// a line ends at its line feed, or at the end of the download
wire line_end = ((dl & wr & (din == 8'h0A)) | dl_end) & (ndig != 4'd0);
// once past WORDS (nword[12]), bad stays up for the rest of the download
wire line_bad = (ndig != 4'd10) | nword[12];
// lines in the download, the one ending now included
wire [12:0] nline = nword + {12'd0, line_end};

assign we    = line_end & ~line_bad;   // a bad line is never written
assign waddr = nword[11:0];
assign wdata = acc;

always @(posedge clk) begin
	dl_d <= dl;

	if(dl & ~dl_d) ready <= 1'b0;

	if(dl & wr & is_dig) begin
		acc <= {acc[35:0], nib};
		if(ndig != 4'd11) ndig <= ndig + 4'd1;
	end

	if(line_end) begin
		if(~nword[12]) nword <= nword + 13'd1;   // never wraps back into the store
		bad   <= bad | line_bad;
		ndig  <= 4'd0;
	end

	if(dl_end) begin
		ready <= ~(bad | (line_end & line_bad)) &&
		         ((nline == WORDS) || (nline == WORDS_PUB));
		nword <= 13'd0;
		bad   <= 1'b0;
	end
end

endmodule
