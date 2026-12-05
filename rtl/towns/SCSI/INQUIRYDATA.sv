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
//  INQUIRY answer data of the emulated SCSI disk (scsidev).
//
//  From the original VHDL, same ports.
//
//  Compared with Tsugaru (scsi.cpp:1370-1420, MakeInquiryData, case
//  SCSIDEVICE_HARDDISK) and with MAME (t10sbc.cpp:153-160):
//      byte 0 peripheral type 0x00 (direct access)        it matches
//      byte 1 0x00 (not removable)                        it matches
//      bytes 8-15 vendor, 16-31 product, 32-35 revision: they are the identity
//      of the disk, each its own ("TSUGARU"/"HARDDISK", " SEAGATE" in MAME,
//      "MiSTer"/"virtualHDD"/"0000" here). They stay.
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: byte 4 (additional length) 0x24 -> 0x00.
//
//  Tsugaru puts 0 (`dat[4]=0;`) and MAME clears the whole buffer and does not
//  write byte 4, so it is 0 there too. The original declared 0x24 = 36 more
//  bytes, that is 41 in all, while the table has 44: consistent with nothing.
//  ----------------------------------------------------------------------
//
//  LEFT AS IT WAS: byte 2 (version) at 0x00: Tsugaru says 1 (SCSI-1), MAME 5
//  (SPC-3). The two references do not agree.
//============================================================================

module INQUIRYDATA
(
	input      [7:0] addr,
	output reg [7:0] data,

	input            clk
);

always @(posedge clk) begin
	case(addr)
		8'h00: data <= 8'h00;	// DASD
		8'h01: data <= 8'h00;	// not removable
		8'h02: data <= 8'h00;	// version
		8'h03: data <= 8'h00;
		8'h04: data <= 8'h00;	// additional length, as in both references
		8'h05: data <= 8'h00;
		8'h06: data <= 8'h00;
		8'h07: data <= 8'h00;
		8'h08: data <= 8'h4d;	// M
		8'h09: data <= 8'h69;	// i
		8'h0a: data <= 8'h53;	// S
		8'h0b: data <= 8'h54;	// T
		8'h0c: data <= 8'h65;	// e
		8'h0d: data <= 8'h72;	// r
		8'h0e: data <= 8'h20;
		8'h0f: data <= 8'h20;
		8'h10: data <= 8'h76;	// v
		8'h11: data <= 8'h69;	// i
		8'h12: data <= 8'h72;	// r
		8'h13: data <= 8'h74;	// t
		8'h14: data <= 8'h75;	// u
		8'h15: data <= 8'h61;	// a
		8'h16: data <= 8'h6c;	// l
		8'h17: data <= 8'h48;	// H
		8'h18: data <= 8'h44;	// D
		8'h19: data <= 8'h44;	// D
		8'h1a: data <= 8'h20;
		8'h1b: data <= 8'h20;
		8'h1c: data <= 8'h20;
		8'h1d: data <= 8'h20;
		8'h1e: data <= 8'h20;
		8'h1f: data <= 8'h20;
		8'h20: data <= 8'h30;	// 0
		8'h21: data <= 8'h30;
		8'h22: data <= 8'h30;
		8'h23: data <= 8'h30;
		8'h24: data <= 8'h30;
		8'h25: data <= 8'h30;
		8'h26: data <= 8'h30;
		8'h27: data <= 8'h30;
		8'h28: data <= 8'h30;
		8'h29: data <= 8'h30;
		8'h2a: data <= 8'h30;
		8'h2b: data <= 8'h30;
		default: data <= 8'h00;
	endcase
end

endmodule
