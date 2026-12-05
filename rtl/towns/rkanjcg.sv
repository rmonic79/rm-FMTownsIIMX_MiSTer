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
//  Kanji character generator: 0xCFF94-0xCFF97 in memory, 0xFF94-0xFF97 in
//  I/O. JIS code in 0xCFF94/95, 16-bit pattern per row in 0xCFF96/97.
//
//  From the original VHDL, same ports.
//
//  Compared with Tsugaru (physmem.cpp:148-165 and 250-272, memaccess.cpp:
//  196-219 and 394-400; physmem.h:335-363) and with MAME
//  (towns_video_cff80_r/_w):
//  - writing the low byte of the code brings the row back to 0. It matches;
//  - 0xCFF94 reads as 0x80. It matches;
//  - 0xCFF96 gives the high byte of the pattern, 0xCFF97 the low one and moves
//    to the next row (row+1, modulo 16). The font is in the SDRAM at RAM_FNT,
//    in 16-bit words: word = code*16 + row, that is byte 32*code + 2*row as
//    fontRom[32*ROMCode+row*2] of the reference. It matches;
//  - a read again of the same row does not read the SDRAM again (currdaddr).
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: the high byte of the JIS code is kept on 7 bits.
//
//  The original stored the whole byte. Tsugaru (`JISCodeHigh=data&0x7F`,
//  physmem.cpp:149 and memaccess.cpp:395) and MAME (`towns_kanji_code_h =
//  data & 0x7f`) agree. The font table already used only the seven low bits;
//  what changes is what reads back from 0xCFF9D (rkanjcg2).
//  ----------------------------------------------------------------------
//
//  ----------------------------------------------------------------------
//  THREE MORE DEFECTS FIXED, from the comparison with the bus of the top.
//
//  1) READ OF 0xCFF94 OR 0xCFF95 ALONE: THE CPU HUNG. `mrval` rose only if
//     the read touched bytes 2 or 3, and when rkanjcg is selected the
//     dummyreg of the top is excluded: nobody answered, and the CPU waits for
//     readdatavalid without a timeout. Tsugaru returns 0x80 for 0xCFF94
//     (memaccess.cpp:197-198); now it always answers. 0xCFF95 stays 0x00:
//     Tsugaru falls to the final 0xFF, MAME to its default (0), neither
//     implements it.
//
//  2) I/O READ OF 0xFF96/0xFF97: OLD DATA AND A ROW THAT SKIPPED. iocont
//     holds iord high for the whole read (at least three edges), while here
//     the request was evaluated again at every edge as if it were a pulse:
//     - row not in cache: the read from the SDRAM started but the wait did
//       not reach the CPU, which took the previous pattern;
//     - 0xFF97 with the row in cache: the row advanced at the first edge, at
//       the next edge it was not in cache, another read started and at its
//       end it advanced again. Two rows per read.
//     Now the row advances at the END of the read (the scheme of
//     readdetect.sv) and the top carries `iowait` on the I/O bus, as it does
//     with cmosram. Result, as Tsugaru (physmem.cpp:254-272 and 316-329):
//     0xFF96 gives the high byte, 0xFF97 the low one and then row+1, the
//     16-bit read from 0xFF96 both bytes with a single advance. The BIOS does
//     not use this path (the kanji routine of fmt_sys.rom reads 0xCFF96 and
//     0xCFF97 in memory), but it is the FMR path.
//
//  3) THE WAITS WERE RAISED ON BOTH BUSES. Every operation raised both
//     `mwait` and `iowait`. On the I/O bus a registered wait that stays high
//     after a write, or during an operation started from memory, holds back
//     the next write: the CPU keeps `write` while there is waitrequest and
//     iocont keeps `iowr`, so another peripheral would execute it more than
//     once. Now, as in cmosram, `iowait` is raised only by the I/O read (to
//     which iocont grants the extra cycle before looking at the wait) and
//     `mwait` by the memory operations and the writes.
//  ----------------------------------------------------------------------
//
//  WRITES TO 0xCFF96/97: here they write into the font in the SDRAM. Tsugaru
//  ignores them with a doubt ("Write access enabled? [2] pp.95"), MAME does
//  not map them. Neither implements them: it stays as it was. Two limits of
//  this function of the original, noted and not touched because no reference
//  defines it: the row in cache is not invalidated by a write, and an I/O
//  read arriving while the write to the SDRAM is in progress takes the data
//  in cache.
//
//  THE ROW GOES OUT (cline) AND COMES IN (sline, lineset). They serve
//  rkanjcg2, that is the register TOWNSIO_KANJI_CG_ROW (0xFF9E / 0xCFF9E,
//  databook p.803). In the original top these three ports were NOT
//  connected: the row did not reach rkanjcg2 on read (kcg_cline was driven by
//  nobody) and the row written by rkanjcg2 did not reach here. Now they are
//  connected.
//============================================================================

module rkanjcg #(parameter int awidth = 25)
(
	input               mcs,
	input         [3:0] mbsel,
	input               mrd,
	input               mwr,
	output       [31:0] mrdat,
	input        [31:0] mwdat,
	output reg          mrval,
	output reg          mwait,

	input               iocs,
	input         [3:0] iobsel,
	input               iord,
	input               iowr,
	output       [31:0] iordat,
	input        [31:0] iowdat,
	output              iodoe,
	output reg          iowait,

	output       [15:0] kjcode,
	output        [3:0] cline,
	input         [3:0] sline,
	input               lineset,

	output [awidth-1:0] ramaddr,
	output reg          ramrd,
	output reg          ramwr,
	output reg    [1:0] rambsel,
	input        [15:0] ramrdat,
	output reg   [15:0] ramwdat,
	input               ramdone,

	input               clk,
	input               rstn
);

// base of the font in the SDRAM, in words (RAM_FNT of the address map)
localparam [27:0] RAM_FNT = 28'h0080000;

// Bits 15:8 of the data read are never written: they are constant zero. In
// the original they were in the reset of a 32-bit register, and Quartus made
// them LATCHES on the reset (warning 10240). Here the low part (0x80 of
// 0xCFF94) and the high part (the pattern) are separate registers.
reg   [7:0] mrdat_lo, iordat_lo;
reg  [15:0] mrdat_hi, iordat_hi;
assign mrdat  = {mrdat_hi, 8'h00, mrdat_lo};
assign iordat = {iordat_hi, 8'h00, iordat_lo};

reg  [15:0] jiscode;
wire [12:0] romcode;
reg   [3:0] linenum;
reg  [16:0] currdaddr;

wire [16:0] curaddr = {romcode, linenum};

// I/O read of the low byte of the pattern (0xFF97) in progress
wire io97rd = iocs & iord & iobsel[3];
reg  lio97rd;

localparam [2:0] ST_IDLE      = 3'd0;
localparam [2:0] ST_READ_MEM  = 3'd1;
localparam [2:0] ST_READ_IO   = 3'd2;
localparam [2:0] ST_WRITE_MEM = 3'd3;
localparam [2:0] ST_WRITE_IO  = 3'd4;
reg [2:0] state;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		mwait     <= 1'b0;
		iowait    <= 1'b0;
		mrval     <= 1'b0;
		jiscode   <= 16'h0000;
		linenum   <= 4'h0;
		state     <= ST_IDLE;
		rambsel   <= 2'b00;
		ramwr     <= 1'b0;
		ramrd     <= 1'b0;
		mrdat_lo  <= 8'h00;
		mrdat_hi  <= 16'h0000;
		iordat_lo <= 8'h00;
		iordat_hi <= 16'h0000;
		ramwdat   <= 16'h0000;
		currdaddr <= 17'h00000;
		lio97rd   <= 1'b0;
	end
	else begin
		ramwr <= 1'b0;
		ramrd <= 1'b0;
		mrval <= 1'b0;
		case(state)
			ST_IDLE: begin
				if(mcs && mwr) begin
					if(mbsel[0]) jiscode[15:8] <= {1'b0, mwdat[6:0]};	// & 0x7F
					if(mbsel[1]) begin
						jiscode[7:0] <= mwdat[15:8];
						linenum      <= 4'h0;
					end
					if(mbsel[2] || mbsel[3]) begin
						rambsel <= mbsel[3:2];
						ramwdat <= mwdat[31:16];
						ramwr   <= 1'b1;
						mwait   <= 1'b1;
						state   <= ST_WRITE_MEM;
					end
				end
				else if(mcs && mrd) begin
					if(mbsel[0]) mrdat_lo <= 8'h80;
					if((mbsel[2] || mbsel[3]) && currdaddr != curaddr) begin
						mwait  <= 1'b1;
						ramrd  <= 1'b1;
						state  <= ST_READ_MEM;
					end
					else begin
						// row in cache, or only 0xCFF94/0xCFF95: answer at once
						if(mbsel[3]) linenum <= linenum + 4'h1;
						mrval <= 1'b1;
					end
				end

				if(iocs && iowr) begin
					if(iobsel[0]) jiscode[15:8] <= {1'b0, iowdat[6:0]};	// & 0x7F
					if(iobsel[1]) begin
						jiscode[7:0] <= iowdat[15:8];
						linenum      <= 4'h0;
					end
					if(iobsel[2] || iobsel[3]) begin
						rambsel <= iobsel[3:2];
						ramwdat <= iowdat[31:16];
						ramwr   <= 1'b1;
						mwait   <= 1'b1;
						state   <= ST_WRITE_IO;
					end
				end
				else if(iocs && iord) begin
					if(iobsel[0]) iordat_lo <= 8'h80;
					// row in cache: the data is already in iordat_hi, and the
					// row advances at the end of the read (see below)
					if((iobsel[2] || iobsel[3]) && currdaddr != curaddr) begin
						iowait <= 1'b1;
						ramrd  <= 1'b1;
						state  <= ST_READ_IO;
					end
				end
				else if(lineset)
					linenum <= sline;
			end

			ST_READ_MEM:
				if(ramdone) begin
					mrdat_hi      <= ramrdat;
					iordat_hi     <= ramrdat;
					mrval         <= 1'b1;
					mwait         <= 1'b0;
					currdaddr     <= curaddr;
					if(mbsel[3]) linenum <= linenum + 4'h1;
					state         <= ST_IDLE;
				end

			ST_READ_IO:
				if(ramdone) begin
					mrdat_hi      <= ramrdat;
					iordat_hi     <= ramrdat;
					iowait        <= 1'b0;
					currdaddr     <= curaddr;
					state         <= ST_IDLE;
				end

			ST_WRITE_MEM:
				if(ramdone) begin
					mwait  <= 1'b0;
					if(mbsel[3]) linenum <= linenum + 4'h1;
					state  <= ST_IDLE;
				end

			ST_WRITE_IO:
				if(ramdone) begin
					mwait  <= 1'b0;
					if(iobsel[3]) linenum <= linenum + 4'h1;
					state  <= ST_IDLE;
				end

			default:
				state <= ST_IDLE;
		endcase

		// End of the I/O read of 0xFF97: the row advances here, when iocont
		// has closed the read and the CPU has already taken the data (the
		// scheme of readdetect.sv). iocont holds iord high for the whole read:
		// if the row advanced at the start, the next edges would see the new
		// row not in cache and would do another read and another advance.
		lio97rd <= io97rd;
		if(lio97rd && !io97rd)
			linenum <= linenum + 4'h1;
	end
end

assign ramaddr = {RAM_FNT[awidth-1:17], curaddr};
assign iodoe   = iocs & iord;
assign kjcode  = jiscode;
assign cline   = linenum;

knjjis2rom tbl (
	.jiscode(jiscode),
	.romcode(romcode),
	.clk(clk)
);

endmodule
