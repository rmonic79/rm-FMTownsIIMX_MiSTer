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
//  Analog palettes: 0xFD90 code, 0xFD92 blue, 0xFD94 red, 0xFD96 green.
//  Two 16-colour palettes (one per layer) and one of 256.
//
//  From the original VHDL, same ports.
//
//  It is written on sclk and read for the video on vclk; in the core both get
//  clk_sys (FmTowns.sv). Each side keeps its own reset release synchroniser.
//
//  Compared with the reference, crtc.cpp:35-60 (reset values), 85-140 (write,
//  routing by PLT) and 142-190 (read):
//  - PLT = 00 16-colour palette of layer 0, 10 of layer 1, 01 and 11 the
//    256-colour one. It matches;
//  - 16 colours: the high nibble is kept and read back with the low one at
//    zero (Set16: v&0xF0; Get16: &0xF0). It matches;
//  - 256 colours: whole bytes. It matches.
//
//  ----------------------------------------------------------------------
//  TWO DEFECTS FIXED
//
//  1) THE READ BACK OF 0xFD90 WITH PLT AT 16 COLOURS GAVE ONLY THE LOW NIBBLE.
//     The original returned "0000" & code(3:0) when PLT was 00 or 10. The
//     reference always reads back the whole code
//     (`data=state.palette.codeLatch`, crtc.cpp:1431-1433), whatever PLT is.
//
//  2) THE START VALUES OF THE PALETTES HELD ONLY AT POWER-UP. In the original
//     they were the initial values of the signals, not in the reset: a reset
//     left the palettes as they were. The reference puts them back to the
//     start values in AnalogPalette::Reset, called by the reset of the CRTC:
//     16 colours with the standard set (0, 8 or F per component), 256 colours
//     all at 0xFF. MAME does not touch them at reset (only cleared at
//     construction): Tsugaru counts, which does it explicitly.
//  ----------------------------------------------------------------------
//
//  HOW THE START VALUES ARE WRITTEN.
//
//  A memory with reset cannot be in RAM: Quartus makes it in registers (some
//  6,500 registers and 9,500 ALUTs for this module alone). So the palettes are
//  memories WITHOUT reset, written in a block of their own and read with the
//  registered address, the same scheme as the original and as PATRAM.sv
//  (which Quartus puts in RAM). The start values are written by a counter:
//  one entry per sclk pulse in the 256 pulses after the release of the reset,
//  as memclr does with the SDRAM.
//
//  Those 256 pulses do not overlap the BIOS, and the data comes from the ROM
//  in use (fmt_sys.rom, at 0x1C0000 of boot.rom): the only writes to the
//  palettes (`mov dx,0xFD90`) are at 0xFFFE1581 and 0xFFFE245F, in 32-bit
//  code. From the reset vector (JMP FC00:01E8) the BIOS stays in real mode,
//  does dozens of I/Os and a `rep movsb` of 0x600 bytes before going to
//  protected mode: more than 1,536 steps, each of at least one clock pulse.
//============================================================================

module anapal
(
	input        cs,
	input  [1:0] addr,
	input        rd,
	input        wr,
	output [7:0] rdat,
	input  [7:0] wdat,
	output       doe,
	input  [1:0] plt,

	input  [7:0] c8in,
	output [7:0] c8red,
	output [7:0] c8grn,
	output [7:0] c8blu,

	input  [3:0] c41in,
	output [3:0] c41red,
	output [3:0] c41grn,
	output [3:0] c41blu,

	input  [3:0] c42in,
	output [3:0] c42red,
	output [3:0] c42grn,
	output [3:0] c42blu,

	input        sclk,
	input        vclk,
	input        rstn
);

// ---------------------------------------------------------------- reset per domain
// The register is synchronous and its output acts as asynchronous reset: it is
// the release synchroniser scheme, on purpose (as in tvideo.sv and
// videocont.sv).
/* verilator lint_off SYNCASYNCNET */
reg [1:0] rstn_s_sr;
reg [1:0] rstn_v_sr;

always @(posedge sclk or negedge rstn) begin
	if(!rstn) rstn_s_sr <= 2'b00;
	else      rstn_s_sr <= {rstn_s_sr[0], 1'b1};
end
wire rstn_s = rstn_s_sr[1];

always @(posedge vclk or negedge rstn) begin
	if(!rstn) rstn_v_sr <= 2'b00;
	else      rstn_v_sr <= {rstn_v_sr[0], 1'b1};
end
wire rstn_v = rstn_v_sr[1];
/* verilator lint_on SYNCASYNCNET */

// ---------------------------------------------------------------- start palette
// crtc.cpp:39-54, with the high nibble: index 1 blue, 2 red, 4 green; bit 3
// of the index picks full intensity (F) instead of half (8).
function automatic [3:0] def16(input [3:0] idx, input integer bitcol);
	def16 = idx[bitcol] ? (idx[3] ? 4'hF : 4'h8) : 4'h0;
endfunction

// ---------------------------------------------------------------- palette
reg [7:0] C8RPAL [0:255];
reg [7:0] C8GPAL [0:255];
reg [7:0] C8BPAL [0:255];

reg [3:0] C41RPAL [0:15];
reg [3:0] C41GPAL [0:15];
reg [3:0] C41BPAL [0:15];
reg [3:0] C42RPAL [0:15];
reg [3:0] C42GPAL [0:15];
reg [3:0] C42BPAL [0:15];

reg [7:0] regaddr8;
wire [3:0] regaddr4 = regaddr8[3:0];

always @(posedge sclk or negedge rstn_s) begin
	if(!rstn_s)
		regaddr8 <= 8'h00;
	else if(cs && wr && addr == 2'b00)
		regaddr8 <= wdat;
end

// ---------------------------------------------------------------- start values
// One entry per pulse in the 256 pulses after the release of the reset (see
// the header). The 16-colour palettes use the 4 low bits: each of the 16
// entries is written 16 times with the same value.
reg  [8:0] initcnt;
wire       initing = ~initcnt[8];
wire [7:0] initidx = initcnt[7:0];

always @(posedge sclk or negedge rstn_s) begin
	if(!rstn_s)      initcnt <= 9'd0;
	else if(initing) initcnt <= initcnt + 9'd1;
end

// ---------------------------------------------------------------- write
// PLT 00 16-colour palette of layer 0, 10 of layer 1, 01 and 11 the 256 one.
wire cpu_b = cs & wr & (addr == 2'b01);
wire cpu_r = cs & wr & (addr == 2'b10);
wire cpu_g = cs & wr & (addr == 2'b11);
wire sel41 = (plt == 2'b00);
wire sel42 = (plt == 2'b10);
wire sel8  = ~sel41 & ~sel42;

wire [7:0] wa8  = initing ? initidx      : regaddr8;
wire [3:0] wa4  = initing ? initidx[3:0] : regaddr4;
wire [7:0] wd8  = initing ? 8'hFF        : wdat;
wire [3:0] wd4r = initing ? def16(initidx[3:0], 1) : wdat[7:4];
wire [3:0] wd4g = initing ? def16(initidx[3:0], 2) : wdat[7:4];
wire [3:0] wd4b = initing ? def16(initidx[3:0], 0) : wdat[7:4];

always @(posedge sclk) begin
	if(initing | (cpu_b & sel8))  C8BPAL[wa8]  <= wd8;
	if(initing | (cpu_r & sel8))  C8RPAL[wa8]  <= wd8;
	if(initing | (cpu_g & sel8))  C8GPAL[wa8]  <= wd8;
	if(initing | (cpu_b & sel41)) C41BPAL[wa4] <= wd4b;
	if(initing | (cpu_r & sel41)) C41RPAL[wa4] <= wd4r;
	if(initing | (cpu_g & sel41)) C41GPAL[wa4] <= wd4g;
	if(initing | (cpu_b & sel42)) C42BPAL[wa4] <= wd4b;
	if(initing | (cpu_r & sel42)) C42RPAL[wa4] <= wd4r;
	if(initing | (cpu_g & sel42)) C42GPAL[wa4] <= wd4g;
end

// ---------------------------------------------------------------- read from the CPU
// The palettes are read as `q <= RAM[addr]`, the address taken at the edge and
// the data out in the clock after (see PATRAM.sv: indexing the array with a
// registered address made Quartus add a bypass to every copy). The address is
// the one regaddr8 takes at this edge, so the data is at rdat in the same
// clock as before; only the entry written in that very clock reads back old
// for one clock, and no read follows its write that closely.
wire [7:0] regaddr8_n = (cs && wr && addr == 2'b00) ? wdat : regaddr8;
wire [3:0] regaddr4_n = regaddr8_n[3:0];

reg [7:0] cpu8b,  cpu8r,  cpu8g;
reg [3:0] cpu41b, cpu41r, cpu41g;
reg [3:0] cpu42b, cpu42r, cpu42g;

always @(posedge sclk) begin
	cpu8b  <= C8BPAL[regaddr8_n];
	cpu8r  <= C8RPAL[regaddr8_n];
	cpu8g  <= C8GPAL[regaddr8_n];
	cpu41b <= C41BPAL[regaddr4_n];
	cpu41r <= C41RPAL[regaddr4_n];
	cpu41g <= C41GPAL[regaddr4_n];
	cpu42b <= C42BPAL[regaddr4_n];
	cpu42r <= C42RPAL[regaddr4_n];
	cpu42g <= C42GPAL[regaddr4_n];
end

wire [7:0] r1dat = (plt == 2'b00) ? {cpu41b, 4'h0} :
                   (plt == 2'b10) ? {cpu42b, 4'h0} : cpu8b;
wire [7:0] r2dat = (plt == 2'b00) ? {cpu41r, 4'h0} :
                   (plt == 2'b10) ? {cpu42r, 4'h0} : cpu8r;
wire [7:0] r3dat = (plt == 2'b00) ? {cpu41g, 4'h0} :
                   (plt == 2'b10) ? {cpu42g, 4'h0} : cpu8g;

// 0xFD90 always reads back the whole code (defect 1)
assign rdat = (addr == 2'b00) ? regaddr8 :
              (addr == 2'b01) ? r1dat :
              (addr == 2'b10) ? r2dat : r3dat;
assign doe  = cs & rd;

// ---------------------------------------------------------------- video output
// Read as above, the pixel number taken at the edge and the colour out in the
// clock after. No reset: these are the read ports of the palette block RAM,
// whose address register has no asynchronous clear. A pixel that reads the
// entry the CPU writes in that same clock shows the old colour for that dot.
reg [7:0] c8red_q,  c8grn_q,  c8blu_q;
reg [3:0] c41red_q, c41grn_q, c41blu_q;
reg [3:0] c42red_q, c42grn_q, c42blu_q;

always @(posedge vclk) begin
	c8red_q  <= C8RPAL[c8in];
	c8grn_q  <= C8GPAL[c8in];
	c8blu_q  <= C8BPAL[c8in];
	c41red_q <= C41RPAL[c41in];
	c41grn_q <= C41GPAL[c41in];
	c41blu_q <= C41BPAL[c41in];
	c42red_q <= C42RPAL[c42in];
	c42grn_q <= C42GPAL[c42in];
	c42blu_q <= C42BPAL[c42in];
end

assign c8red  = c8red_q;
assign c8grn  = c8grn_q;
assign c8blu  = c8blu_q;

assign c41red = c41red_q;
assign c41grn = c41grn_q;
assign c41blu = c41blu_q;

assign c42red = c42red_q;
assign c42grn = c42grn_q;
assign c42blu = c42blu_q;

endmodule
