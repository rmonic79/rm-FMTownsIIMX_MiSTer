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
// videocont -- fetch of the video lines from the VRAM in the SDRAM and their
// delivery to the mixer through the line buffers.
//
// From the original VHDL, ports identical name by name and in the same order,
// plus those added at the end (HAJ0/HAJ1 in, POFF/ROWMASK out).
//
// It sits between three things:
//   upstream   CRTCREG (registers) and tvideo, which with HCOMP/VCOMP tell
//              when a line and a frame begin;
//   aside      sdrc_towns2 through the VID port, which is read-only and has
//              the highest priority of the arbiter;
//   downstream tvideo, which reads the line buffers with fram0_addr/fram1_addr.
//
// The buffers (`linebuf`, `linebuf2`, `rlinebuf`) are Altera megafunctions:
// dual-port RAMs with separate clock ports, which both get clk_sys in the
// core.
//
// The VRAM constants come from the address package of the original:
//   VRAM0 = 0100000  P0 = 0100000  P1 = 0110000
//   VRAM1 = 0120000  P0 = 0120000  P1 = 0130000   end = 0140000
//
// WHAT CHANGED, and why (measured on a Verilator bench of the video path,
// against a model of Tsugaru's renderer):
//
// 1. The frame parameters (FA, LO, page, HAJ, bpp) are taken at the START OF
//    THE DISPLAY of the frame, at the first line fetch, not at VCOMP. VCOMP
//    comes one line BEFORE the VSYNC output rises, and the software writes FA
//    and HAJ in the VSYNC interrupt (Splatterhouse: 7 us after the edge), and
//    the sprite engine flips its page at the same edge: everything written
//    there landed one frame late, so the frame showed the page being drawn.
//    Reference: Tsugaru renders a frame with the registers as they are at
//    that moment; on the machine the CRTC loads its counters at display start.
//
// 2. Only the registers that come from the system clock cross into the video
//    clock (two stages). V0EN/V1EN/HCOMP/VCOMP are already on the video clock
//    (tvideo) and are used as they come: delaying them moved the picture down
//    by one line (the fetch enable arrived after the line it was for).
//
// 3. Bank switching of the line buffers: the bank written by a fetch is shown
//    from the line after the fetch line, whatever the vertical zoom. The
//    fetch enable comes from tvideo one line ahead (VID1EN/VID2EN look ahead),
//    so row 0 lands on the first visible line for any ZV.
//
// 4. Frame address units (Databook I-4-28): 4 bytes in 16 colours and in two
//    pages of 32768 colours, 8 bytes in 256 colours and in one page of 32768.
//
// 5. Horizontal wrap of the row (Tsugaru HScrollMask): when the row is a power
//    of two bytes the picture scrolls inside the row: FA gives a start offset
//    inside the row and the row wraps on itself. The whole aligned row is
//    fetched and the offset is applied when the buffer is read. Splatterhouse
//    scrolls its 1024-byte rows this way; read linearly, the right part of the
//    screen showed the next row.
//
// 6. HAJ (horizontal adjust): when HAJ < HDS the row starts (HDS-HAJ)/(ZH+1)
//    pixels in, rounded to bytes (Tsugaru GetVRAMHSkip1X, VRAMHSkipBytes).
//    Splatterhouse alternates HAJ0 between 8A and 88 for its one-pixel scroll.
//
// 7. One page (sifter bit4 = 0): the whole row is read by the layer-0 fetch
//    and the layer-1 fetch is not made: it read the row again 640 words on
//    and wrote it over the first 256 words of the buffer.
//
// 8. The layer-1 fetch starts right after the layer-0 one, at HCOMP, not at
//    the half line: with heavy SDRAM traffic the old schedule finished at 92%
//    of the line, and the line is shorter in the game's mode.
//
// 9. The video side no longer has a clock of its own: vclk is the system
//    clock and the side steps on vce, the dot clock enable of tvideo (the
//    main clock CR1.CLKSEL chooses). The register block, the row walk and
//    the read ports of the line buffers (rdclocken) step on vce exactly as
//    they stepped on the dot clock.
//
// 10. The frame geometry (pixels to skip, offset, row address, words to
//     fetch) is a pipeline of five vce stages, not one combinational cone.
//     On the system clock that cone was 34 ns of logic from q_* to s_flen,
//     2.3 periods of 15 ns (the eleven divider steps alone 22 ns, each a
//     16-bit compare and subtract): the worst path of the whole core, that
//     the fitter could not close and that took its effort away from the CPU
//     (build 19:47: CPU worst -10.9 ns and 9414 failing endpoints, against
//     -5.5 ns worst in the build before, which runs). The values are sampled
//     once per frame, about a millisecond after the software writes the
//     registers: five dots of latency change nothing.
//
// 11. FO0/FO1, the field interval address offsets, were ignored: in the
//     interlaced sets (table I-4-23 sets 3/5/32: 15 kHz, VST 20Ch, FO 80h)
//     both fields showed the rows of field 0. The frame start address of a
//     layer is FA in field 0 and FA + FO in field 1 (Databook I-4-27: "the
//     field interval address offset registers set the gap between field 0
//     and field 1's start address"), FO in the units of FA. FIELD comes from
//     tvideo at the wrap of the vertical counter, lines before the first
//     fetch of the frame where the address is taken. FO = 0 (every
//     non-interlaced set) or FIELD = 0 (every odd VST, and every set while
//     the OSD Interlace option is off: tvideo header 8 keeps FIELD at 0, so
//     both fields show the rows of FA as before) adds nothing.
//
// 12. The 15 kHz Marty output (tvconv.sv, the OSD option). With the TV
//     output on (tv_on) the native fetch stops (V0read/V1read stay low) and
//     the rows go into two rings of six line buffers, one per layer, in the
//     order and at the pace tvconv asks for them: source line j of the TV
//     field (its header 4) into bank j mod 6 of both rings. The SDRAM
//     machine is the same, in two states of its own (ST_TREAD0/1) that
//     write the rings; the frame parameters are a second copy of the s_*
//     ones, taken at tv_sample. See THE 15 kHz MARTY OUTPUT below. With the
//     option off nothing here changes: tv_on, tv_fstart and tv_sample stay
//     low, the rings are never written nor read.
//============================================================================

module videocont #(
	parameter int ADDRWIDTH = 25,
	parameter int COLSIZE   = 9
)(
	input      [10:0] HDS0,
	input      [10:0] HDE0,
	input       [3:0] ZH0,
	input       [3:0] ZV0,
	input      [15:0] FA0,
	input      [15:0] FO0,
	input      [15:0] LO0,
	input       [1:0] CL0,
	input             V0EN,
	input             PAGESEL0,

	input      [10:0] HDS1,
	input      [10:0] HDE1,
	input       [3:0] ZH1,
	input       [3:0] ZV1,
	input      [15:0] FA1,
	input      [15:0] FO1,
	input      [15:0] LO1,
	input       [1:0] CL1,
	input             PMODE,
	input             single_page,
	input             V1EN,
	input             PAGESEL1,

	input             HCOMP,
	input             HHCOMP,
	input             VCOMP,

	output reg [ADDRWIDTH-1:0] ram_addr,
	output reg  [COLSIZE-1:0]  ram_blen,
	output reg                 ram_rd,
	input                      ram_rval,
	input       [COLSIZE-1:0]  ram_num,
	input              [15:0]  ram_rdat,
	input                      ram_done,

	input      [10:0] fram0_addr,
	output     [15:0] fram0_data,
	output      [3:0] fram0r_data,

	input      [10:0] fram1_addr,
	output     [15:0] fram1_data,
	output      [3:0] fram1r_data,

	input             vclk,       // the system clock, as rclk
	input             vce,        // dot clock enable (tvideo dotce): the video side steps when it is high
	input             rclk,
	input             rstn,

	// added: horizontal adjust in, pixel offset and row mask out (to tvideo)
	input      [10:0] HAJ0,
	input      [10:0] HAJ1,
	output reg [10:0] POFF0,
	output reg [10:0] POFF1,

	// added: the field of the frame, from tvideo (see 11 in the header):
	// in field 1 the frame starts FO later than FA
	input             FIELD,

	// added: the 15 kHz Marty output (see 12 in the header), from and to
	// tvconv; VDS/VDE for the walker's vertical windows, RMODE for the packer
	input             tv_on,
	input             tv_fstart,       // a TV field starts: back to source line 0
	input             tv_sample,       // take the frame parameters, start fetching
	input       [9:0] tv_a,            // first source line tvconv still reads
	input      [10:0] tv_vref,         // CRTC half line of source line 0
	input             tv_rmode,
	input      [10:0] VDS0,
	input      [10:0] VDE0,
	input      [10:0] VDS1,
	input      [10:0] VDE1,
	input      [10:0] tv0_addr,        // the rings read: word inside the row, bank
	input       [2:0] tv0_bank,
	output     [15:0] tv0_data,
	output reg  [5:0] tv0_bval,        // the bank holds a line of the layer
	input      [10:0] tv1_addr,
	input       [2:0] tv1_bank,
	output     [15:0] tv1_data,
	output reg  [5:0] tv1_bval,
	output reg [10:0] tv_poff0,        // the field's pixel offsets, as POFF0/POFF1
	output reg [10:0] tv_poff1
);

reg  [9:0] ROWMASK0;
reg  [8:0] ROWMASK1;
reg  [9:0] wrapmask0;   // partial read of a wrapping row: the fetch wraps at the row end (0 = no wrap)
reg  [9:0] wrapmask1;

localparam [27:0] RAM_VRAM0   = 28'h0100000;
localparam [27:0] RAM_VRAM0P0 = 28'h0100000;
localparam [27:0] RAM_VRAM0P1 = 28'h0110000;
localparam [27:0] RAM_VRAM1   = 28'h0120000;
localparam [27:0] RAM_VRAM1P0 = 28'h0120000;
localparam [27:0] RAM_VRAM1P1 = 28'h0130000;
localparam [27:0] RAM_VRAMEND = 28'h0140000;

localparam [2:0] ST_IDLE   = 3'd0,
                 ST_READ0  = 3'd1,
                 ST_READ1  = 3'd3,
                 ST_TREAD0 = 3'd5,     // the rings of the TV output (header, 12): bit 2
                 ST_TREAD1 = 3'd7;

reg [ADDRWIDTH-1:0] curH0addr, curH1addr;
reg                 V0read, V1read;
reg           [3:0] ZHcount0, ZHcount1;
reg                 ramsel0, ramsel1;       // bank being written by the current / last fetch
reg                 dsel0, dsel1;           // bank shown: the one written by the last fetch, from the line after it
reg                 started0, started1;     // first fetch of the frame done
reg                 started;                // first fetch of the frame, of either layer: the parameters of BOTH layers are taken then
reg [ADDRWIDTH-1:0] s_row0, s_row1;         // the frame parameters of the two layers, taken in the same clock
reg          [10:0] s_poff0, s_poff1;
reg           [9:0] s_rmask0, s_wrap0, s_wrap1;
reg           [8:0] s_rmask1;
reg     [COLSIZE:0] s_flen0, s_flen1;
reg                 v0pend, v1pend;
reg           [2:0] state;
reg          [10:0] remain;                 // words still to fetch of the current row
reg           [9:0] woff;                   // where the current burst lands in the line buffer
reg [ADDRWIDTH-1:0] fetchaddr;              // SDRAM word address of the current burst
reg           [9:0] blen_now;               // length of the current burst (512 max)
reg     [COLSIZE:0] flen0, flen1;           // words to fetch per row, per layer

//----------------------------------------------------------------------------
// RESET RELEASE, SYNCHRONISED PER DOMAIN.
//----------------------------------------------------------------------------
/* verilator lint_off SYNCASYNCNET */
reg [1:0] rstn_r_sr, rstn_v_sr;
always @(posedge rclk or negedge rstn) begin
	if(!rstn) rstn_r_sr <= 2'b00;
	else      rstn_r_sr <= {rstn_r_sr[0], 1'b1};
end
always @(posedge vclk or negedge rstn) begin
	if(!rstn) rstn_v_sr <= 2'b00;
	else      rstn_v_sr <= {rstn_v_sr[0], 1'b1};
end
wire rstn_r = rstn_r_sr[1];
wire rstn_v = rstn_v_sr[1];
/* verilator lint_on SYNCASYNCNET */

//----------------------------------------------------------------------------
// REGISTERS FROM THE SYSTEM CLOCK. They are written by the CPU (and PAGESEL1
// by the sprite engine). The values are USED once per frame, at the first
// fetch of the frame, which comes about a millisecond after the VSYNC
// interrupt where the software writes them: no write is in flight at that
// moment.
// They used to be taken "into the video clock" through two stages of
// registers on vce. vclk, rclk and the system clock are one clock
// (FmTowns.sv), and CRTCREG, rvidreg and the sprite engine drive these
// inputs from registers on it, so the two stages were 308 flip-flops of
// delay: the values are now seen two dots earlier, which changes nothing at
// the fetch where they are taken. The q_ names stay for the cones below.
//----------------------------------------------------------------------------
wire [10:0] q_HDS0 = HDS0, q_HDE0 = HDE0, q_HDS1 = HDS1, q_HDE1 = HDE1, q_HAJ0 = HAJ0, q_HAJ1 = HAJ1;
wire  [3:0] q_ZH0 = ZH0, q_ZV0 = ZV0, q_ZH1 = ZH1, q_ZV1 = ZV1;
wire [15:0] q_FA0 = FA0, q_LO0 = LO0, q_FA1 = FA1, q_LO1 = LO1;
wire  [1:0] q_CL0 = CL0, q_CL1 = CL1;
wire        q_PAGESEL0 = PAGESEL0, q_PAGESEL1 = PAGESEL1, q_PMODE = PMODE, q_single_page = single_page;

// frame start address of the field: FA, plus FO in field 1 (header, 11). In
// the units of FA, 16 bits like FA: the sum wraps where FA wraps.
wire [15:0] fa0_f = q_FA0 + (FIELD ? FO0 : 16'd0);
wire [15:0] fa1_f = q_FA1 + (FIELD ? FO1 : 16'd0);

//----------------------------------------------------------------------------
// Geometry of a layer, from the synchronised registers (a pipeline of five
// vce stages, see GEOMETRY PIPELINE below; sampled once per frame at the
// first fetch).
//   bpp        Tsugaru GetPageBitsPerPixel (crtc.cpp:644-672)
//   rowlen_w   words per row: LO*2 in two pages, LO*4 in one page
//              (Tsugaru GetPageBytesPerLine: LO*4 bytes, doubled in one page)
//   fa_w       FA in words: Databook I-4-28
//   pow2       the row is a power of two bytes: it wraps on itself (HScrollMask)
//   skip_px    (HDS-HAJ)/(ZH+1) pixels, rounded down to whole bytes (Tsugaru)
//   poff_px    pixel offset applied when the buffer is read: skip, plus the
//              part of FA inside the row when the row wraps
//   row0_w     word address of row 0 (page base included)
//   flen       words to fetch per row
//----------------------------------------------------------------------------
// n / (z+1), z = 0..15, as n * ceil(2^15 / (z+1)) >> 15: exact for every n
// below 2048 and every z (checked against floor(n/(z+1)), all 32768 cases).
// One multiply per layer in stage 2 and the shift in stage 3 (GEOMETRY
// PIPELINE below), the same two vce stages the restoring division took.
function automatic [15:0] rcp15(input [3:0] z);
	case(z)
		4'd0:  rcp15 = 16'd32768;  4'd1:  rcp15 = 16'd16384;  4'd2:  rcp15 = 16'd10923;  4'd3:  rcp15 = 16'd8192;
		4'd4:  rcp15 = 16'd6554;   4'd5:  rcp15 = 16'd5462;   4'd6:  rcp15 = 16'd4682;   4'd7:  rcp15 = 16'd4096;
		4'd8:  rcp15 = 16'd3641;   4'd9:  rcp15 = 16'd3277;   4'd10: rcp15 = 16'd2979;   4'd11: rcp15 = 16'd2731;
		4'd12: rcp15 = 16'd2521;   4'd13: rcp15 = 16'd2341;   4'd14: rcp15 = 16'd2185;   default: rcp15 = 16'd2048;
	endcase
endfunction

// the pipeline registers (GEOMETRY PIPELINE below), both layers
reg [10:0] g1_n0, g1_n1;          // 1: dots to skip, HDS - HAJ
reg  [3:0] g1_z0, g1_z1;          //    zoom ZH
reg [10:0] g1_dw0, g1_dw1;        //    pixels shown (dispw)
reg [10:0] g1_hofs0, g1_hofs1;    //    FA inside a wrapping row, in pixels (hofs_px)
reg [25:0] g2_p0, g2_p1;          // 2: dots to skip times rcp15(ZH): the pixels to skip in bits 25:15
reg [10:0] g3_px0, g3_px1;        // 3: the pixels to skip (skippx)
reg [10:0] g4_pxb0, g4_pxb1;      // 4: skippx in whole bytes
reg [10:0] g4_dws0, g4_dws1;      //    words needed, skip included (dispwords_s)
reg        g4_part0, g4_part1;    //    partial read of a wrapping row
reg [10:0] g5_poff0, g5_poff1;    // 5: pixel offset when the buffer is read
reg [17:0] g5_row0, g5_row1;      //    word address of row 0 inside the page
reg [10:0] g5_dws0, g5_dws1;
reg        g5_part0, g5_part1;

function automatic is_pow2_12(input [11:0] v);
	is_pow2_12 = (v != 12'd0) && ((v & (v - 12'd1)) == 12'd0);
endfunction

// layer 0
wire        bpp0_16 = ( q_single_page && q_CL0 == 2'b10) || (!q_single_page && q_CL0 == 2'b01);
wire        bpp0_8  = ( q_single_page && q_CL0 == 2'b11);
wire  [1:0] shift0  = bpp0_16 ? 2'd0 : bpp0_8 ? 2'd1 : 2'd2;          // pixels per word: 1, 2, 4
wire [11:0] rowlen0 = q_single_page ? {q_LO0[9:0], 2'b00} : {1'b0, q_LO0[9:0], 1'b0};   // words, up to 4095
wire        pow2_0  = is_pow2_12(rowlen0) && (rowlen0 <= 12'd512);   // wrap only when the row fits the buffer read window
wire [17:0] fa0_w   = (bpp0_8 || (bpp0_16 && q_single_page)) ? {fa0_f, 2'b00} : {1'b0, fa0_f, 1'b0};
wire [11:0] rmask0  = rowlen0 - 12'd1;
wire [10:0] skipdots0 = (q_HAJ0 < q_HDS0) ? (q_HDS0 - q_HAJ0) : 11'd0;
wire [10:0] skippx0   = g3_px0;                                                   // skipdots0 / (ZH0+1), stage 3
wire [10:0] skippx0_b = bpp0_16 ? skippx0 : bpp0_8 ? skippx0 : {skippx0[10:1], 1'b0};   // whole bytes: 4 bpp rounds to 2 px
wire [10:0] hofs0_px  = pow2_0 ? ({fa0_w[10:0] & {rmask0[10:0]}} << shift0) : 11'd0;      // FA inside the row, in pixels
wire [19:0] hwid0     = {9'd0, q_HDE0 - q_HDS0};
wire [10:0] dispw0    = hwid0[10:0] >> ((q_ZH0 == 4'd0) ? 4'd0 : (q_ZH0 <= 4'd2) ? 4'd1 : (q_ZH0 <= 4'd6) ? 4'd2 : (q_ZH0 <= 4'd14) ? 4'd3 : 4'd4);   // pixels shown (zoom rounded as the VHDL did)
// A wrapping row longer than the display is read in part: from FA to the end
// of the row and on from the start of the row, only the words the display
// needs (partial). A wrapping row shorter than the display is read whole and
// repeated by the buffer wrap, as before.
wire [10:0] dispwords0_s = (g1_dw0 + skippx0_b + 11'd7) >> shift0;   // words needed, HAJ skip included (into stage 4)
wire        partial0   = pow2_0 && ({1'b0, dispwords0_s} < rowlen0);   // (into stage 4)
wire [10:0] poff0_px  = g4_part0 ? g4_pxb0 : (g4_pxb0 + g1_hofs0);    // (into stage 5)
wire [17:0] row0_w    = (pow2_0 && !g4_part0) ? (fa0_w & ~{6'd0, rmask0}) : fa0_w;   // (into stage 5)
wire [10:0] dispwords0 = (g1_dw0 + g5_poff0 + 11'd7) >> shift0;      // words the display will read, offset included
wire [COLSIZE:0] flen0_w = g5_part0 ? g5_dws0[COLSIZE:0] : pow2_0 ? rowlen0[COLSIZE:0] : ((dispwords0 > 11'd640) ? 10'd640 : dispwords0[COLSIZE:0]);

// layer 1
wire        bpp1_16 = ( q_single_page && q_CL1 == 2'b10) || (!q_single_page && q_CL1 == 2'b01);
wire  [1:0] shift1  = bpp1_16 ? 2'd0 : 2'd2;
wire [11:0] rowlen1 = {1'b0, q_LO1[9:0], 1'b0};
wire        pow2_1  = is_pow2_12(rowlen1) && (rowlen1 <= 12'd512);
wire [17:0] fa1_w   = {1'b0, fa1_f, 1'b0};
wire [11:0] rmask1  = rowlen1 - 12'd1;
wire [10:0] skipdots1 = (q_HAJ1 < q_HDS1) ? (q_HDS1 - q_HAJ1) : 11'd0;
wire [10:0] skippx1   = g3_px1;                                                   // skipdots1 / (ZH1+1), stage 3
wire [10:0] skippx1_b = bpp1_16 ? skippx1 : {skippx1[10:1], 1'b0};
wire [10:0] hofs1_px  = pow2_1 ? ({fa1_w[10:0] & {rmask1[10:0]}} << shift1) : 11'd0;
wire [19:0] hwid1     = {9'd0, q_HDE1 - q_HDS1};
wire [10:0] dispw1    = hwid1[10:0] >> ((q_ZH1 == 4'd0) ? 4'd0 : (q_ZH1 <= 4'd2) ? 4'd1 : (q_ZH1 <= 4'd6) ? 4'd2 : (q_ZH1 <= 4'd14) ? 4'd3 : 4'd4);
wire [10:0] dispwords1_s = (g1_dw1 + skippx1_b + 11'd7) >> shift1;   // (into stage 4)
wire        partial1   = pow2_1 && ({1'b0, dispwords1_s} < rowlen1);   // (into stage 4)
wire [10:0] poff1_px  = g4_part1 ? g4_pxb1 : (g4_pxb1 + g1_hofs1);    // (into stage 5)
wire [17:0] row1_w    = (pow2_1 && !g4_part1) ? (fa1_w & ~{6'd0, rmask1}) : fa1_w;   // (into stage 5)
wire [10:0] dispwords1 = (g1_dw1 + g5_poff1 + 11'd7) >> shift1;
wire [COLSIZE:0] flen1_w = g5_part1 ? g5_dws1[COLSIZE:0] : pow2_1 ? rowlen1[COLSIZE:0] : ((dispwords1 > 11'd512) ? 10'd512 : dispwords1[COLSIZE:0]);

//----------------------------------------------------------------------------
// GEOMETRY PIPELINE. From the synchronised registers to the frame parameters
// in five vce stages:
//   1  the dots to skip (HDS - HAJ), the zoom, the pixels shown and
//      the FA offset inside a wrapping row                          g1
//   2  skipdots * rcp15(ZH), one multiply (was six divider steps)  g2
//   3  bits 25:15 of it: skippx, skipdots / (ZH+1)                  g3
//   4  skippx in whole bytes, words needed, partial read            g4
//   5  pixel offset and row word address                            g5
// The words to fetch (flen) and the row address with the page base are
// combinational from stage 5 into the s_* / curH / POFF / ROWMASK / wrapmask
// registers, as the whole cone was before. No stage is more than a few
// adders deep. What a stage reads from q_* directly (bpp, row length, FA,
// display width) is stable for a frame like everything else here.
//----------------------------------------------------------------------------

always @(posedge vclk or negedge rstn_v) begin
	if(!rstn_v) begin
		{g1_n0, g1_z0, g1_dw0, g1_hofs0, g1_n1, g1_z1, g1_dw1, g1_hofs1} <= '0;
		{g2_p0, g2_p1} <= '0;
		{g3_px0, g3_px1} <= '0;
		{g4_pxb0, g4_dws0, g4_part0, g4_pxb1, g4_dws1, g4_part1} <= '0;
		{g5_poff0, g5_row0, g5_dws0, g5_part0, g5_poff1, g5_row1, g5_dws1, g5_part1} <= '0;
	end
	else if(vce) begin
		g1_n0 <= skipdots0;  g1_z0 <= q_ZH0;  g1_dw0 <= dispw0;  g1_hofs0 <= hofs0_px;
		g1_n1 <= skipdots1;  g1_z1 <= q_ZH1;  g1_dw1 <= dispw1;  g1_hofs1 <= hofs1_px;
		g2_p0 <= g1_n0 * rcp15(g1_z0);
		g2_p1 <= g1_n1 * rcp15(g1_z1);
		g3_px0 <= g2_p0[25:15];
		g3_px1 <= g2_p1[25:15];
		g4_pxb0 <= skippx0_b;  g4_dws0 <= dispwords0_s;  g4_part0 <= partial0;
		g4_pxb1 <= skippx1_b;  g4_dws1 <= dispwords1_s;  g4_part1 <= partial1;
		g5_poff0 <= poff0_px;  g5_row0 <= row0_w;  g5_dws0 <= g4_dws0;  g5_part0 <= g4_part0;
		g5_poff1 <= poff1_px;  g5_row1 <= row1_w;  g5_dws1 <= g4_dws1;  g5_part1 <= g4_part1;
	end
end

// row stride in words (Tsugaru GetPageBytesPerLine, halved)
wire [15:0] LINEADD1 = q_PMODE ? q_LO0 : {q_LO0[14:0], 1'b0};
wire [15:0] LINEADD2 = q_PMODE ? q_LO1 : {q_LO1[14:0], 1'b0};
localparam [ADDRWIDTH-1:0] STEP_2 = {{(ADDRWIDTH-18){1'b0}}, 18'h20000};	// half of the VRAM
localparam [ADDRWIDTH-1:0] STEP_4 = {{(ADDRWIDTH-19){1'b0}}, 19'h40000};	// the whole VRAM
wire [ADDRWIDTH-1:0] la1x   = {{(ADDRWIDTH-17){1'b0}}, LINEADD1, 1'b0};
wire [ADDRWIDTH-1:0] la2x   = {{(ADDRWIDTH-17){1'b0}}, LINEADD2, 1'b0};
wire [ADDRWIDTH-1:0] row0x  = {{(ADDRWIDTH-18){1'b0}}, g5_row0};
wire [ADDRWIDTH-1:0] row1x  = {{(ADDRWIDTH-18){1'b0}}, g5_row1};
wire [ADDRWIDTH-1:0] base0  = q_PMODE ? (q_PAGESEL0 ? RAM_VRAM0P1[ADDRWIDTH-1:0] : RAM_VRAM0P0[ADDRWIDTH-1:0]) : RAM_VRAM0[ADDRWIDTH-1:0];
wire [ADDRWIDTH-1:0] base1  = q_PAGESEL1 ? RAM_VRAM1P1[ADDRWIDTH-1:0] : RAM_VRAM1P0[ADDRWIDTH-1:0];

//----------------------------------------------------------------------------
// Video side: advance of the current line and fetch request.
// The fetch requested at HCOMP fills a bank during the line that starts; that
// bank is shown from the NEXT line (dsel follows ramsel one HCOMP later).
// V0EN/V1EN come from tvideo one line ahead, so the first fetch is made two
// HCOMPs before the first visible line and row 0 is shown on it.
//----------------------------------------------------------------------------
reg [ADDRWIDTH-1:0] nxtaddr;

always @(posedge vclk or negedge rstn_v) begin
	if(!rstn_v) begin
		curH0addr <= '0;
		curH1addr <= '0;
		ZHcount0  <= 4'd0;
		ZHcount1  <= 4'd0;
		ramsel0   <= 1'b0;
		ramsel1   <= 1'b0;
		dsel0     <= 1'b0;
		dsel1     <= 1'b0;
		started0  <= 1'b0;
		started1  <= 1'b0;
		started   <= 1'b0;
		s_row0 <= '0; s_row1 <= '0; s_poff0 <= '0; s_poff1 <= '0; s_rmask0 <= '0; s_rmask1 <= '0; s_wrap0 <= '0; s_wrap1 <= '0; s_flen0 <= '0; s_flen1 <= '0;
		V0read    <= 1'b0;
		V1read    <= 1'b0;
		POFF0     <= 11'd0;
		POFF1     <= 11'd0;
		ROWMASK0  <= 10'h3FF;
		ROWMASK1  <= 9'h1FF;
		wrapmask0 <= 10'd0;
		wrapmask1 <= 10'd0;
		flen0     <= '0;
		flen1     <= '0;
	end
	else if(vce) begin
		V0read <= 1'b0;
		V1read <= 1'b0;

		if(VCOMP) begin	// frame start: the next fetch of each layer is its row 0
			started0 <= 1'b0;
			started1 <= 1'b0;
			started  <= 1'b0;
			ZHcount0 <= 4'd0;
			ZHcount1 <= 4'd0;
		end
		else if(HCOMP) begin	// end of line
			dsel0 <= ramsel0;
			dsel1 <= ramsel1;
			// The frame parameters of BOTH layers (row 0 address, pixel offset,
			// row wrap, fetch length) are taken in ONE clock, at the first fetch
			// of the frame whichever layer makes it. The layer that starts now
			// uses the values of this clock, the other one, when it starts, the
			// copy taken now. Before, each layer took its own parameters at its
			// own first fetch: two instants, 4 lines apart when VDS0 != VDS1
			// (Truxton II), and the two layers could see different registers.
			if(!started && (V0EN || (V1EN && q_PMODE))) begin
				started  <= 1'b1;
				s_row0   <= base0 + row0x;
				s_poff0  <= g5_poff0;
				s_rmask0 <= (pow2_0 && !g5_part0) ? rmask0[9:0] : 10'h3FF;
				s_wrap0  <= g5_part0 ? rmask0[9:0] : 10'd0;
				s_flen0  <= flen0_w;
				s_row1   <= base1 + row1x;
				s_poff1  <= g5_poff1;
				s_rmask1 <= (pow2_1 && !g5_part1) ? rmask1[8:0] : 9'h1FF;
				s_wrap1  <= g5_part1 ? rmask1[9:0] : 10'd0;
				s_flen1  <= flen1_w;
			end
			if(V0EN) begin
				if(ZHcount0 == 4'd0) begin
					ramsel0  <= ~ramsel0;
					ZHcount0 <= q_ZV0;
					if(!started0) begin
						// first fetch of this layer: the parameters of the frame (see above)
						started0  <= 1'b1;
						curH0addr <= started ? s_row0   : (base0 + row0x);
						POFF0     <= started ? s_poff0  : g5_poff0;
						ROWMASK0  <= started ? s_rmask0 : ((pow2_0 && !g5_part0) ? rmask0[9:0] : 10'h3FF);
						wrapmask0 <= started ? s_wrap0  : (g5_part0 ? rmask0[9:0] : 10'd0);
						flen0     <= started ? s_flen0  : flen0_w;
					end
					else begin
						nxtaddr   = curH0addr + la1x;
						if(q_PMODE) curH0addr <= (nxtaddr >= RAM_VRAM1[ADDRWIDTH-1:0])
						                       ? (nxtaddr - STEP_2) : nxtaddr;
						else      curH0addr <= (nxtaddr >= RAM_VRAMEND[ADDRWIDTH-1:0])
						                       ? (nxtaddr - STEP_4) : nxtaddr;
					end
					V0read <= ~tv_on;   // not while the rings are fed (header, 12)
				end
				else ZHcount0 <= ZHcount0 - 4'd1;
			end
			if(V1EN && q_PMODE) begin	// in one page the row is read once, by the layer-0 fetch
				if(ZHcount1 == 4'd0) begin
					ramsel1  <= ~ramsel1;
					ZHcount1 <= q_ZV1;
					if(!started1) begin
						started1  <= 1'b1;
						curH1addr <= started ? s_row1   : (base1 + row1x);
						POFF1     <= started ? s_poff1  : g5_poff1;
						ROWMASK1  <= started ? s_rmask1 : ((pow2_1 && !g5_part1) ? rmask1[8:0] : 9'h1FF);
						wrapmask1 <= started ? s_wrap1  : (g5_part1 ? rmask1[9:0] : 10'd0);
						flen1     <= started ? s_flen1  : flen1_w;
					end
					else begin
						nxtaddr   = curH1addr + la2x;
						curH1addr <= (nxtaddr >= RAM_VRAMEND[ADDRWIDTH-1:0])
						             ? (nxtaddr - STEP_2) : nxtaddr;
					end
					V1read <= ~tv_on;
				end
				else ZHcount1 <= ZHcount1 - 4'd1;
			end
		end
	end
end

//----------------------------------------------------------------------------
// SDRAM side: one read per layer per row, in bursts that never cross a
// column (512 words) of the SDRAM: the row is walked with a remainder, so a
// row of any length up to 1023 words starting at any column is read whole
// (the old two-piece split lost the second piece when column + length
// reached 1024: one row in four of a 640-word one-page row came back 128
// words long).
//----------------------------------------------------------------------------
// A partial read of a wrapping row (wmask != 0) also stops at the end of the
// row and goes on from its start: such a row is a power of two of at most 512
// words, aligned, so it never crosses a column.
wire  [9:0] wmask    = state[2] ? (state[1] ? t_wrap1 : t_wrap0) :
                       (state == ST_READ1) ? wrapmask1 : wrapmask0;
wire [10:0] room_col = 11'd512 - {2'd0, fetchaddr[COLSIZE-1:0]};        // words to the end of the column
wire [10:0] room_row = {1'b0, wmask} + 11'd1 - {1'b0, fetchaddr[9:0] & wmask};   // words to the end of the row
wire [10:0] room     = (wmask != 10'd0 && room_row < room_col) ? room_row : room_col;
wire [10:0] burstlen = (remain < room) ? remain : room;                   // 1..512
wire [ADDRWIDTH-1:0] nextaddr = fetchaddr + {{(ADDRWIDTH-10){1'b0}}, blen_now};
wire                 rowend   = (wmask != 10'd0) && ((nextaddr[9:0] & wmask) == 10'd0);

always @(posedge rclk or negedge rstn_r) begin
	if(!rstn_r) begin
		v0pend    <= 1'b0;
		v1pend    <= 1'b0;
		state     <= ST_IDLE;
		ram_addr  <= '0;
		ram_rd    <= 1'b0;
		ram_blen  <= '0;
		remain    <= 11'd0;
		woff      <= 10'd0;
		fetchaddr <= '0;
		blen_now  <= 10'd0;
		t0pend    <= 1'b0;
		t1pend    <= 1'b0;
	end
	else begin
		ram_rd <= 1'b0;
		if(V0read) v0pend <= 1'b1;
		if(V1read) v1pend <= 1'b1;
		if(T0read) t0pend <= 1'b1;
		if(T1read) t1pend <= 1'b1;

		case(state)
		ST_IDLE: begin
			if(v0pend) begin
				fetchaddr <= curH0addr;
				remain    <= {1'b0, flen0};
				woff      <= 10'd0;
				state     <= ST_READ0;
			end
			else if(v1pend) begin
				fetchaddr <= curH1addr;
				remain    <= {1'b0, flen1};
				woff      <= 10'd0;
				state     <= ST_READ1;
			end
			// the rings of the TV output (header, 12), after the native rows
			else if(t0pend) begin
				fetchaddr <= tw_addr0;
				remain    <= {1'b0, t_flen0};
				woff      <= 10'd0;
				state     <= ST_TREAD0;
			end
			else if(t1pend) begin
				fetchaddr <= tw_addr1;
				remain    <= {1'b0, t_flen1};
				woff      <= 10'd0;
				state     <= ST_TREAD1;
			end
		end

		ST_READ0, ST_READ1, ST_TREAD0, ST_TREAD1: begin
			if(remain == 11'd0) begin
				case(state)
				ST_READ0:  v0pend <= 1'b0;
				ST_READ1:  v1pend <= 1'b0;
				ST_TREAD0: t0pend <= 1'b0;
				default:   t1pend <= 1'b0;
				endcase
				state <= ST_IDLE;
			end
			else if(!ram_rd && blen_now == 10'd0) begin
				// issue the next burst
				ram_addr <= fetchaddr;
				ram_blen <= burstlen[COLSIZE-1:0];   // 512 -> 0
				blen_now <= burstlen[9:0];
				ram_rd   <= 1'b1;
			end
			else if(ram_done) begin
				remain    <= remain - {1'b0, blen_now};
				woff      <= woff + blen_now;
				fetchaddr <= rowend ? (nextaddr - {{(ADDRWIDTH-11){1'b0}}, 1'b0, wmask} - {{(ADDRWIDTH-1){1'b0}}, 1'b1}) : nextaddr;   // back to the start of the row
				blen_now  <= 10'd0;
			end
		end

		default: state <= ST_IDLE;
		endcase
	end
end

//----------------------------------------------------------------------------
// Write into the line buffers. Two banks per layer: the line just read goes
// into bank ramselx, the mixer reads bank dselx (the one of the last fetch,
// from the next line).
//----------------------------------------------------------------------------
wire in_read0 = (state == ST_READ0);
wire in_read1 = (state == ST_READ1);

wire wr00 = (in_read0 && !ramsel0) ? ram_rval : 1'b0;
wire wr01 = (in_read1 && !ramsel1) ? ram_rval : 1'b0;
wire wr10 = (in_read0 &&  ramsel0) ? ram_rval : 1'b0;
wire wr11 = (in_read1 &&  ramsel1) ? ram_rval : 1'b0;

wire [9:0] wraddr2 = woff + {1'b0, ram_num[8:0]};
wire [8:0] wraddr  = wraddr2[8:0];

// the mixer's word index, offset and wrapped inside the row (tvideo adds the
// pixel offset itself, so that the sub-word selection follows; here the word
// index only wraps)
wire  [9:0] rd0 = fram0_addr[9:0] & ROWMASK0;
wire  [8:0] rd1 = fram1_addr[8:0] & ROWMASK1;

wire [15:0] fram0_data0, fram0_data1, fram1_data0, fram1_data1;

linebuf2 buf00 (.data(ram_rdat), .rdaddress(rd0), .rdclock(vclk), .rdclocken(vce),
                .wraddress(wraddr2), .wrclock(rclk), .wren(wr00), .q(fram0_data0));
linebuf  buf01 (.data(ram_rdat), .rdaddress(rd1), .rdclock(vclk), .rdclocken(vce),
                .wraddress(wraddr),  .wrclock(rclk), .wren(wr01), .q(fram1_data0));
linebuf2 buf10 (.data(ram_rdat), .rdaddress(rd0), .rdclock(vclk), .rdclocken(vce),
                .wraddress(wraddr2), .wrclock(rclk), .wren(wr10), .q(fram0_data1));
linebuf  buf11 (.data(ram_rdat), .rdaddress(rd1), .rdclock(vclk), .rdclocken(vce),
                .wraddress(wraddr),  .wrclock(rclk), .wren(wr11), .q(fram1_data1));

// the bank shown is the one of the last fetch (dsel = ramsel one line later);
// no gating on V0EN/V1EN here: the mixer already draws a layer only inside
// its window and with its page shown
assign fram0_data = dsel0 ? fram0_data1 : fram0_data0;
assign fram1_data = dsel1 ? fram1_data1 : fram1_data0;

//----------------------------------------------------------------------------
// THE 15 kHz MARTY OUTPUT (header, 12). Two rings of six line buffers, one
// per layer, fed with the source lines tvconv asks for: source line j of the
// TV field goes to bank j mod 6 of both rings. The frame parameters of the
// two layers are taken at tv_sample from the geometry pipeline, as the
// native first fetch takes them (in the 31 kHz family the TV field starts
// with the CRTC frame and tv_sample comes 2 ms later, after the VSYNC
// interrupt has written FA). The walker then steps the frame lines above
// VREF through the layers' windows without fetching (a layer whose window
// starts above the picture: its row pointer advances as the CRTC's would)
// and from source line 0 on fetches, line by line, the row of layer 0 and,
// in two pages, of layer 1, when the line is inside the layer's vertical
// window (otherwise the bank is marked empty and the mixer leaves the layer
// out), as long as the ring has room: line j is fetched when j < tv_a + 6,
// tv_a being the first line tvconv still reads. The row pointers follow the
// native walk: row 0 at the layer's first line, then one row every ZV + 1
// lines. The fetch is the SDRAM machine above, in ST_TREAD0/1, which write
// the rings instead of the native banks.
//
// FM-R plane mode (RMODE: the four 1-bit planes tvideo reads from rlinebuf
// one bit a pixel): the ring is 16 bits a word, so the packer turns the
// four plane words of sixteen pixels (consecutive in the row: word 4g + p
// is plane p of pixels 16g..16g+15, the first pixel in the high bit of each
// byte, which the rlinebuf write reverses) into four words of four pixels,
// four bits each, the first pixel low and the planes as the bits of the
// nibble: the layout of the native 4 bpp page, which tvconv reads as 16
// colours. The packed words are written in the four clocks after the
// group's last plane arrives, one a clock, as the words come in.
//----------------------------------------------------------------------------
localparam [3:0] TW_IDLE = 4'd0, TW_PRE = 4'd1, TW_L0 = 4'd2, TW_W0A = 4'd3, TW_W0 = 4'd4,
                 TW_L1 = 4'd5, TW_W1A = 4'd6, TW_W1 = 4'd7, TW_NEXT = 4'd8;
reg           [3:0] tw_st;
reg                 tw_run;                   // fetching: from tv_sample to tv_fstart
reg           [9:0] tw_j;                     // the source line being fetched
reg           [2:0] tw_wb;                    // its bank, tw_j mod 6
reg          [10:0] tw_fl;                    // its frame line: VREF / 2 + j
reg          [10:0] tw_pl;                    // the frame line of the pre-roll
reg [ADDRWIDTH-1:0] tw_addr0, tw_addr1;       // the row of the line, per layer
reg           [3:0] tw_zv0, tw_zv1;           // lines left on this row
reg                 tw_on0, tw_on1;           // the layer's first line done: the row pointer is live
reg                 T0read, T1read;           // fetch request pulses, as V0read/V1read
reg                 t0pend, t1pend;           // on rclk, as v0pend/v1pend
// the frame parameters, taken at tv_sample (the s_* of the field)
reg [ADDRWIDTH-1:0] t_row0, t_row1;
reg           [9:0] t_rmask0, t_wrap0, t_wrap1;
reg           [8:0] t_rmask1;
reg     [COLSIZE:0] t_flen0, t_flen1;
reg           [3:0] t_zv0, t_zv1;
reg                 t_pmode, t_rmode;
reg          [10:0] t_vs0, t_ve0, t_vs1, t_ve1;   // the layer's lines of the frame: the first, the first past the end

wire         [10:0] vref_l = {1'b0, tv_vref[10:1]};
wire         [11:0] vds0_1 = {1'b0, VDS0} + 12'd1;   // a line starts at an even half line: the first at or after VDS
wire         [11:0] vde0_1 = {1'b0, VDE0} + 12'd1;
wire         [11:0] vds1_1 = {1'b0, VDS1} + 12'd1;
wire         [11:0] vde1_1 = {1'b0, VDE1} + 12'd1;
wire                vis0_f = (tw_fl >= t_vs0) & (tw_fl < t_ve0);   // the line fetched is in the layer's window
wire                vis1_f = (tw_fl >= t_vs1) & (tw_fl < t_ve1);
wire                vis0_p = (tw_pl >= t_vs0) & (tw_pl < t_ve0);   // ... the pre-roll line
wire                vis1_p = (tw_pl >= t_vs1) & (tw_pl < t_ve1);
wire [ADDRWIDTH-1:0] tw_nx0 = tw_addr0 + la1x;
wire [ADDRWIDTH-1:0] tw_nx1 = tw_addr1 + la2x;
wire [ADDRWIDTH-1:0] tw_adv0 = t_pmode ? ((tw_nx0 >= RAM_VRAM1[ADDRWIDTH-1:0])   ? (tw_nx0 - STEP_2) : tw_nx0)
                                       : ((tw_nx0 >= RAM_VRAMEND[ADDRWIDTH-1:0]) ? (tw_nx0 - STEP_4) : tw_nx0);
wire [ADDRWIDTH-1:0] tw_adv1 = (tw_nx1 >= RAM_VRAMEND[ADDRWIDTH-1:0]) ? (tw_nx1 - STEP_2) : tw_nx1;
wire         [10:0] tw_room = {1'b0, tv_a} + 11'd6;
wire                pk_busy;

always @(posedge vclk or negedge rstn_v) begin
	if(!rstn_v) begin
		tw_st    <= TW_IDLE;
		tw_run   <= 1'b0;
		tw_j     <= 10'd0;
		tw_wb    <= 3'd0;
		tw_fl    <= 11'd0;
		tw_pl    <= 11'd0;
		tw_addr0 <= '0;
		tw_addr1 <= '0;
		tw_zv0   <= 4'd0;
		tw_zv1   <= 4'd0;
		tw_on0   <= 1'b0;
		tw_on1   <= 1'b0;
		T0read   <= 1'b0;
		T1read   <= 1'b0;
		tv0_bval <= 6'd0;
		tv1_bval <= 6'd0;
		tv_poff0 <= 11'd0;
		tv_poff1 <= 11'd0;
		t_row0 <= '0; t_row1 <= '0; t_rmask0 <= 10'h3FF; t_rmask1 <= 9'h1FF; t_wrap0 <= 10'd0; t_wrap1 <= 10'd0;
		t_flen0 <= '0; t_flen1 <= '0; t_zv0 <= 4'd0; t_zv1 <= 4'd0; t_pmode <= 1'b0; t_rmode <= 1'b0;
		t_vs0 <= 11'd0; t_ve0 <= 11'd0; t_vs1 <= 11'd0; t_ve1 <= 11'd0;
	end
	else begin
		T0read <= 1'b0;
		T1read <= 1'b0;

		if(tv_fstart) begin
			tw_st    <= TW_IDLE;
			tw_run   <= 1'b0;
			tw_j     <= 10'd0;
			tw_wb    <= 3'd0;
			tw_on0   <= 1'b0;
			tw_on1   <= 1'b0;
			tv0_bval <= 6'd0;
			tv1_bval <= 6'd0;
		end
		else if(tv_sample) begin
			// the frame parameters of both layers in one clock, as the native first fetch
			t_row0   <= base0 + row0x;
			tv_poff0 <= g5_poff0;
			t_rmask0 <= tv_rmode ? 10'h3FF : ((pow2_0 && !g5_part0) ? rmask0[9:0] : 10'h3FF);
			t_wrap0  <= g5_part0 ? rmask0[9:0] : 10'd0;
			t_flen0  <= flen0_w;
			t_zv0    <= q_ZV0;
			t_row1   <= base1 + row1x;
			tv_poff1 <= g5_poff1;
			t_rmask1 <= (pow2_1 && !g5_part1) ? rmask1[8:0] : 9'h1FF;
			t_wrap1  <= g5_part1 ? rmask1[9:0] : 10'd0;
			t_flen1  <= flen1_w;
			t_zv1    <= q_ZV1;
			t_pmode  <= q_PMODE;
			t_rmode  <= tv_rmode;
			t_vs0    <= vds0_1[11:1];
			t_ve0    <= vde0_1[11:1];
			t_vs1    <= vds1_1[11:1];
			t_ve1    <= vde1_1[11:1];
			tw_run   <= 1'b1;
			tw_st    <= TW_PRE;
			tw_pl    <= 11'd0;
			tw_fl    <= vref_l;
			tw_j     <= 10'd0;
			tw_wb    <= 3'd0;
			tw_on0   <= 1'b0;
			tw_on1   <= 1'b0;
			tv0_bval <= 6'd0;   // nothing of a previous field is shown
			tv1_bval <= 6'd0;
		end
		else case(tw_st)
		TW_PRE: begin
			// the frame lines above the picture, stepped without fetching
			if(tw_pl == vref_l) tw_st <= TW_L0;
			else begin
				tw_pl <= tw_pl + 11'd1;
				if(vis0_p) begin
					if(!tw_on0)             begin tw_on0 <= 1'b1; tw_addr0 <= t_row0;  tw_zv0 <= t_zv0; end
					else if(tw_zv0 == 4'd0) begin tw_addr0 <= tw_adv0; tw_zv0 <= t_zv0; end
					else                    tw_zv0 <= tw_zv0 - 4'd1;
				end
				if(vis1_p && t_pmode) begin
					if(!tw_on1)             begin tw_on1 <= 1'b1; tw_addr1 <= t_row1;  tw_zv1 <= t_zv1; end
					else if(tw_zv1 == 4'd0) begin tw_addr1 <= tw_adv1; tw_zv1 <= t_zv1; end
					else                    tw_zv1 <= tw_zv1 - 4'd1;
				end
			end
		end
		TW_L0: begin
			if(tw_run && !t0pend && !t1pend && ({1'b0, tw_j} < tw_room)) begin
				// the bank of line j - 6 is free: line j takes it
				tv0_bval[tw_wb] <= 1'b0;
				tv1_bval[tw_wb] <= 1'b0;
				if(vis0_f) begin
					if(!tw_on0)             begin tw_on0 <= 1'b1; tw_addr0 <= t_row0;  tw_zv0 <= t_zv0; end
					else if(tw_zv0 == 4'd0) begin tw_addr0 <= tw_adv0; tw_zv0 <= t_zv0; end
					else                    tw_zv0 <= tw_zv0 - 4'd1;
					T0read <= 1'b1;
					tw_st  <= TW_W0A;
				end
				else tw_st <= TW_L1;
			end
		end
		TW_W0A: tw_st <= TW_W0;                      // t0pend is being set
		TW_W0:  if(!t0pend && !pk_busy) begin tv0_bval[tw_wb] <= 1'b1; tw_st <= TW_L1; end
		TW_L1: begin
			if(vis1_f && t_pmode) begin
				if(!tw_on1)             begin tw_on1 <= 1'b1; tw_addr1 <= t_row1;  tw_zv1 <= t_zv1; end
				else if(tw_zv1 == 4'd0) begin tw_addr1 <= tw_adv1; tw_zv1 <= t_zv1; end
				else                    tw_zv1 <= tw_zv1 - 4'd1;
				T1read <= 1'b1;
				tw_st  <= TW_W1A;
			end
			else tw_st <= TW_NEXT;
		end
		TW_W1A: tw_st <= TW_W1;
		TW_W1:  if(!t1pend) begin tv1_bval[tw_wb] <= 1'b1; tw_st <= TW_NEXT; end
		TW_NEXT: begin
			tw_j  <= tw_j + 10'd1;
			tw_fl <= tw_fl + 11'd1;
			tw_wb <= (tw_wb == 3'd5) ? 3'd0 : (tw_wb + 3'd1);
			tw_st <= TW_L0;
		end
		default: tw_st <= TW_IDLE;
		endcase
	end
end

// the packer of the FM-R planes (rclk, with the SDRAM machine)
function automatic [63:0] pack4(input [15:0] p0, input [15:0] p1, input [15:0] p2, input [15:0] p3);
	integer x;
	integer bi;
	begin
		pack4 = 64'd0;
		for(x = 0; x < 16; x = x + 1) begin
			bi = (x < 8) ? (7 - x) : (23 - x);   // pixel x: bit 7 - x of byte 0, 15 - (x - 8) of byte 1
			pack4[4*x +: 4] = {p3[bi], p2[bi], p1[bi], p0[bi]};
		end
	end
endfunction

wire        in_tread0 = (state == ST_TREAD0);
wire        in_tread1 = (state == ST_TREAD1);
reg  [15:0] pk_p0, pk_p1, pk_p2;              // the first three planes of the group
reg   [1:0] pk_n;                             // planes of the group received
reg   [9:0] pk_base;                          // where the group's words go
reg  [15:0] pk_o1, pk_o2, pk_o3;              // packed words waiting to be written
reg   [1:0] pk_cnt;
reg         pk_we;
reg   [9:0] pk_wa;
reg  [15:0] pk_wd;
wire        pk_in = in_tread0 & ram_rval & t_rmode;
wire [63:0] pk_w  = pack4(pk_p0, pk_p1, pk_p2, ram_rdat);
assign      pk_busy = (pk_cnt != 2'd0) | pk_we;

always @(posedge rclk or negedge rstn_r) begin
	if(!rstn_r) begin
		pk_p0 <= 16'd0; pk_p1 <= 16'd0; pk_p2 <= 16'd0;
		pk_n <= 2'd0; pk_base <= 10'd0;
		pk_o1 <= 16'd0; pk_o2 <= 16'd0; pk_o3 <= 16'd0;
		pk_cnt <= 2'd0; pk_we <= 1'b0; pk_wa <= 10'd0; pk_wd <= 16'd0;
	end
	else begin
		if(!in_tread0) pk_n <= 2'd0;
		else if(pk_in) pk_n <= pk_n + 2'd1;
		if(pk_in && pk_n == 2'd0) begin pk_p0 <= ram_rdat; pk_base <= wraddr2; end
		if(pk_in && pk_n == 2'd1) pk_p1 <= ram_rdat;
		if(pk_in && pk_n == 2'd2) pk_p2 <= ram_rdat;
		if(pk_in && pk_n == 2'd3) begin
			pk_we  <= 1'b1;
			pk_wa  <= pk_base;
			pk_wd  <= pk_w[15:0];
			pk_o1  <= pk_w[31:16];
			pk_o2  <= pk_w[47:32];
			pk_o3  <= pk_w[63:48];
			pk_cnt <= 2'd3;
		end
		else if(pk_cnt != 2'd0) begin
			pk_we  <= 1'b1;
			pk_wa  <= pk_wa + 10'd1;
			pk_wd  <= pk_o1;
			pk_o1  <= pk_o2;
			pk_o2  <= pk_o3;
			pk_cnt <= pk_cnt - 2'd1;
		end
		else pk_we <= 1'b0;
	end
end

// the rings: written by the TV fetch (through the packer in RMODE), read
// every clock by tvconv at one word address, the bank chosen after the read
wire        r0_we  = t_rmode ? pk_we : (in_tread0 & ram_rval);
wire  [9:0] r0_wa  = t_rmode ? pk_wa : wraddr2;
wire [15:0] r0_wd  = t_rmode ? pk_wd : ram_rdat;
wire        r1_we  = in_tread1 & ram_rval;
wire  [5:0] r0_wen = {6{r0_we}} & (6'b000001 << tw_wb);
wire  [5:0] r1_wen = {6{r1_we}} & (6'b000001 << tw_wb);
wire  [9:0] tr0    = tv0_addr[9:0] & t_rmask0;
wire  [8:0] tr1    = tv1_addr[8:0] & t_rmask1;
wire [15:0] tq0 [0:5];
wire [15:0] tq1 [0:5];

genvar tb;
generate
	for(tb = 0; tb < 6; tb = tb + 1) begin : tring
		linebuf2 b0 (.data(r0_wd), .rdaddress(tr0), .rdclock(vclk), .rdclocken(1'b1),
		             .wraddress(r0_wa), .wrclock(rclk), .wren(r0_wen[tb]), .q(tq0[tb]));
		linebuf  b1 (.data(ram_rdat), .rdaddress(tr1), .rdclock(vclk), .rdclocken(1'b1),
		             .wraddress(wraddr), .wrclock(rclk), .wren(r1_wen[tb]), .q(tq1[tb]));
	end
endgenerate

assign tv0_data = (tv0_bank < 3'd6) ? tq0[tv0_bank] : tq0[0];
assign tv1_data = (tv1_bank < 3'd6) ? tq1[tv1_bank] : tq1[0];

//----------------------------------------------------------------------------
// RMODE path: the same word, but with the bits of each byte REVERSED,
// spread over four one-bit planes. The plane select comes from the two low
// bits of the write address.
//----------------------------------------------------------------------------
wire [15:0] ram_rdatx;
genvar b;
generate
	for(b=0; b<8; b=b+1) begin : rovescia
		assign ram_rdatx[b]   = ram_rdat[7-b];
		assign ram_rdatx[b+8] = ram_rdat[15-b];
	end
endgenerate

function automatic [3:0] piano(input [1:0] sel);
	case(sel)
	2'b00: piano = 4'b0001;
	2'b01: piano = 4'b0010;
	2'b10: piano = 4'b0100;
	default: piano = 4'b1000;
	endcase
endfunction

wire [3:0] rwr00 = (!ram_rval || !in_read0 ||  ramsel0) ? 4'b0000 : piano(wraddr[1:0]);
wire [3:0] rwr01 = (!ram_rval || !in_read1 ||  ramsel1) ? 4'b0000 : piano(wraddr[1:0]);
wire [3:0] rwr10 = (!ram_rval || !in_read0 || !ramsel0) ? 4'b0000 : piano(wraddr[1:0]);
wire [3:0] rwr11 = (!ram_rval || !in_read1 || !ramsel1) ? 4'b0000 : piano(wraddr[1:0]);

wire [3:0] fram0r_data0, fram0r_data1, fram1r_data0, fram1r_data1;

generate
	for(b=0; b<4; b=b+1) begin : rbuf
		rlinebuf r0v0 (.data(ram_rdatx), .rdaddress(fram0_addr), .rdclock(vclk), .rdclocken(vce),
		               .wraddress(wraddr[8:2]), .wrclock(rclk), .wren(rwr00[b]),
		               .q(fram0r_data0[b]));
		rlinebuf r0v1 (.data(ram_rdatx), .rdaddress(fram1_addr), .rdclock(vclk), .rdclocken(vce),
		               .wraddress(wraddr[8:2]), .wrclock(rclk), .wren(rwr01[b]),
		               .q(fram1r_data0[b]));
		rlinebuf r1v0 (.data(ram_rdatx), .rdaddress(fram0_addr), .rdclock(vclk), .rdclocken(vce),
		               .wraddress(wraddr[8:2]), .wrclock(rclk), .wren(rwr10[b]),
		               .q(fram0r_data1[b]));
		rlinebuf r1v1 (.data(ram_rdatx), .rdaddress(fram1_addr), .rdclock(vclk), .rdclocken(vce),
		               .wraddress(wraddr[8:2]), .wrclock(rclk), .wren(rwr11[b]),
		               .q(fram1r_data1[b]));
	end
endgenerate

assign fram0r_data = dsel0 ? fram0r_data1 : fram0r_data0;
assign fram1r_data = dsel1 ? fram1r_data1 : fram1r_data0;

// unused here: HHCOMP (the layer-1 fetch follows the layer-0 one)
wire _unused_ok = &{1'b0, HHCOMP, hwid0[19:11], hwid1[19:11], g2_p0[14:0], g2_p1[14:0], 1'b0};

endmodule
