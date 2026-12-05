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
// tvideo -- raster timing, pixel fetch from the two layers and mixer to the
// RGB output.
//
// From the original VHDL, ports identical name by name and in the same order,
// plus POFF0/POFF1 at the end (pixel offset inside the line, from videocont).
//
// Upstream: CRTCREG gives all the timing registers. The top adapts the widths
// -- CRTCREG drives bits 10:1 and the top fixes bit 0 with
// `assign crtcr_HST[0] = 1'b1` (odd HST) so that the half line is exact.
// Downstream: videocont for the fetch from the VRAM, anapal for the palettes.
//
// The vertical counter advances TWICE per line -- at half line and at the end
// of the line -- because the vertical registers of the Towns CRTC are in
// units of half a line (typical VST 0x36F = 879 half lines, that is ~440
// lines).
//
// WHAT CHANGED, and why (measured on a Verilator bench of the video path,
// against a model of Tsugaru's renderer):
//
// 1. VID1EN/VID2EN are the FETCH enables for videocont and look one line
//    ahead (vcount + 2 half lines): the row fetched at an HCOMP is shown two
//    lines later (one line to fill the bank, shown from the next), so the
//    first fetch has to come two HCOMPs before the first visible line.
//
// 2. The display-enable window (VVIDENxd, used by viden) was taken from the
//    vertical counter BEFORE its end-of-line increment: it started and ended
//    one line after the mixer's window, so the framework got the picture one
//    line late and the last visible line black. It is now taken from the
//    counter value the next line will have.
//
// 3. The pixel data reached the output one pixel (16 colours, palette) or
//    two pixels (32768 colours, two delay stages) after the display enable,
//    so the picture sat one/two dots to the right inside DE and lost its last
//    dot(s). The 32768-colour path now uses one delay stage, like the palette
//    path, and viden/vidHS/vidVS/hven/vven are delayed one dot to match.
//
// 4. The 256-colour byte select used the pixel counter delayed two dots and an
//    inverted mux (right by chance without zoom, wrong with horizontal zoom);
//    it now uses the same one-dot-delayed counter the data corresponds to.
//
// 5. POFF0/POFF1: the pixel offset inside the row (FA inside a wrapping row,
//    and the HAJ adjust), added to the pixel counter before it becomes a
//    buffer word address and a sub-word selection.
//
// 6. The mixer draws each layer only inside ITS OWN windows (Databook
//    I-4-26/41: HDS/HDE and VDS/VDE are per layer; Tsugaru render.cpp draws a
//    layer from originOnMonitor for sizeOnMonitor dots and lines). It drew a
//    layer wherever the OTHER layer's window made DE: before HDS the layer
//    counter holds pixel 0 and after HDE it goes on counting, so the pixel 0
//    of the row, then the words past the row, showed outside the window
//    instead of the layer behind (or black). The enables are hven0/hven1 and
//    vven0/vven1, the per-layer windows delayed exactly like viden (two dots,
//    the pipeline of the pixel), so with equal windows the output is the one
//    of before wherever DE is high, and black elsewhere. The vertical enable
//    was VVIDEN1/VVIDEN2, the window of the vertical counter as it is NOW,
//    which steps at the half line: in field 1 (the frame of an even VST that
//    starts at the half line, lines start at odd counter values) the second
//    half of the last display line fell outside the window while DE, taken
//    from the start-of-line value, was still high: the right part of that
//    line was black. vven0/vven1 are the start-of-line windows, as DE.
//
// 7. FIELD: the vertical counter counts half lines and a frame is VST + 1 of
//    them, so with an even VST (the 15 kHz sets 3/5/32 of table I-4-23,
//    VST = 20Ch: 525 half lines) the counter wraps alternately at the end of
//    a line and at the half line. The frame that starts at the half line
//    begins half a line later on the tube: it is field 1 of the interlaced
//    picture (Databook I-4-34, FIELD bit of the status register). FIELD is
//    set at the wrap: 1 when it comes at the half line, 0 at the end of a
//    line, so an odd VST (every non-interlaced set) keeps it at 0 for ever.
//    It goes to the status register and to videocont (the FO field offset).
//
// 8. interlace, the OSD option. Off (the default) the output is the one of
//    before: FIELD stays 0 (both fields show the rows of FA, the status bit
//    reads 0, VGA_F1 is 0) and VSYNC is registered at the end of the line,
//    whatever the phase of the frame, so an even VST gives progressive frames
//    of 262 and 263 lines, the 240p of always. On, and with an even VST (an
//    odd number of half lines per frame: the only raster whose two frames
//    differ), the raster is sent as the real CRTC does: the frame that starts
//    at the half line is field 1, FIELD is 1 for it, and its VSYNC is
//    registered at the half line instead of the end of the line, so the sync
//    window steps a whole number of lines after the frame start in both
//    fields (the one-line step of VSend, see the bench model, is kept) and
//    VSYNC comes half a line after HSYNC in field 1 (Databook, "Vertical
//    sync signal related registers": the vertical times are in half lines,
//    (setting value) * (HST + 1) * (main clock period) / 2; I-4-37 and
//    "Interlacing and equalization pulse": the lines of one field are offset
//    by half a line, the EET pulses fall at the half line for the same
//    reason). The display windows are not touched: on the tube the lines of
//    field 1 fall between those of field 0, half a line lower, and show the
//    rows at FA + FO. With an odd VST the frame is a whole number of lines,
//    FIELD is never set and VSYNC is registered as with the option off: the
//    progressive modes are the same with the option on and off.
//
// 9. HAJ past HDS: the row of a layer starts on the line at HAJ, not at HDS
//    (Tsugaru crtc.cpp GetLowResPageOriginOnMonitor, 486-489: "Emerald
//    Dragon uses HDS0<HAJ0. CRTC won't start scanning VRAM until reaching
//    HAJ0, making the left-edge be at HAJ0, not HDS0"; Databook, the
//    horizontal adjust registers "establish the timing of the shift register
//    (output time per pixel) by counting clocks"). The pixel counter started
//    at HDS whatever HAJ was, so the row sat HAJ - HDS clocks too far left in
//    the display window and the words past it showed on the right. Super
//    Street Fighter II shows its two disclaimer screens with HDS0 10h, HDE0
//    510h (past the end of the 800-clock line) and HAJ0 CAh, the HDS of its
//    512-clock game window: the text, drawn in the 256 pixels of the row at
//    zoom 2, has to come out at clocks 202..713, in the middle of the
//    784-clock DE, and came out at 16..527, on the left with black on the
//    right. The counter and the window the mixer draws the layer in (hlay0,
//    hlay1) now start at max(HDS, HAJ) and end at HDE; the display enable
//    (viden, DE: HDS..HDE of either layer) and the DSPTH status bits (hven0,
//    hven1) stay the display windows. With HAJ <= HDS, every set of table
//    I-4-23 and every game mode of the bench, nothing changes (HAJ < HDS is
//    the pixel skip of videocont, its header 6).
//============================================================================

module tvideo
(
	input       [7:0] HSW1,
	input      [10:0] HSW2,
	input      [10:0] HST,

	input       [4:0] VST1,
	input       [4:0] VST2,
	input       [4:0] EET,
	input      [10:0] VST,

	input      [10:0] HDS0,
	input      [10:0] HDE0,
	input      [10:0] HDS1,
	input      [10:0] HDE1,
	input      [10:0] VDS0,
	input      [10:0] VDE0,
	input      [10:0] VDS1,
	input      [10:0] VDE1,
	input       [3:0] ZH0,
	input       [3:0] ZH1,

	output            HCOMP,
	output reg        HHCOMP,
	output reg        VCOMP,

	input             RMODE,
	input             PMODE,
	input             single_page,    // sifter0 bit4=0 -> a single page
	input             priority_page,  // sifter1 bit0 -> which layer is in front
	input             show0,
	input             show1,
	input       [1:0] CL1,
	input       [1:0] CL0,
	input       [3:0] RPEN,

	output            VID1EN,
	output     [10:0] VID1LINE,
	output     [10:0] VID1ADDR,
	input      [15:0] VID1DATA,
	input       [3:0] VID1RDATA,

	output            VID2EN,
	output     [10:0] VID2LINE,
	output     [10:0] VID2ADDR,
	input      [15:0] VID2DATA,

	input             PR1,
	output      [7:0] PAL8ADDR,
	input       [7:0] PAL8RED,
	input       [7:0] PAL8GRN,
	input       [7:0] PAL8BLU,

	output      [3:0] PAL41ADDR,
	input       [3:0] PAL41RED,
	input       [3:0] PAL41GRN,
	input       [3:0] PAL41BLU,

	output      [3:0] PAL42ADDR,
	input       [3:0] PAL42RED,
	input       [3:0] PAL42GRN,
	input       [3:0] PAL42BLU,

	output      [7:0] vidR,
	output      [7:0] vidG,
	output      [7:0] vidB,
	output reg        vidHS,
	output reg        vidCS,
	output reg        vidVS,
	output            vidHen,
	output            vidVen,
	output reg        viden,
	output reg        vidce,          // CE_PIXEL of the framework (see DOT CLOCK)

	output reg        hven0,
	output reg        hven1,
	output reg        vven0,
	output reg        vven1,

	output            dotce,          // dot clock enable, for videocont (see DOT CLOCK)
	input       [1:0] CLKSEL,         // CRTC main clock, CR1 bits 1:0
	input             clk,            // the system clock, 600/9 MHz
	input             rstn,

	// added: pixel offset inside the row, per layer (from videocont)
	input      [10:0] POFF0,
	input      [10:0] POFF1,

	// added: the field of the frame (see 7 in the header): 0 when the vertical
	// counter wrapped at the end of a line, 1 when it wrapped at the half line
	// and the raster is sent interlaced (8)
	output reg        FIELD,

	// added: the OSD option (see 8 in the header): 1 = the raster of an even
	// VST is sent interlaced as the real CRTC does, 0 = as before
	input             interlace,

	// added: the horizontal adjust of each layer (CRTCREG), see 9 in the
	// header: with HAJ past HDS the row of the layer starts on the line at HAJ
	input      [10:0] HAJ0,
	input      [10:0] HAJ1
);

reg [10:0] hcount, vcount;
reg [15:0] V1DLY0, V2DLY0;
reg [10:0] V1HPOSZ, V2HPOSZ;
reg  [3:0] Zcount0, Zcount1;
reg        VSend;
reg        hcompb;
reg        VVIDEN1d, VVIDEN2d;
reg        C8SEL0, C8V1SELD0, C8V2SELD0;
reg        C4V1SEL, C4V2SEL;
reg  [1:0] C4V1SELD0, C4V2SELD0;
reg        viden0, vidHS0, vidVS0, vidCS0, hven00, hven10, vven00, vven10;
reg        hlay00, hlay10, hlay0, hlay1;   // the windows the mixer draws the layers in (header, 9), delayed like hven

// pixel index inside the row = counter + offset (FA inside a wrapping row, HAJ)
wire [10:0] V1POS = V1HPOSZ + POFF0;
wire [10:0] V2POS = V2HPOSZ + POFF1;

// DEFECT FIXED: the 4-bit nibble of layer 0 is masked with the visible planes
// of 0xCFF82 (RPEN) ALSO in native mode, not only in RMODE, and the
// transparency is decided on the masked value (crtc.cpp:750, render.cpp:365).
wire [3:0] pix1n = RMODE                 ? VID1RDATA       :
                   (C4V1SELD0 == 2'b00)  ? VID1DATA[3:0]   :
                   (C4V1SELD0 == 2'b01)  ? VID1DATA[7:4]   :
                   (C4V1SELD0 == 2'b10)  ? VID1DATA[11:8]  : VID1DATA[15:12];
wire [3:0] pix1m = pix1n & RPEN;

//----------------------------------------------------------------------------
// RESET RELEASE, SYNCHRONISED IN THE PIXEL DOMAIN.
//----------------------------------------------------------------------------
/* verilator lint_off SYNCASYNCNET */
reg [1:0] rstn_d_sr;
always @(posedge clk or negedge rstn) begin
	if(!rstn) rstn_d_sr <= 2'b00;
	else      rstn_d_sr <= {rstn_d_sr[0], 1'b1};
end
wire rstn_d = rstn_d_sr[1];
/* verilator lint_on SYNCASYNCNET */

//----------------------------------------------------------------------------
// DOT CLOCK. The raster counts main clocks of the CRTC (Databook I-4-38..42:
// a horizontal time is (value) main clock periods, a vertical one (value) half
// lines), and the main clock is the one CR1.CLKSEL selects. It was clk/2, 25
// MHz, whatever the software chose. It is now an enable on clk, the system
// clock (600/9 MHz), exact on average: pce is high N clocks out of D, with
//   CLKSEL 0: 315/11 MHz (28.6363)   N/D = 189/440     = 378000/880000
//          1: 270/11 MHz (24.5454)          81/220     = 324000/880000
//          2: 25.175 MHz                  3021/8000    = 332310/880000
//          3: 21.0525 MHz                25263/80000   = 277893/880000
// Everything that ran on dclk runs on clk when pce is high, so the video path
// is the same step by step. N < D/2, so pce is never high two clocks in a row
// (after a pce the accumulator is below N, and 2N < D): every dot lasts two
// clocks at least, as with dclk = clk/2, which anapal needs (its palette
// address is registered on every clk, one clock after the dot changes).
// vidce, the CE_PIXEL of the framework, is pce one clock later: the framework
// takes a dot one clock after it changes, as it did while dclk was high.
//----------------------------------------------------------------------------
localparam [19:0] DOT_D = 20'd880000;
wire [19:0] dot_n = (CLKSEL == 2'd0) ? 20'd378000 :
                    (CLKSEL == 2'd1) ? 20'd324000 :
                    (CLKSEL == 2'd2) ? 20'd332310 : 20'd277893;
reg  [19:0] dot_acc;          // power-up 0, as dclk had no initial value either
reg         pce;
wire [20:0] dot_sum = {1'b0, dot_acc} + {1'b0, dot_n};
wire [20:0] dot_sub = dot_sum - {1'b0, DOT_D};

always @(posedge clk) begin
	if(!dot_sub[20]) begin dot_acc <= dot_sub[19:0]; pce <= 1'b1; end   // sum >= D
	else             begin dot_acc <= dot_sum[19:0]; pce <= 1'b0; end
	vidce <= pce;
end
assign dotce = pce;

//----------------------------------------------------------------------------
// Pipeline of the VRAM data and computation of the per-pixel transparency.
// VID1DATA is the word the buffer gives for the pixel whose counter value was
// registered one dot ago: every selection that goes with it is registered
// once, from the same counter value (C4V1SELD0, C8SEL0).
//----------------------------------------------------------------------------
always @(posedge clk) if(pce) begin
	V1DLY0 <= VID1DATA;
	V2DLY0 <= VID2DATA;

	C8SEL0    <= V1POS[0];
	C4V1SELD0 <= V1POS[1:0];
	C4V2SELD0 <= V2POS[1:0];

	// 8bpp: the pixel is transparent when its byte is zero
	C8V1SELD0 <= C8SEL0 ? (VID1DATA[15:8] != 8'h00) : (VID1DATA[7:0] != 8'h00);
	C8V2SELD0 <= C4V2SELD0[0] ? (VID2DATA[15:8] != 8'h00) : (VID2DATA[7:0] != 8'h00);

	// 4bpp: transparent when the nibble is zero (layer 0: masked with RPEN)
	C4V1SEL <= (pix1m != 4'h0);

	case(C4V2SELD0)
	2'b00: C4V2SEL <= (VID2DATA[3:0]   != 4'h0);
	2'b01: C4V2SEL <= (VID2DATA[7:4]   != 4'h0);
	2'b10: C4V2SEL <= (VID2DATA[11:8]  != 4'h0);
	2'b11: C4V2SEL <= (VID2DATA[15:12] != 4'h0);
	endcase
end

//----------------------------------------------------------------------------
// Where the row of a layer starts on the line (header, 9): HAJ when it is
// past HDS, HDS otherwise (HAJ below HDS is the pixel skip of videocont). The
// registers are written by the CPU and used a frame later, so one register
// stage here costs nothing and keeps the compare on hcount short.
//----------------------------------------------------------------------------
reg [10:0] hst0, hst1;
always @(posedge clk) begin
	hst0 <= (HAJ0 > HDS0) ? HAJ0 : HDS0;
	hst1 <= (HAJ1 > HDS1) ? HAJ1 : HDS1;
end

//----------------------------------------------------------------------------
// Raster counters
//----------------------------------------------------------------------------
wire [10:0] vcount_next = (vcount < VST) ? (vcount + 11'd1) : 11'd0;
wire [10:0] vcount_la   = vcount + 11'd2;    // one line ahead, for the fetch

// the raster is sent interlaced (header, 8): the option on and an even VST
wire ilace = interlace & ~VST[0];

always @(posedge clk or negedge rstn_d) begin
	if(!rstn_d) begin
		hcount   <= 11'd0;
		vcount   <= 11'd0;
		hcompb   <= 1'b0;
		HHCOMP   <= 1'b0;
		VCOMP    <= 1'b0;
		V1HPOSZ  <= 11'd0;
		V2HPOSZ  <= 11'd0;
		Zcount0  <= 4'd0;
		Zcount1  <= 4'd0;
		VVIDEN1d <= 1'b0;
		VVIDEN2d <= 1'b0;
		VSend    <= 1'b0;
		FIELD    <= 1'b0;
	end
	else if(pce) begin
		hcompb <= 1'b0;
		VCOMP  <= 1'b0;
		HHCOMP <= 1'b0;

		if(hcount < HST) begin
			hcount <= hcount + 11'd1;

			// half line: the vertical counter counts in half lines
			if(hcount == {1'b0, HST[10:1]}) begin
				HHCOMP <= 1'b1;
				// interlaced raster, field 1 (the counter is even after this
				// step): the sync window is registered here, at the half line
				if(ilace && !vcount_next[0]) VSend <= VSen;
				if(vcount < VST) vcount <= vcount + 11'd1;
				else begin vcount <= 11'd0; VCOMP <= 1'b1; FIELD <= ilace; end   // a frame that starts at the half line: field 1, when sent interlaced
			end

			// horizontal advance with zoom, layer 0, from the start of
			// its row (header, 9)
			if(hcount >= hst0) begin
				if(Zcount0 == 4'd0) begin V1HPOSZ <= V1HPOSZ + 11'd1; Zcount0 <= ZH0; end
				else                      Zcount0 <= Zcount0 - 4'd1;
			end
			else begin V1HPOSZ <= 11'd0; Zcount0 <= ZH0; end

			// layer 1
			if(hcount >= hst1) begin
				if(Zcount1 == 4'd0) begin V2HPOSZ <= V2HPOSZ + 11'd1; Zcount1 <= ZH1; end
				else                      Zcount1 <= Zcount1 - 4'd1;
			end
			else begin V2HPOSZ <= 11'd0; Zcount1 <= ZH1; end
		end
		else begin	// end of line
			hcount   <= 11'd0;
			V1HPOSZ  <= 11'd0;
			V2HPOSZ  <= 11'd0;
			Zcount0  <= ZH0;
			Zcount1  <= ZH1;
			hcompb   <= 1'b1;
			// the windows of the line that starts now (counter value after the increment)
			VVIDEN1d <= (vcount_next >= VDS0) && (vcount_next < VDE0);
			VVIDEN2d <= (vcount_next >= VDS1) && (vcount_next < VDE1);
			// the sync window, as before: at the end of every line with the
			// option off; interlaced, at the ends of the lines of field 0 only
			// (the counter is even after this step), never in field 1
			if(!ilace || !vcount_next[0]) VSend <= VSen;
			if(vcount < VST) vcount <= vcount + 11'd1;
			else begin vcount <= 11'd0; VCOMP <= 1'b1; FIELD <= 1'b0; end   // a frame that starts at the end of a line: field 0
		end
	end
end

assign HCOMP = hcompb;

//----------------------------------------------------------------------------
// Sync and visibility windows
//----------------------------------------------------------------------------
wire [10:0] VST1x = {6'd0, VST1};
wire [10:0] VST2x = {6'd0, VST2};
wire [10:0] HSW1x = {3'd0, HSW1};

wire VSen = (vcount < VST1x) ? 1'b0 :
            (vcount < VST2x) ? 1'b1 : 1'b0;

wire HSen = (hcount < HSW1x);

wire CSen = (hcount < HSW1x && !VSen) ? 1'b1 :
            (hcount < HSW2  &&  VSen) ? 1'b1 : 1'b0;

wire HVIDEN1 = (hcount < HDS0) ? 1'b0 : (hcount < HDE0) ? 1'b1 : 1'b0;
wire HVIDEN2 = (hcount < HDS1) ? 1'b0 : (hcount < HDE1) ? 1'b1 : 1'b0;
// the window the mixer draws a layer in: from the start of its row (header,
// 9) to HDE; the display enable and the DSPTH status bits keep HDS..HDE
wire HLAYEN1 = (hcount < hst0) ? 1'b0 : (hcount < HDE0) ? 1'b1 : 1'b0;
wire HLAYEN2 = (hcount < hst1) ? 1'b0 : (hcount < HDE1) ? 1'b1 : 1'b0;
wire VVIDEN1 = (vcount < VDS0) ? 1'b0 : (vcount < VDE0) ? 1'b1 : 1'b0;
wire VVIDEN2 = (vcount < VDS1) ? 1'b0 : (vcount < VDE1) ? 1'b1 : 1'b0;

// registered once as before, then once more: the pixel colour takes one dot
// more than these (see 3 in the header)
always @(posedge clk) if(pce) begin
	vidVS0 <= VSend;
	vidHS0 <= HSen;
	vidCS0 <= CSen;
	viden0 <= (HVIDEN1 | HVIDEN2) & (VVIDEN1d | VVIDEN2d);
	hven00 <= HVIDEN1;
	hven10 <= HVIDEN2;
	hlay00 <= HLAYEN1;
	hlay10 <= HLAYEN2;
	vven00 <= VVIDEN1d;
	vven10 <= VVIDEN2d;
	vidVS <= vidVS0;
	vidHS <= vidHS0;
	vidCS <= vidCS0;
	viden <= viden0;
	hven0 <= hven00;
	hven1 <= hven10;
	hlay0 <= hlay00;
	hlay1 <= hlay10;
	vven0 <= vven00;
	vven1 <= vven10;
end

// fetch enables for videocont: the window of the line after the one that
// starts at this HCOMP
assign VID1EN  = (vcount_la >= VDS0) && (vcount_la < VDE0);
assign VID2EN  = (vcount_la >= VDS1) && (vcount_la < VDE1);
assign vidHen  = HVIDEN1 | HVIDEN2;
assign vidVen  = VVIDEN1 | VVIDEN2;

assign VID1LINE = VVIDEN1 ? (vcount - VDS0) : 11'h7ff;
assign VID2LINE = VVIDEN2 ? (vcount - VDS1) : 11'h7ff;

//----------------------------------------------------------------------------
// Bits per pixel of each layer, map of Tsugaru GetPageBitsPerPixel
// (crtc.cpp:644-672): one page   CL=2->16, CL=3->8, otherwise 4
//                     two pages  CL=1->16, CL=3->4, otherwise 4
//----------------------------------------------------------------------------
wire bpp0_16 = ( single_page && CL0 == 2'b10) || (!single_page && CL0 == 2'b01);
wire bpp0_8  = ( single_page && CL0 == 2'b11);
wire bpp1_16 = ( single_page && CL1 == 2'b10) || (!single_page && CL1 == 2'b01);

// Address in words inside the line: 16bpp 1 word/pixel, 8bpp 1/2, 4bpp 1/4
assign VID1ADDR = RMODE   ? V1HPOSZ :
                  bpp0_16 ? V1POS :
                  bpp0_8  ? {1'b0,  V1POS[10:1]}
                          : {2'b00, V1POS[10:2]};

assign VID2ADDR = bpp1_16 ? V2POS : {2'b00, V2POS[10:2]};

// 8bpp: the byte of this pixel (little endian: even pixel in the low byte)
assign PAL8ADDR  = C8SEL0 ? VID1DATA[15:8] : VID1DATA[7:0];

assign PAL41ADDR = pix1m;

assign PAL42ADDR = (C4V2SELD0 == 2'b00)  ? VID2DATA[3:0]   :
                   (C4V2SELD0 == 2'b01)  ? VID2DATA[7:4]   :
                   (C4V2SELD0 == 2'b10)  ? VID2DATA[11:8]  : VID2DATA[15:12];

//----------------------------------------------------------------------------
// MIXER, from back to front (Tsugaru render.cpp BuildImage 150-181)
//----------------------------------------------------------------------------
// Colour of layer 0: 16bpp from V1DLY0, 8bpp from the 256 palette, otherwise 4bpp
wire [23:0] rgb0 = bpp0_16 ? {V1DLY0[9:5],   V1DLY0[9:7],
                              V1DLY0[14:10], V1DLY0[14:12],
                              V1DLY0[4:0],   V1DLY0[4:2]} :
                   bpp0_8  ? {PAL8RED, PAL8GRN, PAL8BLU}
                           : {{2{PAL41RED}}, {2{PAL41GRN}}, {2{PAL41BLU}}};

// Layer 1: 16bpp or 4bpp; 8bpp on layer 1 does not exist
wire [23:0] rgb1 = bpp1_16 ? {V2DLY0[9:5],   V2DLY0[9:7],
                              V2DLY0[14:10], V2DLY0[14:12],
                              V2DLY0[4:0],   V2DLY0[4:2]}
                           : {{2{PAL42RED}}, {2{PAL42GRN}}, {2{PAL42BLU}}};

// Per-pixel transparency, it holds only for the front layer:
//   16bpp -> bit 15 ; 8bpp -> zero byte ; 4bpp -> zero nibble
wire trans0 = bpp0_16 ? V1DLY0[15] : bpp0_8 ? ~C8V1SELD0 : ~C4V1SEL;
wire trans1 = bpp1_16 ? V2DLY0[15] : ~C4V2SEL;

// Composition: black background, then the back layer OPAQUE, then the front one with
// transparency. A layer is drawn only inside its own horizontal AND vertical
// window (hlay/vven: the per-layer windows delayed like the pixel, see 6 in
// the header; horizontally from the start of its row, see 9) and with its
// showPage on.
wire lay0 = hlay0 && vven0 && show0;
wire lay1 = hlay1 && vven1 && show1;

wire [23:0] mixrgb =
	( single_page && lay0)                                   ? rgb0 :
	(!single_page && !priority_page && lay0 && !trans0)      ? rgb0 :
	(!single_page && !priority_page && lay1)                 ? rgb1 :
	(!single_page &&  priority_page && lay1 && !trans1)      ? rgb1 :
	(!single_page &&  priority_page && lay0)                 ? rgb0 :
	                                                          24'h000000;

assign vidR = mixrgb[23:16];
assign vidG = mixrgb[15:8];
assign vidB = mixrgb[7:0];

wire _unused_ok = &{1'b0, PMODE, PR1, EET, C8V2SELD0, 1'b0};

endmodule
