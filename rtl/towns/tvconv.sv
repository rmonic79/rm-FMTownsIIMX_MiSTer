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
// tvconv -- the OSD option "15 kHz (Marty)": the picture of a 24 kHz or a
// 31 kHz CRTC mode sent as an NTSC interlaced television signal (480i), the
// way the FM Towns Marty does for a television set.
//
// The reference is the Fujitsu patent US6522362B1, the Marty's converter,
// published by the patent offices and quoted below by its equations and its
// worked examples: the second embodiment, which reads the
// two source lines a TV line needs straight from the VRAM with the TV timing,
// composes the layers and runs the palette, interpolates them with the
// fractional part of the read position as the weight and averages the result
// with the interpolated line before it, kept in one line buffer. Where the
// patent is silent the choice is ours and is marked "our choice".
//
// Sits beside tvideo, which it does not touch: the native raster keeps
// running as before for everything the software sees (VSYNC interrupt,
// sprite page flip, the FIELD/VSYNC/HSYNC/DSPT status bits), only the video
// output changes (our choice). The line fetch is videocont's: with the TV
// output on, videocont fetches the source lines this module asks for, at the
// TV's pace, into two rings of six line buffers (header 12 of videocont.sv),
// and does not fetch for the native raster. The palettes are anapal's, read
// through the same ports tvideo uses (the top selects whose addresses they
// get). The top sends the TV picture to the framework instead of tvideo's.
//
// 1. WHAT IS CONVERTED. The line frequency of the CRTC mode is the main
//    clock (CR1.CLKSEL, as in tvideo) over HST + 1. Below 20 kHz the mode
//    is already 15 kHz (LO-RESO, VIDEO, the sets 3/5/32 of table I-4-23)
//    and nothing changes: the output is tvideo's exactly as with the option
//    off, Interlace included (the patent: the 320x200 images are not
//    converted). Otherwise the output is the TV picture. The line rule
//    depends on the family: 28 kHz and above is the 31 kHz family (480
//    lines, set 1, the VING modes with HST 29Dh, the games), below it the
//    24 kHz family (400 lines, set 2, the BIOS and TownsOS). The thresholds
//    are in HST per CLKSEL, worked out once (the clocks are the four of
//    tvideo). The decision is registered at VCOMP, so the output switches at
//    a CRTC frame boundary.
//
// 2. THE TV RASTER. NTSC from the 315/11 MHz clock (the patent: a 28.63 MHz
//    clock), the CLKSEL 0 enable of tvideo made here once more: 1820 clocks
//    per line (63.56 us, 15.734 kHz), a TV dot is two clocks (4fsc, the patent:
//    910 per line), HSYNC 134 clocks (4.7 us), 262.5 lines per field counted
//    in half lines (525, as the CRTC counts), VSYNC the first three lines of
//    the field, the picture 640 dots x 200 lines per field, centred in the
//    active area (clocks 382..1661, lines 41..240 of the field, our choice:
//    the patent gives 45 us for 640 dots). Field 1 starts at the half
//    line, as tvideo sends an interlaced raster (its header 8): VGA_F1 is
//    the field. Locked to the CRTC (5), the NTSC enable restarts its phase
//    with the clock counter at every TV line start, so the dot grid is fixed
//    to HSYNC (one clk of jitter, as the native output), and the restart is
//    itself a dot boundary, so a line has ceil(T / 2) dots, T its ticks (set
//    1: 910, Raiden 890, the VING sets 911 or 912), the last one a single
//    tick when T is odd, in the front porch; the picture is dots 191..830
//    either way.
//
// 3. THE LINE RULE (the patent, for 640x400 and for 640x480). L(j) is
//    source line j, the native output line j of the frame; I(n) the
//    interpolated line at position p = r n, r = 1 (24 kHz) or 6/5 (31 kHz):
//    I(n) = (1 - f) L(floor p) + f L(floor p + 1), f = frac p; the TV line m
//    of field F (0 first, 1 second) is (I(2m + F) + I(2m + F + 1)) / 2. With
//    r = 1 that is (L(2m + F) + L(2m + F + 1)) / 2, the patent's 640x400
//    case (ODD field m: lines 2m, 2m+1; EVEN: 2m+1, 2m+2, which
//    count lines from 0). With r = 6/5 the patent counts V from 1 and lines
//    from 1 (V = 1, position 1.2, lines (1) and (2) with 0.8 and
//    0.2; V = 400 is line 480, the last), so in lines from 0 the position of
//    n = V - 1 is p = 6n/5 + 1/5: a = floor((6n + 1) / 5), k = (n + 1) mod 5
//    (f = k/5); the second position is a + 1 with f + 1/5, or a + 2 with
//    f = 0 when k = 4: either way three lines, weights (1 - k/5) / 2, 2/5,
//    (k + 1) / 10 on L(a), L(a + 1), L(a + 2), the patent's equation (4),
//    2/5 on the middle line. For m = 0, F = 0 that is 0.4 L(0) +
//    0.4 L(1) + 0.2 L(2), the patent's (1)''; for F = 1, 0.3
//    L(1) + 0.4 L(2) + 0.3 L(3), its (2)''. The weights are in
//    32nds, the sum exactly 32 (the patent uses 16ths): k 0: 16 13 3,
//    1: 13 13 6, 2: 10 12 10, 3: 6 13 13, 4: 3 13 16. a and k start at F
//    and F + 1 and step per TV line: a += 2 + (k >= 3), k = (k + 2) mod 5.
//    L(j) is the native line at half line VREF + 2j for every j, the ones
//    past the picture included (L(400) of the 24 kHz family, L(480) and
//    L(481) of the other, in the last line of field 1): what the CRTC shows
//    there, black where the line is outside the layer's window (set 1, set
//    2) or not fetched, as the patent reads the next row of the VRAM (its
//    lines 399, 400...).
//
// 4. THE SOURCE LINES. Source line j is CRTC half line VREF + 2j, VREF 40h
//    for the 24 kHz family and 46h for the 31 kHz one, the VDS of set 2 and
//    of set 1 (our choice: the Marty reads the frame from its top; a layer
//    whose window starts above VREF has its first rows skipped, one that
//    starts below has black above it). Horizontally one native main clock is
//    one TV dot, dot 0 being the CRTC clock in the middle of the layer-0
//    picture less 320: the picture runs from the start of its row, HDS0 or
//    HAJ0 when that is past HDS0 (tvideo, header 9), to HDE0, or to the end
//    of the line when HDE0 is past it (SSF2's disclaimers: HDS0 10h, HDE0
//    510h, HAJ0 CAh with HST 31Fh, so clocks 202..799 and dot 0 at 181), so
//    the picture of layer 0 is centred in the TV picture (our choice: set 1
//    and set 2 give 8Ah and 9Ch, their own HDS; the VING modes, 480 clocks
//    wide, sit in the middle too; HAJ <= HDS and HDE <= HST + 1 in every
//    one of them, so nothing changes there). A dot past the end of the line
//    (c > HST) is black: the CRTC shows nothing there. The layer's pixel at
//    a clock is the one the CRTC would show there: the zoom counters of
//    tvideo, run from clock 0 of the native line (at one step per clk during
//    the TV blanking, then one per TV dot), from the start of the row as
//    tvideo's. The row of a source line is the one the CRTC would show
//    (ZV, FA, LO, HAJ, the row wrap: the geometry of videocont, taken once
//    per field), both layers composed by the mixer of tvideo copied here,
//    the palettes through anapal. FO is not applied (our choice: the 24 and
//    31 kHz sets are not interlaced).
//
// 5. THE FRAME LOCK (our choice; the patent's TV timing is free running).
//    31 kHz family: locked to the CRTC. A TV line is two CRTC lines (set 1:
//    800 clocks at 25.175 MHz twice is 63.56 us, the NTSC line to 7 ppm;
//    the VING sets 63.65 us; Raiden 62.1 us, 16.1 kHz), the clock counter
//    of the TV line restarts at every second HCOMP, so a CRTC line is a TV
//    half line and the CRTC frame (525 lines) is 262.5 TV lines: the TV
//    field restarts at the first HCOMP after VCOMP whose TV phase gives the
//    field its parity (field 0 at a line start, 1 at the half line), at once
//    with the odd line counts of the 31 kHz sets, and only there: the half
//    line counter runs to the CRTC frame, whatever its length (Raiden: 537
//    lines, 268.5 TV lines a field), never to the 525 of NTSC. The field is
//    the frame the software shows, so a page flip at VSYNC never tears, and
//    the field rate is the frame rate of the game (59.94 Hz for set 1;
//    Raiden 59.95). 24 kHz family:
//    free running, 59.94 Hz, 262.5 lines (the 24 kHz frame is 440 lines at
//    55.4 Hz: locking would give the television 55.4 Hz, which not every set
//    holds; a page flip in a 24 kHz mode may tear, as on the Marty).
//
// 6. THE PIPELINE. A TV dot is two NTSC clocks, four or five clk, and every
//    line of the rings is read at the same word address, so the three source
//    lines of a dot go through the one palette and the one mixer in three
//    clk slots: slot s selects ring bank (a + s) mod 6 (cycle 1 + s of the
//    dot, the buffers register their address at cycle 1), the palette
//    answers in the next cycle, the mixer's colour is registered, then the
//    product with the weight (8 x 5 bits, three multipliers), then the
//    accumulator; the sum of the third slot lands in the result register
//    seven clk after the dot started, before the next dot ends and after the
//    dot after it begins. The output registers take the result two dots
//    later, with DE, HS and VS delayed two dots alongside: a constant two
//    dot latency, as tvideo's two. tvce, the CE_PIXEL, is the dot start one
//    clk later, as vidce.
//
// 7. OPTION OFF (or a 15 kHz mode): tv_on is 0, the top gives the framework
//    tvideo's output and anapal tvideo's addresses, videocont fetches for the
//    native raster and never for the rings (tv_fstart and tv_sample are
//    gated by tv_on): nothing in the native path changes.
//============================================================================

module tvconv
(
	input             clk,            // the system clock, 600/9 MHz
	input             rstn,
	input             marty,          // the OSD option

	// the CRTC registers, as tvideo gets them
	input      [10:0] HST,
	input       [1:0] CLKSEL,
	input      [10:0] HDS0,
	input      [10:0] HDE0,
	input      [10:0] HDS1,
	input      [10:0] HDE1,
	input      [10:0] HAJ0,           // horizontal adjust: the row starts at HAJ when it is past HDS (tvideo, header 9)
	input      [10:0] HAJ1,
	input       [3:0] ZH0,
	input       [3:0] ZH1,
	input             RMODE,
	input             single_page,
	input             priority_page,
	input             show0,
	input             show1,
	input       [1:0] CL0,
	input       [1:0] CL1,
	input       [3:0] RPEN,

	// the native raster (tvideo)
	input             HCOMP,
	input             VCOMP,

	// the line rings of videocont, six source lines per layer (its header 12)
	output     [10:0] tv0_addr,       // word inside the row, layer 0 (videocont wraps it in the row)
	output      [2:0] tv0_bank,       // the bank read: source line mod 6
	input      [15:0] tv0_data,
	input       [5:0] tv0_bval,       // the bank holds a line of the layer (inside its window, fetched)
	output     [10:0] tv1_addr,
	output      [2:0] tv1_bank,
	input      [15:0] tv1_data,
	input       [5:0] tv1_bval,
	input      [10:0] tv_poff0,       // pixel offset inside the row, as POFF0/POFF1, taken per field
	input      [10:0] tv_poff1,
	output reg        tv_on,          // the output is the TV picture, the fetch is the rings'
	output reg        tv_15k,         // the CRTC mode is already 15 kHz (is15, registered at VCOMP like tv_on)
	output reg        tv_fstart,      // a TV field starts: the rings restart at source line 0
	output reg        tv_sample,      // take the frame parameters and start fetching (line 33 of the field)
	output reg  [9:0] tv_a,           // first source line still needed: the lines below it are free
	output     [10:0] tv_vref,        // CRTC half line of source line 0

	// the palettes (anapal), through the ports tvideo uses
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

	// the TV output
	output reg  [7:0] tvR,
	output reg  [7:0] tvG,
	output reg  [7:0] tvB,
	output reg        tvHS,
	output reg        tvVS,
	output reg        tvDE,
	output reg        tvF1,
	output reg        tvce            // CE_PIXEL of the framework: one per TV dot
);

// the TV raster (header, 2), clocks of 315/11 MHz and half lines
localparam [10:0] TV_HTOT = 11'd1819;   // clocks per line - 1
localparam [10:0] TV_HSW  = 11'd134;    // HSYNC, 4.7 us
localparam [10:0] TV_HMID = 11'd910;    // the half line
localparam [10:0] TV_HDS  = 11'd382;    // the picture: 1280 clocks, 640 dots, centred in the active 52.6 us
localparam [10:0] TV_HDE  = 11'd1662;
localparam [10:0] TV_VTOT = 11'd524;    // half lines per field - 1 (262.5 lines), free running only
localparam [10:0] TV_VSW  = 11'd6;      // VSYNC, 3 lines
localparam [10:0] TV_VDS  = 11'd82;     // the picture: lines 41..240 of the field, 200 lines
localparam [10:0] TV_VDE  = 11'd482;
localparam [10:0] TV_VSMP = 11'd66;     // line 33: the frame parameters are taken, the fetch starts

//----------------------------------------------------------------------------
// RESET RELEASE, synchronised in this domain (as tvideo).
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
// HCOMP and VCOMP are held for one CRTC dot: tvideo sets them at a dot clock
// enable and clears them at the next, two or three clk later (the enable is
// fractional on the 600/9 MHz clock), and videocont takes them under that
// enable. Here they are events on their rising edge, one per pulse (the two
// rise in the same clk: VCOMP comes with the HCOMP of the frame's last line).
//----------------------------------------------------------------------------
reg hcomp_d, vcomp_d;
always @(posedge clk or negedge rstn_d) begin
	if(!rstn_d) begin hcomp_d <= 1'b0; vcomp_d <= 1'b0; end
	else        begin hcomp_d <= HCOMP; vcomp_d <= VCOMP; end
end
wire hcomp_ev = HCOMP & ~hcomp_d;
wire vcomp_ev = VCOMP & ~vcomp_d;

//----------------------------------------------------------------------------
// THE NTSC CLOCK: 315/11 MHz as an enable on clk, the CLKSEL 0 case of the
// DOT CLOCK of tvideo (378000 / 880000), never high two clocks in a row.
//----------------------------------------------------------------------------
localparam [19:0] NT_D = 20'd880000;
localparam [19:0] NT_N = 20'd378000;
reg  [19:0] nt_acc;          // power-up 0, as dot_acc of tvideo
reg         nce;
wire        nt_rst;          // locked: the TV line starts, the phase restarts with it (header, 2)
wire [20:0] nt_sum = {1'b0, nt_acc} + {1'b0, NT_N};
wire [20:0] nt_sub = nt_sum - {1'b0, NT_D};

always @(posedge clk) begin
	if(nt_rst)           begin nt_acc <= 20'd0;        nce <= 1'b0; end
	else if(!nt_sub[20]) begin nt_acc <= nt_sub[19:0]; nce <= 1'b1; end
	else                 begin nt_acc <= nt_sum[19:0]; nce <= 1'b0; end
end

//----------------------------------------------------------------------------
// WHAT IS CONVERTED (header, 1). HST + 1 clocks per line: the line is below
// 20 kHz when HST + 1 > clock / 20 kHz, and 28 kHz or above when HST + 1 <=
// clock / 28 kHz, with the clocks of CLKSEL 0..3 (315/11, 270/11, 25.175,
// 21.0525 MHz): 1431.8, 1227.3, 1258.8, 1052.6 and 1022.7, 876.6, 899.1,
// 751.9. Registered at VCOMP.
//----------------------------------------------------------------------------
wire [10:0] th15 = (CLKSEL == 2'd0) ? 11'd1431 : (CLKSEL == 2'd1) ? 11'd1227 :
                   (CLKSEL == 2'd2) ? 11'd1258 : 11'd1052;
wire [10:0] th28 = (CLKSEL == 2'd0) ? 11'd1021 : (CLKSEL == 2'd1) ? 11'd875  :
                   (CLKSEL == 2'd2) ? 11'd898  : 11'd750;
wire is15 = (HST >= th15);
wire is31 = (HST <= th28);
reg  fam31;               // 31 kHz family: r = 6/5 and the raster locked to the CRTC (header, 5)

always @(posedge clk or negedge rstn_d) begin
	if(!rstn_d) begin
		tv_on <= 1'b0;
		tv_15k <= 1'b0;
		fam31 <= 1'b0;
	end
	else if(vcomp_ev) begin
		tv_on <= marty & ~is15;
		tv_15k <= is15;
		fam31 <= is31;
	end
end

assign tv_vref = fam31 ? 11'h046 : 11'h040;
wire   hlock   = fam31;

//----------------------------------------------------------------------------
// THE TV RASTER (header, 2 and 5). th counts NTSC clocks along the line:
// free, it wraps at 1819; locked, it restarts at every second HCOMP (a wrap
// at 2047 only if the CRTC stops). tv_v counts the half lines of the field:
// a half line starts when th becomes 0 or 910 (free) or at every HCOMP
// (locked); the field restarts after 525 of them (free), or, locked, only at
// the first half line after VCOMP whose phase (hl_par: 1 = the middle of a
// TV line) is the one the next field wants (the counter wraps at 2047 only
// if the CRTC stops). tv_field is the field: 1 when it started at the half
// line. HCOMP and VCOMP are the one-clk events hcomp_ev/vcomp_ev.
//----------------------------------------------------------------------------
reg  [10:0] th;
reg         hlk_tog;                                  // toggles at every HCOMP: 0 = the next HCOMP starts a TV line
reg  [10:0] tv_v;
reg         tv_field;
reg         vc_pend;                                  // VCOMP seen, the field restart is due

wire        th_wrap = hlock ? (th == 11'h7FF) : (th == TV_HTOT);
wire [10:0] th_n    = th_wrap ? 11'd0 : (th + 11'd1);
wire        ls_lock = hcomp_ev & ~hlk_tog;
wire        lock_rst = hlock & ls_lock;                 // locked: the TV line restarts now
wire        th_upd  = lock_rst | nce;
wire [10:0] th_nx   = lock_rst ? 11'd0 : th_n;          // the value th takes when th_upd
// a TV dot starts: th goes odd to even, and, locked, at the restart itself
// whatever th was (a line of an odd number of ticks ends with a one-tick
// dot in the front porch), so the dots sit at even th from the line start
// and HSYNC and the picture are at the same place on every line
wire        dot_ev  = th_upd & (lock_rst | (th[0] & ~th_nx[0]));
wire        hl_ev   = hlock ? hcomp_ev : (nce & ((th_n == 11'd0) | (th_n == TV_HMID)));
wire        hl_par  = hlock ? hlk_tog : (th_n == TV_HMID);
wire        ls_ev   = hlock ? ls_lock : (nce & (th_n == 11'd0));
assign      nt_rst  = lock_rst;

wire        wrap_ev  = hlock ? (tv_v == 11'h7FF) : (tv_v == TV_VTOT);
wire        restart  = hlock & (vc_pend | vcomp_ev) & (hl_par == ~tv_field);
wire [10:0] tv_v_n   = (restart | wrap_ev) ? 11'd0 : (tv_v + 11'd1);
wire        fstart_w = hl_ev & (restart | wrap_ev);
wire        dispv_n  = (tv_v_n >= TV_VDS) & (tv_v_n < TV_VDE);         // the line that starts is in the picture
wire        first_n  = (tv_v_n == TV_VDS) | (tv_v_n == TV_VDS + 11'd1);  // ... and is its first line (field 0 / 1)
wire        hs_nx    = (th_nx < TV_HSW);
wire        vs_nx    = hl_ev ? (tv_v_n < TV_VSW) : (tv_v < TV_VSW);

//----------------------------------------------------------------------------
// THE LINE RULE (header, 3): a, k and the ring bank of a, stepped per picture
// line; the three weights of a dot from k and the slot.
//----------------------------------------------------------------------------
reg   [2:0] k;
reg   [2:0] abank;
reg         dispv;                                    // the current TV line is in the picture
reg  [10:0] ofs_r;                                    // the CRTC clock of TV dot 0 (header, 4)
wire        kge3 = (k >= 3'd3);

function automatic [2:0] add6(input [2:0] b, input [1:0] s);
	reg [3:0] t;
	begin
		t = {1'b0, b} + {2'b00, s};
		if(t >= 4'd6) t = t - 4'd6;
		add6 = t[2:0];
	end
endfunction

function automatic [4:0] wgt(input r12, input [2:0] kk, input [1:0] s);
	begin
		if(!r12) wgt = (s == 2'd2) ? 5'd0 : 5'd16;
		else case(kk)
		3'd0:    wgt = (s == 2'd0) ? 5'd16 : (s == 2'd1) ? 5'd13 : 5'd3;
		3'd1:    wgt = (s == 2'd0) ? 5'd13 : (s == 2'd1) ? 5'd13 : 5'd6;
		3'd2:    wgt = (s == 2'd0) ? 5'd10 : (s == 2'd1) ? 5'd12 : 5'd10;
		3'd3:    wgt = (s == 2'd0) ? 5'd6  : (s == 2'd1) ? 5'd13 : 5'd13;
		default: wgt = (s == 2'd0) ? 5'd3  : (s == 2'd1) ? 5'd13 : 5'd16;
		endcase
	end
endfunction

// where the row of a layer starts on the line: HAJ when it is past HDS, HDS
// otherwise, as tvideo (its header, 9); registered once, as there
reg  [10:0] hst0, hst1;
always @(posedge clk) begin
	hst0 <= (HAJ0 > HDS0) ? HAJ0 : HDS0;
	hst1 <= (HAJ1 > HDS1) ? HAJ1 : HDS1;
end

// dot 0 is the CRTC clock in the middle of the layer-0 picture less 320: the
// picture runs from the start of its row to HDE0, or to the end of the line
// (HST + 1) when HDE0 is past it (header, 4)
wire [11:0] hline = {1'b0, HST} + 12'd1;
wire [11:0] hend0 = ({1'b0, HDE0} > hline) ? hline : {1'b0, HDE0};
wire [11:0] hmid  = {1'b0, hst0} + hend0;
wire [10:0] hmidh = hmid[11:1];
wire [10:0] ofs_w = (hmidh >= 11'd320) ? (hmidh - 11'd320) : 11'd0;

always @(posedge clk or negedge rstn_d) begin
	if(!rstn_d) begin
		th        <= 11'd0;
		hlk_tog   <= 1'b0;
		tv_v      <= 11'd0;
		tv_field  <= 1'b0;
		vc_pend   <= 1'b0;
		tv_fstart <= 1'b0;
		tv_sample <= 1'b0;
		tv_a      <= 10'd0;
		k         <= 3'd0;
		abank     <= 3'd0;
		dispv     <= 1'b0;
		ofs_r     <= 11'd0;
	end
	else begin
		if(hcomp_ev) hlk_tog <= ~hlk_tog;
		if(th_upd) th      <= th_nx;

		if(!hlock)               vc_pend <= 1'b0;
		else if(hl_ev & restart) vc_pend <= 1'b0;
		else if(vcomp_ev)        vc_pend <= 1'b1;

		if(hl_ev) begin
			tv_v <= tv_v_n;
			if(restart)      tv_field <= ~tv_field;
			else if(wrap_ev) tv_field <= hl_par;
		end

		// to videocont, only with the TV output on (header, 7)
		tv_fstart <= tv_on & fstart_w;
		tv_sample <= tv_on & ls_ev & ((tv_v_n == TV_VSMP) | (tv_v_n == TV_VSMP + 11'd1));

		if(fstart_w) begin
			tv_a  <= 10'd0;
			k     <= 3'd0;
			abank <= 3'd0;
			dispv <= 1'b0;
		end
		else if(ls_ev) begin
			dispv <= dispv_n;
			ofs_r <= ofs_w;
			if(first_n) begin
				tv_a  <= {9'd0, tv_field};
				k     <= {2'd0, tv_field} + 3'd1;   // 6/5: the patent's positions start at 1/5 (header, 3)
				abank <= {2'd0, tv_field};
			end
			else if(dispv_n) begin
				if(fam31) begin
					tv_a  <= tv_a + 10'd2 + {9'd0, kge3};
					k     <= kge3 ? (k - 3'd3) : (k + 3'd2);
					abank <= add6(abank, kge3 ? 2'd3 : 2'd2);
				end
				else begin
					tv_a  <= tv_a + 10'd2;
					abank <= add6(abank, 2'd2);
				end
			end
		end
	end
end

//----------------------------------------------------------------------------
// THE SOURCE PIXEL (header, 4). c is the CRTC clock the current dot shows,
// hpos/zc the zoom counters of tvideo (V1HPOSZ/Zcount0): at the TV line
// start they are run from clock 0 up to the clock of dot 0, one step per
// clk, then one step per picture dot. The step uses the clock just shown
// and gives the state of the next one, as the native counters do.
//----------------------------------------------------------------------------
reg  [10:0] c;
reg         prer;                                     // pre-roll running
reg  [10:0] hpos0, hpos1;
reg   [3:0] zc0, zc1;
reg         tk_de;                                    // the current dot is in the picture
reg   [2:0] sl;                                       // clk slot inside the dot
wire        hde_nx = (th_nx >= TV_HDS) & (th_nx < TV_HDE);

always @(posedge clk or negedge rstn_d) begin
	if(!rstn_d) begin
		c     <= 11'd0;
		prer  <= 1'b0;
		hpos0 <= 11'd0;
		hpos1 <= 11'd0;
		zc0   <= 4'd0;
		zc1   <= 4'd0;
		tk_de <= 1'b0;
		sl    <= 3'd7;
	end
	else begin
		if(dot_ev) begin
			tk_de <= hde_nx & dispv;
			sl    <= 3'd0;
		end
		else if(sl != 3'd7) sl <= sl + 3'd1;

		if(ls_ev) begin
			c     <= 11'd0;
			prer  <= 1'b1;
			hpos0 <= 11'd0; zc0 <= ZH0;
			hpos1 <= 11'd0; zc1 <= ZH1;
		end
		else if(prer ? (c != ofs_r) : (dot_ev & tk_de)) begin
			c <= c + 11'd1;
			if(c >= hst0) begin
				if(zc0 == 4'd0) begin hpos0 <= hpos0 + 11'd1; zc0 <= ZH0; end
				else                  zc0 <= zc0 - 4'd1;
			end
			else begin hpos0 <= 11'd0; zc0 <= ZH0; end
			if(c >= hst1) begin
				if(zc1 == 4'd0) begin hpos1 <= hpos1 + 11'd1; zc1 <= ZH1; end
				else                  zc1 <= zc1 - 4'd1;
			end
			else begin hpos1 <= 11'd0; zc1 <= ZH1; end
		end
		else if(prer) prer <= 1'b0;
	end
end

// bits per pixel as tvideo (GetPageBitsPerPixel); the FM-R plane mode is 16
// colours and its rows reach the ring packed four bits a pixel (videocont,
// header 12), read without the pixel offset as tvideo reads its planes
wire bpp0_16 = ~RMODE & ((single_page & (CL0 == 2'b10)) | (~single_page & (CL0 == 2'b01)));
wire bpp0_8  = ~RMODE & single_page & (CL0 == 2'b11);
wire bpp1_16 = (single_page & (CL1 == 2'b10)) | (~single_page & (CL1 == 2'b01));

wire [10:0] v1pos = RMODE ? hpos0 : (hpos0 + tv_poff0);
wire [10:0] v2pos = hpos1 + tv_poff1;

assign tv0_addr = bpp0_16 ? v1pos : bpp0_8 ? {1'b0, v1pos[10:1]} : {2'b00, v1pos[10:2]};
assign tv1_addr = bpp1_16 ? v2pos : {2'b00, v2pos[10:2]};

// the slot's source line: bank a + s, s = 0, 1, 2 in the clk slots 1, 2, 3
wire [1:0] tap  = (sl == 3'd2) ? 2'd1 : (sl == 3'd3) ? 2'd2 : 2'd0;
wire [2:0] bank = add6(abank, tap);
assign tv0_bank = bank;
assign tv1_bank = bank;

// the pixel of the word, as tvideo (little endian: the first pixel low)
wire [3:0] pix1n = (v1pos[1:0] == 2'b00) ? tv0_data[3:0]  :
                   (v1pos[1:0] == 2'b01) ? tv0_data[7:4]  :
                   (v1pos[1:0] == 2'b10) ? tv0_data[11:8] : tv0_data[15:12];
wire [3:0] pix1m = pix1n & RPEN;
wire [7:0] pix8  = v1pos[0] ? tv0_data[15:8] : tv0_data[7:0];
wire [3:0] pix2n = (v2pos[1:0] == 2'b00) ? tv1_data[3:0]  :
                   (v2pos[1:0] == 2'b01) ? tv1_data[7:4]  :
                   (v2pos[1:0] == 2'b10) ? tv1_data[11:8] : tv1_data[15:12];

assign PAL8ADDR  = pix8;
assign PAL41ADDR = pix1m;
assign PAL42ADDR = pix2n;

// the layer's own horizontal window at this dot (hlay0/hlay1 of tvideo: from
// the start of its row to HDE), and never past the end of the line (header, 4)
wire hv0 = (c >= hst0) & (c < HDE0) & (c <= HST);
wire hv1 = (c >= hst1) & (c < HDE1) & (c <= HST);
wire s_v = tk_de & ((sl == 3'd1) | (sl == 3'd2) | (sl == 3'd3));

//----------------------------------------------------------------------------
// THE PIPELINE (header, 6). Stage 1 registers the slot's words and flags
// while anapal registers the palette addresses; stage 2 is the mixer of
// tvideo on them; stage 3 the products; stage 4 the accumulator and, on the
// third slot, the result.
//----------------------------------------------------------------------------
reg         r1_v, r1_first, r1_last, r1_lay0, r1_lay1, r1_t4_0, r1_t8_0, r1_t4_1;
reg  [15:0] r1_d0, r1_d1;
reg   [4:0] r1_w;
reg         r2_v, r2_first, r2_last;
reg  [23:0] r2_rgb;
reg   [4:0] r2_w;
reg         r3_v, r3_first, r3_last;
(* multstyle = "dsp" *) reg [12:0] r3_r, r3_g, r3_b;
reg  [12:0] accR, accG, accB, resR, resG, resB;

always @(posedge clk or negedge rstn_d) begin
	if(!rstn_d) begin
		r1_v <= 1'b0; r1_first <= 1'b0; r1_last <= 1'b0;
		r2_v <= 1'b0; r2_first <= 1'b0; r2_last <= 1'b0;
		r3_v <= 1'b0; r3_first <= 1'b0; r3_last <= 1'b0;
	end
	else begin
		r1_v <= s_v; r1_first <= (sl == 3'd1); r1_last <= (sl == 3'd3);
		r2_v <= r1_v; r2_first <= r1_first; r2_last <= r1_last;
		r3_v <= r2_v; r3_first <= r2_first; r3_last <= r2_last;
	end
end

always @(posedge clk) begin
	// stage 1
	r1_d0   <= tv0_data;
	r1_d1   <= tv1_data;
	r1_t4_0 <= (pix1m != 4'h0);
	r1_t8_0 <= (pix8  != 8'h00);
	r1_t4_1 <= (pix2n != 4'h0);
	r1_lay0 <= hv0 & show0 & tv0_bval[bank];
	r1_lay1 <= hv1 & show1 & tv1_bval[bank];
	r1_w    <= wgt(fam31, k, tap);
	// stage 2
	r2_rgb  <= mixrgb;
	r2_w    <= r1_w;
	// stage 3
	r3_r    <= r2_rgb[23:16] * r2_w;
	r3_g    <= r2_rgb[15:8]  * r2_w;
	r3_b    <= r2_rgb[7:0]   * r2_w;
	// stage 4
	if(r3_v) begin
		if(r3_last) begin
			resR <= (r3_first ? 13'd0 : accR) + r3_r;
			resG <= (r3_first ? 13'd0 : accG) + r3_g;
			resB <= (r3_first ? 13'd0 : accB) + r3_b;
		end
		else begin
			accR <= (r3_first ? 13'd0 : accR) + r3_r;
			accG <= (r3_first ? 13'd0 : accG) + r3_g;
			accB <= (r3_first ? 13'd0 : accB) + r3_b;
		end
	end
end

//----------------------------------------------------------------------------
// MIXER, the one of tvideo on the stage-1 registers and the palette outputs
//----------------------------------------------------------------------------
wire [23:0] rgb0 = bpp0_16 ? {r1_d0[9:5],   r1_d0[9:7],
                              r1_d0[14:10], r1_d0[14:12],
                              r1_d0[4:0],   r1_d0[4:2]} :
                   bpp0_8  ? {PAL8RED, PAL8GRN, PAL8BLU}
                           : {{2{PAL41RED}}, {2{PAL41GRN}}, {2{PAL41BLU}}};

wire [23:0] rgb1 = bpp1_16 ? {r1_d1[9:5],   r1_d1[9:7],
                              r1_d1[14:10], r1_d1[14:12],
                              r1_d1[4:0],   r1_d1[4:2]}
                           : {{2{PAL42RED}}, {2{PAL42GRN}}, {2{PAL42BLU}}};

wire trans0 = bpp0_16 ? r1_d0[15] : bpp0_8 ? ~r1_t8_0 : ~r1_t4_0;
wire trans1 = bpp1_16 ? r1_d1[15] : ~r1_t4_1;

wire [23:0] mixrgb =
	( single_page && r1_lay0)                                   ? rgb0 :
	(!single_page && !priority_page && r1_lay0 && !trans0)      ? rgb0 :
	(!single_page && !priority_page && r1_lay1)                 ? rgb1 :
	(!single_page &&  priority_page && r1_lay1 && !trans1)      ? rgb1 :
	(!single_page &&  priority_page && r1_lay0)                 ? rgb0 :
	                                                             24'h000000;

//----------------------------------------------------------------------------
// OUTPUT: two dots after the dot, rounded to eight bits (the weights sum to
// 32: 255 stays 255), black outside the picture.
//----------------------------------------------------------------------------
reg         de_d1, hs_d1, vs_d1;
wire [13:0] rndR = {1'b0, resR} + 14'd16;
wire [13:0] rndG = {1'b0, resG} + 14'd16;
wire [13:0] rndB = {1'b0, resB} + 14'd16;

always @(posedge clk or negedge rstn_d) begin
	if(!rstn_d) begin
		de_d1 <= 1'b0; hs_d1 <= 1'b0; vs_d1 <= 1'b0;
		tvR <= 8'd0; tvG <= 8'd0; tvB <= 8'd0;
		tvHS <= 1'b0; tvVS <= 1'b0; tvDE <= 1'b0; tvF1 <= 1'b0;
		tvce <= 1'b0;
	end
	else begin
		tvce <= dot_ev;
		if(dot_ev) begin
			de_d1 <= tk_de;
			hs_d1 <= hs_nx;
			vs_d1 <= vs_nx;
			tvDE  <= de_d1;
			tvHS  <= hs_d1;
			tvVS  <= vs_d1;
			tvF1  <= tv_field;
			tvR   <= de_d1 ? rndR[12:5] : 8'd0;
			tvG   <= de_d1 ? rndG[12:5] : 8'd0;
			tvB   <= de_d1 ? rndB[12:5] : 8'd0;
		end
	end
end

endmodule
