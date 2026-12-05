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
    Version: 0.1 (bring-up)
    Date: 2026

*/

// Fujitsu FM Towns II MX — MiSTer core
// z486 (486-class CPU) + FM Towns hardware (video sprite/CRTC, YM2612 FM,
// RF5C68 PCM, DMA/PIC/timer, CD-ROM, SCSI/FDC, kanji ROM).
//
// The FM Towns hardware is in rtl/towns/TOWNSMiSTer.sv, which also drives the
// SDRAM (one board, no dual).
// The top level is based on the MiSTer top of the original, in the structure
// of the other MiSTer cores of the author.

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Unused / tie-off ports /////////
assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {DDRAM_CLK, DDRAM_BURSTCNT, DDRAM_ADDR, DDRAM_DIN, DDRAM_BE, DDRAM_RD, DDRAM_WE} = '0;

assign VGA_SL      = 0;
// VGA_F1: the field of the interlaced raster, from the CRTC (TOWNSMiSTer
// pVid_F1), as Saturn_top.sv (assign VGA_F1 = FIELD) and PSX.sv; it is 0 with
// the OSD "Interlace" off (see the option below), as it was tied before.
wire   vid_f1;
assign VGA_F1      = vid_f1;
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE    = 0;
assign HDMI_BLACKOUT  = 0;
// HDMI_BOB_DEINT: the OSD "Deinterlacing" option, assigned with the other
// status bits below (status is declared there)

assign AUDIO_S   = 1;          // FM Towns: signed audio samples
assign AUDIO_MIX = 0;

assign LED_USER  = ioctl_download & ~ldr_done;
assign LED_DISK  = {1'b0, disk_led};   // b[1]=0, the disk activity on b[0]
assign LED_POWER = 0;
assign BUTTONS   = 0;

assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;   // secondary SD slot unused (as the Template)

//----------------------------------------------------------------------------
// ASPECT OF THE PICTURE, from the CRTC timing.
//
// The framework stretches the DE area (the picture) into a box of
// VIDEO_ARX : VIDEO_ARY on the output. It was a fixed 4:3: whatever the CRTC
// programmed, the picture kept the same shape and only its dots moved. On the
// monitor the width of the picture is the fraction of the line it lasts and
// its height the fraction of the frame (Databook I-4-38..42: a horizontal
// time is (value) main clocks, a vertical one (value) half lines; the line is
// HST+1 clocks, the frame VST+1 half lines), so
//
//   ARX : ARY = (W / (HST+1)) : (H / ((VST+1)/2)) * k
//
// with W the DE dots of a line and H the DE lines of a frame, the two sizes
// the scaler works with (counted like hsize and vtot in sys/video_freak.sv),
// and k the ratio of the visible fractions of the monitor, fixed by the one
// mode whose shape the Databook gives: 640x480 at 31 kHz has 1:1 pixels
// (table I-4-1), i.e. set 1 of table I-4-23 (640 of 800 clocks, 480 of 525
// lines) is 4:3, which makes k = 8/7 and
//
//   ARX : ARY = 16 * W * (VST+1) : 21 * (HST+1) * H
//
// exactly 4:3 for set 1 (10752000 : 8064000). The two products come from one
// 27-bit shift-and-add multiplier (12 steps each) and are shifted right
// together until both fit in 12 bits, once per frame at VSYNC: about 40
// clocks. No wide multiplier and no divider: every path is a 27-bit adder or
// a shift on clk_sys, well clear of the timing-critical cones.
//----------------------------------------------------------------------------
wire [10:0] crtc_hst, crtc_vst;   // HST and VST of the CRTC (TOWNSMiSTer)
wire        vid_tv;               // the output is the 15 kHz TV picture (TOWNSMiSTer pVid_TV)
wire        vid_15k;              // the output is at 15 kHz (TOWNSMiSTer pVid_15K)
wire  [1:0] vid_clksel;           // CR1.CLKSEL, the main clock of the native output (TOWNSMiSTer pVid_CLKSEL)

// The picture as the scaler sees it: DE dots on the first DE line and DE
// lines per frame, counted on CE_PIXEL like hsize and vtot in video_freak.
reg  [11:0] de_hcnt = 0, de_vcnt = 0, pic_w = 0, pic_h = 0;
reg         de_d = 0, vs_d = 0, asp_go = 0;
always @(posedge clk_sys) begin
	asp_go <= 1'b0;
	if (CE_PIXEL) begin
		de_d <= vga_de_core;
		vs_d <= VGA_VS;
		if (VGA_VS & ~vs_d) begin
			de_vcnt <= 12'd0;
			pic_h   <= de_vcnt;
			asp_go  <= 1'b1;
		end
		if (vga_de_core) de_hcnt <= de_hcnt + 12'd1;
		if (~vga_de_core & de_d) begin
			de_vcnt <= de_vcnt + 12'd1;
			if (de_vcnt == 12'd0) pic_w <= de_hcnt;
			de_hcnt <= 12'd0;
		end
	end
end

// ARX:ARY = 16*W*(VST+1) : 21*(HST+1)*H. Bounds: W <= HST+1 <= 2048, H <=
// (VST+1)/2 <= 1024, so 16*W*(VST+1) <= 2^26 and 21*(HST+1)*H < 2^26: the
// products, the accumulator and the multiplicand (shifted left 11 times)
// fit in 27 bits. A frame without DE (H = 0) keeps the previous aspect.
localparam [1:0] ASP_IDLE = 2'd0, ASP_MUL1 = 2'd1, ASP_MUL2 = 2'd2, ASP_NORM = 2'd3;
reg  [1:0]  asp_st  = ASP_IDLE;
reg  [3:0]  asp_cnt = 0;
reg  [26:0] asp_acc = 0;          // product being made, then 21*(HST+1)*H
reg  [26:0] asp_m   = 0;          // multiplicand, shifted left each step
reg  [11:0] asp_q   = 0;          // multiplier, shifted right each step
reg  [26:0] asp_nx  = 0;          // 16*W*(VST+1)
reg  [11:0] ar_x = 12'd4;         // 4:3 until the first frame is measured
reg  [11:0] ar_y = 12'd3;
wire [16:0] pic_h21 = {1'b0, pic_h, 4'b0000} + {3'b000, pic_h, 2'b00} + {5'b00000, pic_h};
wire [26:0] asp_sum = asp_acc + asp_m;

always @(posedge clk_sys) begin
	case (asp_st)
	ASP_IDLE: if (asp_go && pic_w != 12'd0 && pic_h != 12'd0) begin
		asp_acc <= 27'd0;
		asp_m   <= {11'd0, pic_w, 4'b0000};
		asp_q   <= {1'b0, crtc_vst} + 12'd1;
		asp_cnt <= 4'd0;
		asp_st  <= ASP_MUL1;
	end
	ASP_MUL1, ASP_MUL2: begin
		if (asp_q[0]) asp_acc <= asp_sum;
		asp_m   <= {asp_m[25:0], 1'b0};
		asp_q   <= {1'b0, asp_q[11:1]};
		asp_cnt <= asp_cnt + 4'd1;
		if (asp_cnt == 4'd11) begin
			if (asp_st == ASP_MUL1) begin
				asp_nx  <= asp_q[0] ? asp_sum : asp_acc;
				asp_acc <= 27'd0;
				asp_m   <= {10'd0, pic_h21};
				asp_q   <= {1'b0, crtc_hst} + 12'd1;
				asp_cnt <= 4'd0;
				asp_st  <= ASP_MUL2;
			end
			else asp_st <= ASP_NORM;
		end
	end
	ASP_NORM: begin
		if (asp_nx[26:12] != 15'd0 || asp_acc[26:12] != 15'd0) begin
			asp_nx  <= {1'b0, asp_nx[26:1]};
			asp_acc <= {1'b0, asp_acc[26:1]};
		end
		else begin
			ar_x   <= asp_nx[11:0];
			ar_y   <= (asp_acc[11:0] == 12'd0) ? 12'd1 : asp_acc[11:0];
			asp_st <= ASP_IDLE;
		end
	end
	endcase
end

// Scale and vertical crop: the standard block of the framework
// (sys/video_freak.sv), which is what gives Normal, V-Integer, Narrower and
// Wider, and which also works out the aspect once the picture is cropped.
// ARX/ARY are the aspect above; the integer modes keep it too.
wire [2:0] vcrop_sel = status[21:19];
wire [11:0] vcrop = (vcrop_sel == 3'd1) ? 12'd270 :
                    (vcrop_sel == 3'd2) ? 12'd216 :
                    (vcrop_sel == 3'd3) ? 12'd200 :
                    (vcrop_sel == 3'd4) ? 12'd180 : 12'd0;

wire vga_de_core;

video_freak video_freak
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.VGA_VS(VGA_VS),
	.HDMI_WIDTH(HDMI_WIDTH),
	.HDMI_HEIGHT(HDMI_HEIGHT),
	.VGA_DE(VGA_DE),
	.VIDEO_ARX(VIDEO_ARX),
	.VIDEO_ARY(VIDEO_ARY),

	.VGA_DE_IN(vga_de_core),
	// the TV picture of tvconv (vid_tv) is a television's 4:3, not the CRTC's
	// timing (its 640 x 200 lines a field sit 85% x 83% in the NTSC active area)
	.ARX(vid_tv ? 12'd4 : ar_x),
	.ARY(vid_tv ? 12'd3 : ar_y),
	.CROP_SIZE(vcrop),
	.CROP_OFF(5'd0),
	.SCALE(status[18:16])
);

`include "build_id.v"
localparam CONF_STR = {
	"FmTownsIIMX;;",
	"-;",
	"OGI,Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer,HV-Integer;",
	"OJL,Vertical crop,Off,270,216,200,180;",
	// Interlace (status[15]): off = the 15 kHz interlaced sets (VST even, an
	// odd number of half lines per frame) are shown as always, 240p: both
	// fields the same rows, VSYNC on whole lines, VGA_F1 = 0; on = the raster
	// is sent interlaced as the real CRTC does (rtl/towns/tvideo.sv, header
	// 8): VSYNC at the half line in field 1, the rows of FA + FO in field 1,
	// VGA_F1 = the field. Deinterlacing (status[25]) is HDMI_BOB_DEINT, the
	// weave/bob choice of the HDMI scaler for an interlaced input, exposed as
	// PSX.sv ("P1O[41],Deinterlacing,Weave,Bob;") and Saturn_top.sv do; it
	// has no effect while VGA_F1 is 0.
	"OF,Interlace,Off,On;",
	// 15 kHz (Marty) (status[26]): on = the 24 kHz and 31 kHz modes (the
	// BIOS, TownsOS, the games) go out as a 15 kHz interlaced NTSC picture
	// (480i), the conversion of the FM Towns Marty for a television set
	// (rtl/towns/tvconv.sv); the modes already at 15 kHz are untouched, with
	// the Interlace option above still theirs. Off (the default) = the output
	// of the CRTC as always.
	"OQ,15 kHz (Marty),Off,On;",
	"OP,Deinterlacing,Weave,Bob;",
	// CRT Adjust (status[34], cursors status[52:35]): the analog output only,
	// the module is in sys_top (sys/crt_adjust_sys.sv); H1 hides the cursors
	// with it Off. Entries of Night Slashers.
	"O[34],CRT Adjust,Off,On;",
	"H1O[39:35],CRT H-Size,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	"H1O[46:40],CRT H-Position,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,+16,+17,+18,+19,+20,+21,+22,+23,+24,+25,+26,+27,+28,+29,+30,+31,+32,+33,+34,+35,+36,+37,+38,+39,+40,+41,+42,+43,+44,+45,+46,+47,+48,-48,-47,-46,-45,-44,-43,-42,-41,-40,-39,-38,-37,-36,-35,-34,-33,-32,-31,-30,-29,-28,-27,-26,-25,-24,-23,-22,-21,-20,-19,-18,-17,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	"H1O[52:47],CRT V-Shift,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,+16,+17,+18,+19,+20,+21,+22,+23,+24,+25,+26,+27,+28,+29,+30,+31,-32,-31,-30,-29,-28,-27,-26,-25,-24,-23,-22,-21,-20,-19,-18,-17,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	"-;",
	// Floppy (rtl/towns/FDC/MiST8877.v): D77 and D88 are the same container
	// (Tsugaru, IsD77Extension), read through the track table; HDM is the raw
	// FM Towns 2HD image (1232 KB: 77 x 2 x 8 x 1024), recognised by its exact
	// size (raw_mode, which also takes the 1440K, 720K, 640K and 320K raw
	// images). The boot disks of the CD games circulate as .BIN (a raw 1232K
	// image, often with filler at the end: MiST8877 tells it from a D88 by its
	// header), but in the same folders .BIN are also the CD tracks: "Floppy
	// BIN" (status[54], menumask bit 2) lists them in the floppy slots only
	// when Show. One line or the other: H2 hides when Show, h2 when Hide. IMG
	// does not fit: Main_MiSTer keeps the extensions in 12 characters
	// (menu.cpp, fs_pFileExt[13]), four of them.
	"O[54],Floppy BIN,Hide,Show;",
	"H2S0,D77D88HDM,FDD0;",
	"h2S0,D77D88HDMBIN,FDD0;",
	"H2S1,D77D88HDM,FDD1;",
	"h2S1,D77D88HDMBIN,FDD1;",
	// CD (arm/patches/0002-fmtowns-cue-toc.patch, fmtowns_mount_cd): every
	// listed format gives the real TOC with the audio tracks. .CUE (one or
	// more files, FLAC audio tracks included; a .CUE with a .CCD of the same
	// name next to it loads the .CCD, the only one consistent with a CloneCD
	// .IMG), .CHD, .ISO (one data track), .CCD (CloneCD), .MDS (Alcohol, with
	// its .MDF), .NRG (Nero). The .IMG / .BIN / .MDF data files are not
	// listed: picked alone they would lose the TOC (the ARM still maps them
	// to their .CCD / .CUE / .MDS), and the loose .BIN of the library are
	// floppies.
	"S2,CUECHDISOCCDMDSNRG,CD-ROM;",
	// HDD: raw sector dumps, taken as they are (Tsugaru does not filter by
	// extension). HDD, H0 and H1 are the FM Towns image names (H0/H1: the
	// drive images of UNZ / Tsugaru, e.g. Alltynex.h0, MS-DOS 6.2 L10.h1),
	// VHD the MiSTer one. IMG is not listed: in the FM Towns folder it is the
	// CloneCD CD image.
	"S3,HDDH0 H1 VHD,HDD;",
	"-;",
	"R6,EJECT FDD0;",
	"R7,EJECT FDD1;",
	"R8,EJECT CD;",
	"R9,EJECT HDD;",
	"RA,EJECT ALL;",
	"-;",
	// The FM Towns keeps its configuration in a CMOS RAM (Tsugaru CMOSRAM),
	// hence the names. "F1", not "FS1": with S (opensave) the HPS mounts
	// saves/FmTownsIIMX/<file>.sav on slot 0, our FDD0, at the end of the load
	// (Main_MiSTer user_io.cpp, user_io_file_tx: "if (opensave) ...
	// user_io_file_mount(buf, 0, 1)"), and the floppy in FDD0 was lost.
	"F1,RAMDAT,Load CMOS;",
	"R3,Save CMOS;",
	"O45,Mouse,Off,PORT 1,PORT 2,FMR;",
	// Pad 1 as the mouse (status[55]), for the programs that need a pointer
	// (an icon to double click in TownsOS): it takes the place of the PS/2
	// mouse on the port chosen by "Mouse", on PORT 1 when "Mouse" is Off
	// (mousecon below; rtl/towns/TOWNSMiSTer.sv, PAD MOUSE).
	"O[55],Pad Mouse,Off,On;",
	// Pad on the joystick ports (status[33:32]): the standard 2-button pad,
	// the Fujitsu 6-button pad, the Capcom CPSF joystick (townspad6.sv). A
	// game that knows more pads keeps its own choice (Super Street Fighter II:
	// types 0 = 2 buttons, 1 and 2 = CPSF, 3 = 6 buttons in its key setup).
	"O[33:32],Joypad,2 Buttons,6 Buttons,Capcom CPSF;",
	// Speed of the machine: the cpu_throttle of the z486.
	// status[24:22]; the first entry is the default, the MX at its 66 MHz.
	"OMO,CPU,66 MHz,33 MHz,25 MHz,20 MHz,16 MHz;",
	// FAST mode of the machine (status[31], 0 = On, the default as on
	// Tsugaru): the CMOS cell the BIOS reads at power-on, written at every
	// reset (rtl/towns/CMOS/cmosram.sv, FM_WORD). Not the CPU clock above.
	"OV,FAST Mode,On,Off;",
	// Memory test of the BIOS at power-on (status[56], 0 = Quick, the default):
	// Quick only clears the RAM, Full writes and reads it back. The CMOS cell
	// the BIOS reads, written at every reset (rtl/towns/CMOS/cmosram.sv, MT_WORD).
	"O[56],Memory Test,Quick,Full;",
	// No "RAM Disk" entry (status[12] is free): the RAM disk of TownsOS needs
	// three CMOS settings that TownsOS writes itself (rtl/towns/CMOS/cmosram.sv,
	// "THE RAM DISK OF TOWNSOS"); an entry that wrote only one of them at every
	// reset made no RAM disk and cleared one set up from TownsOS.
	// Main RAM of the machine (status[30:27]), taken at the next reset: the
	// sizes of the FM Towns II MX, the machine of the core (MAME
	// fmtowns.cpp, townsmx: 8 MB standard, 4..100 MB with expansions), up to
	// 28 MB, all this SDRAM holds above the 4 MB of ROM, VRAM and PCM. 28 MB
	// is the default; Indy 4 (CD) stops at its first spoken line with 28 MB
	// and plays with 4 MB, on Tsugaru (-MEMSIZE) as on the core.
	"ORU,RAM,28 MB,24 MB,22 MB,20 MB,16 MB,14 MB,12 MB,10 MB,8 MB,6 MB,4 MB;",
	"OD,CD,ARM,Direct;",
	// CD Audio Fix (status[53]): read by the ARM only (arm/src/support/fmtowns/
	// fmtowns.cpp, FMT_BADCUE_SHIFT), not used by the core. On = the audio
	// tracks are read 150 sectors further on, for the bad dumps made from the
	// wrong .cue of some CloneCD sets, whose music starts 2 s late. It acts
	// from the next sector read, while the game runs.
	"O[53],CD Audio Fix,Off,On;",
	"-;",
	"R2,Reset;",
	"J,A,B,C,X,Y,Z,Run,Select;",
	"V,v",`BUILD_DATE
};

/////////////////  CLOCKS  ////////////////////////
// ONE clock for the system and the SDRAM. clk_sys = 66.666667 MHz (PLL
// VCO 600 MHz / 9) drives the CPU, every peripheral, the SDRAM controller
// (TOWNSMiSTer.ramclk, same net as sysclk) and the DDIO that makes SDRAM_CLK.
// The video runs on clk_sys too: the dot clock is an enable made by tvideo
// from CR1.CLKSEL (the four CRTC main clocks, exact on average); clk_vid (50
// MHz, 600 / 12) is no longer used. The 25/33.333
// MHz system clock with its glitch-free selector (OSD "CPU", status[11]) and
// the 75 MHz memory clock are gone: the speed of the machine is chosen with
// the cpu_throttle of the z486, not with the clock.
wire clk_sys, clk_vid;
wire pll_locked;

pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.outclk_1(clk_vid),
	.locked(pll_locked)
);

// SDRAM clock via DDIO: SDRAM_CLK = ~clk_sys, on the same clock as the
// controller. The chip samples on its rising edge, half a cycle after the
// controller's registers change.
altddio_out
#(
	.extend_oe_disable("OFF"),
	.intended_device_family("Cyclone V"),
	.invert_output("OFF"),
	.lpm_hint("UNUSED"),
	.lpm_type("altddio_out"),
	.oe_reg("UNREGISTERED"),
	.power_up_high("OFF"),
	.width(1)
)
sdramclk_ddr
(
	.datain_h(1'b0),
	.datain_l(1'b1),
	.outclock(clk_sys),
	.dataout(SDRAM_CLK),
	.aclr(1'b0),
	.aset(1'b0),
	.oe(1'b1),
	.outclocken(1'b1),
	.sclr(1'b0),
	.sset(1'b0)
);

/////////////////  HPS  ///////////////////////////

wire [127:0] status;
wire  [1:0] buttons;

wire [31:0] joystick_0, joystick_1;

// Joystick mapping -> FM Towns pad format (puu's pattern)
wire [11:0] joyA = ~{joystick_0[11:4],joystick_0[0],joystick_0[1],joystick_0[2],joystick_0[3]};
wire [11:0] joyB = ~{joystick_1[11:4],joystick_1[0],joystick_1[1],joystick_1[2],joystick_1[3]};

wire        ioctl_download;
wire        ioctl_upload;
// hps_io gives the index on 16 bits (io_din[15:0]); the core has always used
// it on 8 (comparisons with 8'd251/8'd252, INI_INDEX with the high byte at
// zero): the slice is written here instead of leaving it implicit in the
// connection.
wire [15:0] ioctl_index_hps;
wire  [7:0] ioctl_index = ioctl_index_hps[7:0];
wire        ioctl_wr;
wire        ioctl_rd;
wire [26:0] ioctl_addr;
wire  [7:0] ioctl_dout;
wire  [7:0] ioctl_din;

wire        ps2_kbd_clk_out;
wire        ps2_kbd_data_out;
wire        ps2_kbd_clk_in;
wire        ps2_kbd_data_in;
wire        ps2_mouse_clk_out;
wire        ps2_mouse_data_out;
wire        ps2_mouse_clk_in;
wire        ps2_mouse_data_in;

wire [31:0] sd_lba[4];
wire  [3:0] sd_rd;
wire  [3:0] sd_wr;
wire  [3:0] sd_ack;
// 14 bits: during a burst the HPS runs the address on through all the blocks
// of the transaction (sys/hps_io.sv:292), up to 16384 bytes.
wire [13:0] sd_buff_addr;
// blocks-1 per transaction, one per slot. Only the CD (slot 2) asks for
// bursts: the firmware decodes blks=((c>>9)&0x3F)+1 and transfers blksz*blks
// at once, so a whole sector costs ONE round to the ARM instead of five.
wire  [5:0] cd_blk_cnt;
wire  [5:0] sd_blk_cnt[4] = '{6'd0, 6'd0, cd_blk_cnt, 6'd0};
wire  [7:0] sd_buff_dout;
wire  [7:0] sd_buff_din[4];
wire        sd_buff_wr;
wire  [3:0] img_mounted;
// Eject from the OSD: a one-cycle pulse per slot (bits 6..9) plus a global one
// (bit A = 10) that raises them all together. TOWNSMiSTer turns it into a
// mount with size zero, which both cdif and the floppy read as "media
// removed".
reg   [4:0] eject_d;
reg   [3:0] eject_pulse;
always @(posedge clk_sys) begin
	eject_d     <= status[10:6];
	eject_pulse <= (status[9:6] & ~eject_d[3:0]) | {4{status[10] & ~eject_d[4]}};
end
// img_readonly of hps_io is ONE bit, valid only for the slot of the mount in
// progress ("valid only for active bit in img_mounted", sys/hps_io.sv:124;
// the two values update on the same edge, lines 464-465). The core wants one
// per slot, and MiST8877 reads it at every command (mist_readonly[selunit]).
// In the original it was connected to a 4-bit wire: bit 0 took the flag of the
// LAST mount of any slot and bits 1-3 stayed at zero, so FDD1 and the HDD were
// never write-protected. Here it is kept per slot, on its bit of img_mounted,
// as the modules do with img_size. In the cycle of the mount the slot sees the
// bit of hps_io directly: scsibuf stores it right there (scsibuf.sv:99-109),
// and the register updates only at the end of that cycle.
wire        img_readonly;
reg   [3:0] img_ro = 4'd0;
always @(posedge clk_sys) begin
	if(img_mounted[0]) img_ro[0] <= img_readonly;
	if(img_mounted[1]) img_ro[1] <= img_readonly;
	if(img_mounted[2]) img_ro[2] <= img_readonly;
	if(img_mounted[3]) img_ro[3] <= img_readonly;
end
wire  [3:0] mist_ro = (img_mounted & {4{img_readonly}}) | (~img_mounted & img_ro);
wire [63:0] img_size;

wire [10:0] ps2_key;
wire [64:0] sysrtc;

wire        ioctl_upload_req;

// CD CHANNEL ON THE EXTENSION BUS.
// It is the way the CD cores of MiSTer talk to the ARM: not the sd_lba block
// interface, but a mailbox of their own with two user commands (UIO_CD_GET
// 0x34 / UIO_CD_SET 0x35), and the sectors pushed by the ARM on the normal
// loading channel from the SD. See rtl/towns/CDC/cd_hps_ext.v.
wire [35:0] EXT_BUS;

// The instance leaves unconnected the outputs of hps_io the core does not use
// (joysticks 2-5, paddle, spinner, uart, ...): it is the practice of the MiSTer template.
/* verilator lint_off PINMISSING */
// PS2DIV: the PS/2 clock of the emulated keyboard and mouse toggles every
// PS2DIV+1 cycles of clk_sys: 66.67 MHz / (2 * 2667) = 12,5 kHz (the PS/2
// wants 10-16,7 kHz; 600 at 25 MHz gave 20,8 kHz).
hps_io #(.CONF_STR(CONF_STR), .CONF_STR_BRAM(1), .PS2DIV(2666), .PS2WE(1), .VDNUM(4)) hps_io   // CONF_STR_BRAM: the menu string in an M10K, as with the old sys (its default was 1)
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(EXT_BUS),

	.buttons(buttons),
	.status(status),
	// H1: the CRT cursors hidden with CRT Adjust Off; H2/h2: the floppy lines
	// with or without BIN (Floppy BIN, status[54])
	.status_menumask({13'd0, status[54], ~status[34], 1'b0}),
	.forced_scandoubler(forced_scandoubler),

	.sd_lba(sd_lba),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),

	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),

	.ioctl_download(ioctl_download),
	.ioctl_upload(ioctl_upload),
	.ioctl_index(ioctl_index_hps),
	.ioctl_wr(ioctl_wr),
	.ioctl_rd(ioctl_rd),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_din(ioctl_din),
	.ioctl_wait(ldr_wr),
	.ioctl_upload_req(ioctl_upload_req),
	// Save CMOS uploads the CMOS under index 1, the slot of Load CMOS
	.ioctl_upload_index(8'd1),

	.ps2_kbd_clk_out(ps2_kbd_clk_out),
	.ps2_kbd_data_out(ps2_kbd_data_out),
	.ps2_kbd_clk_in(ps2_kbd_clk_in),
	.ps2_kbd_data_in(ps2_kbd_data_in),
	.ps2_mouse_clk_out(ps2_mouse_clk_out),
	.ps2_mouse_data_out(ps2_mouse_data_out),
	.ps2_mouse_clk_in(ps2_mouse_clk_in),
	.ps2_mouse_data_in(ps2_mouse_data_in),

	.ps2_key(ps2_key),

	.RTC(sysrtc),

	.joystick_0(joystick_0),
	.joystick_1(joystick_1)
);
/* verilator lint_on PINMISSING */

/////////////////  RESET  /////////////////////////
// reset_n rises at the START of the load and must stay so: the ROM goes into
// the SDRAM THROUGH the core (TOWNSMiSTer: INI_ADDR, INI_WDAT, INI_OE), so
// holding the core in reset during the load would stop the logic that writes
// it, and nothing would reach the SDRAM.
reg reset_n = 0;
always @(posedge clk_sys) begin
	reg old_download;
	old_download <= ioctl_download;
	if(~old_download & ioctl_download) reset_n <= 1;
end

// RESET AT THE MOUNT OF THE CD.
// The FM Towns BIOS looks for the boot device during the POST. If the image
// is mounted AFTER, nobody repeats that search and the disk stays there
// without the BIOS ever looking at it: the boot from CD depended on WHEN the
// image was mounted. So mounting a CD restarts the machine.
//
// The pulse of img_mounted lasts one cycle: it is extended (mnt_rst, 131071
// cycles, 1.97 ms at 66.67 MHz), because rstn crosses all the subsystems. The
// SDRAM refresh stops for that time, but its retention is 64 ms, and the
// reset of the OSD (status[2]) does the same without losing the ROM loaded in
// the SDRAM.
//
// Conditions:
// - img_size != 0: the eject comes as a mount with size zero, and removing
//   the disk must not restart the machine;
// - ldr_done: never while the ROM loads, nor before its load begins (ldr_done
//   is 0 from power-up). At start-up MiSTer mounts the previous CD image and
//   loads boot.rom almost together, and a reset at the mount arriving first
//   would fall on the load. It is not needed then: a disk present before the
//   POST is found by the POST itself. It is not deferred either: that would
//   only move the race;
// - not in the Direct CD mode.
//
// The disk does NOT disappear with the reset: in cdif.sv the latch cd_size is
// not cleared by rstn, so at the restart the BIOS finds the CD present. The
// ROM loader is not reset by it: TOWNSMiSTer runs it on deprstn
// (ldr_rstn_raw = deprstn).
//
// The end of a CMOS load restarts the machine too (sram_loaded below).
// CD: 0 = sectors pushed by the ARM, 1 = read directly by the core from the CD
// slot (block interface), as before the ARM channel.
wire        cd_direct = status[13];
// Load CMOS: the CMOS is read by the BIOS at power-on, so a file loaded into
// it means nothing until the machine starts over. The reset is taken on the
// END of the download (falling edge), never during it: the bytes are written
// through the port that the reset does not touch, but a reset in the middle
// would restart the machine on a half-written configuration.
// Only the low six bits are the menu index: the HPS puts the number of the
// extension the file matched in the list ("RAMDAT": RAM=0, DAT=1) in bits
// 7:6 (Main_MiSTer menu.cpp: idx = user_io_ext_idx(selPath, fs_pFileExt)
// << 6 | ioctl_index). Compared on all eight bits, a cmos.dat arrived as
// 0x41 and was never written.
wire        sram_dl = ioctl_download & (ioctl_index[5:0] == 6'd1);
reg         sram_dl_d = 0;
always @(posedge clk_sys) sram_dl_d <= sram_dl;
wire        sram_loaded = sram_dl_d & ~sram_dl;

reg [16:0] mnt_rst = 0;
always @(posedge clk_sys) begin
	// in direct mode mounting the CD does not reset the core, as before
	if(img_mounted[2] && img_size != 0 && ldr_done && !cd_direct) mnt_rst <= 17'h1ffff;
	else if(sram_loaded && ldr_done)                mnt_rst <= 17'h1ffff;
	else if(mnt_rst != 0)                           mnt_rst <= mnt_rst - 17'd1;
end
wire mount_reset = (mnt_rst != 17'd0);

wire reset = buttons[1] | status[2] | mount_reset;

// CD mailbox. cd_out carries the request of the core (sector number plus the
// handshake bit), cd_in the answer of the ARM, cd_data_ready says whether
// there is room for a sector: it is the flow control that keeps a full ring
// from being delivered to.
wire [48:0] cd_in;
wire [48:0] cd_out;
wire        cd_data_ready;
// The ARM has read the current request: see cd_hps_ext.v
wire        cd_ack;
wire        cdda_ready = 1'b0;   // CD-DA not hooked up

cd_hps_ext cd_ext
(
	.clk_sys(clk_sys),
	.EXT_BUS(EXT_BUS),
	.cd_in(cd_in),
	.cd_out(cd_out),
	.cd_data_ready(cd_data_ready),
	.cdda_ready(cdda_ready),
	.cd_ack(cd_ack)
);

/////////////////  CORE FM TOWNS  /////////////////
assign CLK_VIDEO = clk_sys;   // the video runs on the system clock too, CE_PIXEL is the dot clock enable

wire        disk_led;
// Pad Mouse (OSD, status[55]): pad 1 drives the mouse.
wire        pad_mouse     = status[55];
// Mouse port (OSD "Mouse", status[5:4]): 0 = Off, 1 = PORT 1, 2 = PORT 2, 3 = FMR.
// With Pad Mouse On and Mouse Off the mouse goes on PORT 1, so turning Pad
// Mouse on is enough; turning it off gives back the choice of "Mouse".
wire  [1:0] mousecon = (pad_mouse && status[5:4] == 2'd0) ? 2'd1 : status[5:4];
// Joypad type (status[33:32]): 0 = the standard 2-button pad, 1 = the Fujitsu
// 6-button pad, 2 = the Capcom CPSF joystick (3 is not offered: 2 buttons).
wire        pad6btn  = (status[33:32] == 2'd1);
wire        padcpsf  = (status[33:32] == 2'd2);
wire        cmosstore = status[3];
// CPU speed for the cpu_throttle of the z486: 0 = 66 MHz (full), 1 = 33,
// 2 = 25, 3 = 20, 4 = 16 (OSD "CPU", status[24:22]).
wire  [2:0] cpu_speed = status[24:22];
// FAST Mode (OSD, status[31]): 0 = On. CMOS cell 0x615, written at reset.
wire        cmos_fastmode = ~status[31];
// Memory Test (OSD, status[56]): 0 = Quick. CMOS cell 0x60D, written at reset.
wire        cmos_memquick = ~status[56];
// Main RAM (OSD, status[30:27]): 0..10 = 28, 24, 22, 20, 16, 14, 12, 10, 8, 6, 4 MB.
// It is the RAM installed in the machine: taken while the core is held in
// reset (its rstn is reset_n & ~reset, see the instance) and kept until the
// next reset, as Tsugaru fixes it for the session (-MEMSIZE).
reg   [3:0] ram_sel = 4'd0;
always @(posedge clk_sys) if(!reset_n || reset) ram_sel <= status[30:27];
// Interlace (OSD, status[15]): see CONF_STR. Deinterlacing (status[25]):
// HDMI_BOB_DEINT as PSX.sv (status[41]) and Saturn_top.sv (status[29]).
wire        interlace = status[15];
assign HDMI_BOB_DEINT = status[25];
// 15 kHz (Marty) (OSD, status[26]): see CONF_STR
wire        marty = status[26];

//----------------------------------------------------------------------------
// CRT ADJUST, the values for the module in sys_top (analog output only, the
// HDMI takes the stream before it). Decode of Night Slashers (Template.sv
// 1418-1444): the core has no video_mixer, so only forced_scandoubler turns it
// off (doc 17 of MiSTer_Discovery_Docs, 1bis).
//----------------------------------------------------------------------------
wire forced_scandoubler;
reg              crt_on = 1'b0;
reg signed [4:0] crt_hsize = 5'sd0;      // H-Size, -16..+15
reg        [6:0] crt_hpos_d = 7'd0;      // H-Position, the index in its list
reg signed [5:0] crt_vshift = 6'sd0;     // V-Shift, -32..+31 lines
reg       [11:0] crt_base = 12'd596;
always @(posedge clk_sys) if (CE_PIXEL) begin
	crt_on     <= status[34] & ~forced_scandoubler & vid_15k;   // 15 kHz only: a 24/31 kHz monitor is set from its own controls
	crt_hsize  <= $signed(status[39:35]);
	crt_hpos_d <= status[46:40];
	crt_vshift <= $signed(status[52:47]);
	// The read base: the period of CE_PIXEL in 1/256 clk, D/N of the enables of
	// tvideo (DOT CLOCK: 880000 / 378000, 324000, 332310, 277893 for CLKSEL
	// 0..3) and of tvconv (a TV dot every two enables of CLKSEL 0, dot_ev).
	crt_base   <= vid_tv               ? 12'd1192 :   // 4.6561 clk
	              (vid_clksel == 2'd0) ? 12'd596  :   // 2.3280 clk, 28.6364 MHz
	              (vid_clksel == 2'd1) ? 12'd695  :   // 2.7160 clk, 24.5455 MHz
	              (vid_clksel == 2'd2) ? 12'd678  :   // 2.6481 clk, 25.175 MHz
	                                     12'd811;     // 3.1667 clk, 21.0525 MHz
end
// The menu keeps the INDEX in the list: 97 entries (0, +1..+48, -48..-1), so
// the wrap is on the length of the list (with 128, "-1" was -32 pixels).
wire signed [8:0] crt_hpos_i = (crt_hpos_d <= 7'd48) ? $signed({2'b0, crt_hpos_d})
                                                     : $signed({2'b0, crt_hpos_d}) - 9'sd97;
// One step of H-Position is 4 samples (a sample is a CRTC main clock, or a TV
// dot with the Marty: the line has 910 to 1820 of them), the same -48..+48 in
// the menu: -192..+192, in the 9 signed bits of CRT_HPOS (|index| <= 48 fits
// in 7 bits, so the shift keeps the sign).
wire signed [8:0] crt_hpos   = {crt_hpos_i[6:0], 2'b00};
assign CRT_ON     = crt_on;
assign CRT_HSIZE  = crt_hsize;
assign CRT_HPOS   = crt_hpos;
assign CRT_VSHIFT = crt_vshift;
assign CRT_BASE   = crt_base;

// DEBUG/seekwait: default values (not in the menu)
wire        fdd_seekwait = 1'b0;
wire        fdd_txwait   = 1'b0;
wire [15:0] fint         = 16'd0;    // interrupts forced from the OSD: none

TOWNSMiSTer towns_top
(
	.sysclk(clk_sys),
	.ramclk(clk_sys),	// one clock: the two ports stay so the instances inside do not change
	.vidclk(clk_sys),	// video on the system clock: tvideo makes the dot clock enable from CR1.CLKSEL
	.plllock(pll_locked),

	.sysrtc(sysrtc),

	.pMemCke(SDRAM_CKE),
	.pMemCs_n(SDRAM_nCS),
	.pMemRas_n(SDRAM_nRAS),
	.pMemCas_n(SDRAM_nCAS),
	.pMemWe_n(SDRAM_nWE),
	.pMemUdq(SDRAM_DQMH),
	.pMemLdq(SDRAM_DQML),
	.pMemBa1(SDRAM_BA[1]),
	.pMemBa0(SDRAM_BA[0]),
	.pMemAdr(SDRAM_A),
	.pMemDat(SDRAM_DQ),

	// TRACK TABLE (ioctl download, index 251).
	// INI_WR cannot be reused: it is ldr_wr, which in this file is driven by
	// "if(ioctl_wr & ~ldr_done)" and so lives ONLY during the load of the
	// ROM. The TOC arrives at the mount of the CD, that is when ldr_done is
	// already high: from then on INI_WR never rises again.
	.TOC_WR(ioctl_wr & ioctl_download & (ioctl_index == 8'd251)),
	.TOC_ADDR(ioctl_addr[8:0]),
	.TOC_DAT(ioctl_dout),

	// STANDARD CD CHANNEL.
	// Request and status go through the mailbox on the extension bus; the
	// sector DATA arrives here, on the loading channel with index 252, the same
	// path any file from the SD comes in by, as in the other MiSTer CD cores:
	// the ARM opens one load per sector, so ioctl_addr starts from zero every
	// time (hps_io.sv:668) and is already the offset inside the sector.
	.CD_OUT(cd_out),
	.CD_IN(cd_in),
	.CD_DATA_READY(cd_data_ready),
	.CD_ACK(cd_ack),
	.CD_WR(ioctl_wr & ioctl_download & (ioctl_index == 8'd252)),
	.CD_ADDR(ioctl_addr[13:0]),
	.CD_DAT(ioctl_dout),
	.cd_direct(cd_direct),

	// boot1.rom, sent by Main_MiSTer before boot.rom when it is on the SD card:
	// a microcode image that replaces the one of the bitstream (z486_towns)
	.UCODE_DL(ioctl_download & (ioctl_index == 8'h40)),
	.UCODE_WR(ioctl_wr),
	.UCODE_DAT(ioctl_dout),

	.INI_INDEX({8'h00, ioctl_index}),
	.INI_ADDR(ioctl_addr[20:0]),
	.INI_WDAT(ioctl_dout),
	.INI_OE(ioctl_download & ~ldr_done & (ioctl_index == 8'd0)),	// index 0 only, see the ROM LOADER handshake
	.INI_WR(ldr_wr),
	.INI_ACK(ldr_ack),
	.INI_DONE(ldr_done),
	.INI_RDAT(ioctl_din),
	.INI_RD(ioctl_rd),
	.INI_ULREQ(ioctl_upload_req),
	.INI_UL(ioctl_upload),

	.SRAM_WR(ioctl_wr & sram_dl),
	.SRAM_ADDR(ioctl_addr[12:0]),
	.SRAM_DAT(ioctl_dout),

	.pPs2Clkin(ps2_kbd_clk_out),
	.pPs2Clkout(ps2_kbd_clk_in),
	.pPs2Datin(ps2_kbd_data_out),
	.pPs2Datout(ps2_kbd_data_in),

	.pPmsClkin(ps2_mouse_clk_out),
	.pPmsClkout(ps2_mouse_clk_in),
	.pPmsDatin(ps2_mouse_data_out),
	.pPmsDatout(ps2_mouse_data_in),

	.pJoyA(joyA),
	.pJoyB(joyB),
	.pStrA(),		// strobe of the joypad connector: there are no pins on the MiSTer
	.pStrB(),

	.mist_mounted(img_mounted),
	.mist_eject(eject_pulse),
	.cpu_speed(cpu_speed),
	.mist_readonly(mist_ro),
	.mist_imgsize(img_size),

	.mist_lba0(sd_lba[0]),
	.mist_lba1(sd_lba[1]),
	.mist_lba2(sd_lba[2]),
	.mist_lba3(sd_lba[3]),
	.mist_rd(sd_rd),
	.mist_wr(sd_wr),
	.mist_ack(sd_ack),

	.mist_buffaddr(sd_buff_addr),
	.mist_blkcnt2(cd_blk_cnt),
	.mist_buffdout(sd_buff_dout),
	.mist_buffdin0(sd_buff_din[0]),
	.mist_buffdin1(sd_buff_din[1]),
	.mist_buffdin2(sd_buff_din[2]),
	.mist_buffdin3(sd_buff_din[3]),
	.mist_buffwr(sd_buff_wr),

	.pLed(disk_led),
	.cmosstore(cmosstore),
	.cmos_fastmode(cmos_fastmode),
	.cmos_memquick(cmos_memquick),
	.ram_sel(ram_sel),
	.fdd_seekwait(fdd_seekwait),
	.fdd_txwait(fdd_txwait),
	.mousecon(mousecon),
	.padmouse(pad_mouse),
	.pad6btn(pad6btn),
	.padcpsf(padcpsf),
	.interlace(interlace),
	.marty(marty),
	.fint(fint),

	.pVid_R(VGA_R),
	.pVid_G(VGA_G),
	.pVid_B(VGA_B),
	.pVid_HS(VGA_HS),
	.pVid_VS(VGA_VS),
	.pVid_En(vga_de_core),
	.pVid_Clk(CE_PIXEL),
	.pVid_HST(crtc_hst),
	.pVid_VST(crtc_vst),
	.pVid_F1(vid_f1),
	.pVid_TV(vid_tv),
	.pVid_CLKSEL(vid_clksel),
	.pVid_15K(vid_15k),

	.pSnd_L(AUDIO_L),
	.pSnd_R(AUDIO_R),

	.rstn(reset_n & ~reset)
);

/////////////////  ROM LOADER handshake  //////////
wire ldr_ack;
reg  ldr_wr = 0;
reg  ldr_done = 0;
always @(posedge clk_sys) begin
	reg old_ack, old_download;

	old_download <= ioctl_download;
	old_ack <= ldr_ack;

	if(~old_ack & ldr_ack & ldr_wr) ldr_wr <= 0;
	// Only the system ROM (boot.rom, index 0) goes through this loader.
	// inicopy writes and acknowledges only with INI_INDEX == 0 (TOWNSMiSTer:
	// ldr_en), and ioctl_wait holds the HPS while ldr_wr is up: a download of
	// another index arriving first -- Main_MiSTer sends boot1.rom..boot3.rom
	// (index 0x40, 0x80, 0xC0) BEFORE boot.rom -- raised ldr_wr and was never
	// acknowledged, the transfer stalled and the ROM never came. Its end must
	// not close the loader either.
	if(ioctl_wr & ~ldr_done & (ioctl_index == 8'd0)) ldr_wr <= 1;

	if(old_download & ~ioctl_download & (ioctl_index == 8'd0)) ldr_done <= 1;
end

endmodule
