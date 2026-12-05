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
//  TOWNSMiSTer -- the FM Towns hardware: CPU, memory, video, audio, CD,
//  floppy, SCSI, keyboard, mouse and all the system registers.
//
//  From the original VHDL top.
//
//  NOTES ON THE FORM:
//  - reserved names: the ports `int` and `reg` of some modules are connected
//    with the escaped identifier (`.\int (...)`), and the instance `cmos` is
//    named `cmosr` (cmos is a Verilog primitive);
//  - signal types: `wire` for everything driven by assign or by ports,
//    `logic` only for the registers written in processes. Quartus 17 refuses
//    an `inout logic` (error 10663 on pMemDat), and four signals have more
//    than one driver on different bits (crtcr_HSW1/HSW2/HST, mist_rd): with
//    nets that is allowed everywhere.
//
//  DEFECTS FIXED IN THE TOP:
//  - the buzzer did not listen to 0xCFF98 (rext_BEEPEN unconnected);
//  - the wait of the kanji read through I/O (kcg_iowait) did not reach the
//    CPU;
//  - (in FmTowns.sv) img_readonly was one bit carried on four: FDD1 and the
//    HDD were never write-protected.
//
//  The memory map constants the top uses (RAM_ROMSTART, RAM_SND) are
//  localparams below; the main RAM size is ram_mb, chosen in the OSD.
//============================================================================

// THE MACHINE IS AN FM TOWNS II MX, because that is the ROM the core runs:
// boot.rom is the system ROM of the MX (MAME fmtownsmx, fmtownsiimxbios.m79,
// CRC f3fc636e), its five parts in the order of boot.rom (dos 112872ee,
// dic 82d1daa2, fnt dd6fd544, f20 9f55a20c, sys afe4ebcf). The core used to
// answer the ID of a Model 1/2 (0x0101, 386DX, first generation) while the
// BIOS of a II-series 486 machine ran on it, and the other ports that depend
// on the model were a mix of UG and MX values. Now every one of them is what
// Tsugaru gives TOWNSTYPE_2_MX:
//   0x30/0x31  0x0C02: high byte 0Ch (towns.cpp MachineID, [2] pp.826), low
//              byte 2 for a 486 (Tsugaru gives 2 to the 486SX and the 486DX)
//   0x24       07h (UG and later)          0x4B0  0Fh (MX and later)
//   0x5EC      the FAST mode lamp (CX and later), with the wait registers
//   0xC34      7Fh, word transfer available (UG and later)
//   0x470-3    the MX registers; high resolution NOT available, because the
//              core has no high resolution CRTC (Tsugaru -NOHIGHRES)
module TOWNSMiSTer #(
	parameter logic [2:0]  CPUID     = 3'b010,
	parameter logic [15:3] MACHINEID = 13'b0000110000000,
	// The one clock of the system and of the SDRAM, in Hz: PLL VCO 600 MHz / 9.
	// Every time constant of the core derives from it (SCFREQ in kHz below,
	// the fractional accumulators, the SDRAM and sprite parameters, the RTC).
	parameter int SYSCLK_HZ = 66_666_667,
	// The same clock as an exact fraction, for the fractional dividers
	// (fracdiv in rtl/lib/sftgen.sv): SYSCLK_NUM / SYSCLK_DEN Hz.
	parameter int SYSCLK_NUM = 600_000_000,
	parameter int SYSCLK_DEN = 9,
	parameter int RAMAWIDTH = 24,
	parameter int ACFREQ    = 32000    // clock audio
)(
	input  wire                   sysclk,
	input  wire                   ramclk,
	input  wire                   vidclk,
	input  wire                   plllock,
	input  wire  [64:0]           sysrtc,
	output wire                   pMemCke,
	output wire                   pMemCs_n,
	output wire                   pMemRas_n,
	output wire                   pMemCas_n,
	output wire                   pMemWe_n,
	output wire                   pMemUdq,
	output wire                   pMemLdq,
	output wire                   pMemBa1,
	output wire                   pMemBa0,
	output wire  [12:0]           pMemAdr,
	inout  wire  [15:0]           pMemDat,
	input  wire                   TOC_WR,
	input  wire  [8:0]            TOC_ADDR,
	input  wire  [7:0]            TOC_DAT,
	output wire  [48:0]           CD_OUT,
	input  wire  [48:0]           CD_IN,
	output wire                   CD_DATA_READY,
	input  wire                   CD_ACK,
	input  wire                   CD_WR,
	input  wire  [13:0]           CD_ADDR,
	input  wire  [7:0]            CD_DAT,
	// OSD "CD": 0 = sectors pushed by the ARM (CD_*), 1 = read directly by the
	// core from the CD slot through the block interface (cd_direct).
	input  wire                   cd_direct,
	input  wire  [15:0]           INI_INDEX,
	input  wire  [20:0]           INI_ADDR,
	input  wire                   INI_OE,
	input  wire  [7:0]            INI_WDAT,
	output wire  [7:0]            INI_RDAT,
	input  wire                   INI_WR,
	input  wire                   INI_RD,
	output logic                  INI_ULREQ,
	input  wire                   INI_UL,
	// boot1.rom (ioctl index 0x40), when it is on the SD card: a microcode image
	// that replaces the one of the bitstream in the control store (z486_towns).
	input  wire                   UCODE_DL,
	input  wire                   UCODE_WR,
	input  wire  [7:0]            UCODE_DAT,
	// Load CMOS (ioctl index 1): the file is written straight into the CMOS.
	input  wire                   SRAM_WR,
	input  wire  [12:0]           SRAM_ADDR,
	input  wire  [7:0]            SRAM_DAT,
	output wire                   INI_ACK,
	input  wire                   INI_DONE,
	input  wire                   pPs2Clkin,
	output wire                   pPs2Clkout,
	input  wire                   pPs2Datin,
	output wire                   pPs2Datout,
	input  wire                   pPmsClkin,
	output wire                   pPmsClkout,
	input  wire                   pPmsDatin,
	output wire                   pPmsDatout,
	input  wire  [11:0]           pJoyA,
	input  wire  [11:0]           pJoyB,
	output wire                   pStrA,
	output wire                   pStrB,
	input  wire  [3:0]            mist_mounted,
	input  wire  [3:0]            mist_eject,
	// Speed of the machine (OSD "CPU"): 0 = 66 MHz (full), 1 = 33, 2 = 25,
	// 3 = 20, 4 = 16. Goes to the cpu_throttle of the z486 and to port 0x5ED.
	input  wire  [2:0]            cpu_speed,
	input  wire  [3:0]            mist_readonly,
	input  wire  [63:0]           mist_imgsize,
	output wire  [31:0]           mist_lba0,
	output wire  [31:0]           mist_lba1,
	output wire  [31:0]           mist_lba2,
	output wire  [31:0]           mist_lba3,
	output wire  [3:0]            mist_rd,
	output wire  [3:0]            mist_wr,
	input  wire  [3:0]            mist_ack,
	input  wire  [13:0]           mist_buffaddr,
	output wire  [5:0]            mist_blkcnt2,
	input  wire  [7:0]            mist_buffdout,
	output wire  [7:0]            mist_buffdin0,
	output wire  [7:0]            mist_buffdin1,
	output wire  [7:0]            mist_buffdin2,
	output wire  [7:0]            mist_buffdin3,
	input  wire                   mist_buffwr,
	output wire                   pLed,
	input  wire                   cmosstore,
	input  wire                   cmos_fastmode, // OSD "FAST Mode": CMOS cell 0x615, written at reset (cmosram)
	input  wire                   cmos_memquick, // OSD "Memory Test": 1 = Quick, CMOS cell 0x60D, written at reset (cmosram)
	input  wire  [3:0]            ram_sel,      // OSD: main RAM, 0..10 = 28, 24, 22, 20, 16, 14, 12, 10, 8, 6, 4 MB (taken by the top at reset)
	input  wire                   fdd_seekwait,
	input  wire                   fdd_txwait,
	input  wire  [1:0]            mousecon,
	input  wire                   padmouse,     // OSD "Pad Mouse": pad 1 drives the mouse (see PAD MOUSE)
	input  wire                   pad6btn,      // joypad: 0 = 2 buttons (standard), 1 = 6 buttons
	input  wire                   padcpsf,      // joypad: the Capcom CPSF joystick (townspad6.sv)
	input  wire                   interlace,    // OSD: 1 = the raster of an even VST is sent interlaced as the real CRTC does (tvideo, header 8)
	input  wire                   marty,        // OSD: 1 = the 24/31 kHz modes go out as a 15 kHz interlaced TV picture (tvconv.sv)
	input  wire  [15:0]           fint,
	output wire  [7:0]            pVid_R,
	output wire  [7:0]            pVid_G,
	output wire  [7:0]            pVid_B,
	output logic [15:0]           pSnd_L,
	output logic [15:0]           pSnd_R,
	output wire                   pVid_HS,
	output wire                   pVid_VS,
	output wire                   pVid_En,
	output wire                   pVid_Clk,
	// CRTC HST (main clocks per line - 1) and VST (half lines per frame - 1):
	// the aspect of the picture is worked out from them in FmTowns.sv
	output wire  [10:0]           pVid_HST,
	output wire  [10:0]           pVid_VST,
	// the field of the interlaced raster (VGA_F1 of the framework): 1 in
	// field 1, 0 in field 0 and always with interlace off or an odd VST
	output wire                   pVid_F1,
	// the output is the 15 kHz TV picture of tvconv (the aspect is the
	// television's, not the CRTC's)
	output wire                   pVid_TV,
	// the output is at 15 kHz: the TV picture, or a CRTC mode already at 15
	// kHz (the CRT Adjust of the framework works only there)
	output wire                   pVid_15K,
	// CR1.CLKSEL, the CRTC main clock: pVid_Clk is its enable (tvideo, DOT
	// CLOCK); the CRT Adjust of the framework reads at the same rate
	output wire  [1:0]            pVid_CLKSEL,
	input  wire                   rstn
);

//----------------------------------------------------------------------------
// CONSTANTS (from the original and its address package)
//----------------------------------------------------------------------------
// System clock in kHz, rounded (66667): the unit of the peripheral
// parameters (KBCONV, MOUSERECV, atarimouse, scsidev, MiST8877,
// sdrc_towns2, sprite_engine) and of the integer dividers below.
localparam int SCFREQ   = (SYSCLK_HZ + 500) / 1000;
// FRACTIONAL DIVIDERS (fracdiv, rtl/lib/sftgen.sv). The periodic ticks whose
// ratio to the clock is not an integer are exact: the clock is 600 MHz / 9,
// so 1 MHz (the 1 us tick of 0x26 and 0x68) is 3 pulses every 200 clocks
// (periods 67, 67, 66), 1.2288 MHz (PTC1 channel 4) is 288 every 15625, and
// 307.2 kHz (the 8253 clock) is one pulse of 1.2288 MHz out of four. Each
// pulse lasts one clock and two pulses are never adjacent.
// The 8253 clock used to come from an integer divider (25000/307 = 81, 0,47%
// fast), then from 24-bit fractional accumulators, one per tick (-5, +1 and
// -1 ppm; 24 registers and a 24-bit adder each). The dividers cost 9, 15 and
// 2 registers with adders of 2, 9 and 2 bits.
// PCM sample rate. The RF5C68 takes one sample every 384 clocks, and the chip
// runs from the same 8 MHz as the FM part (see the note on OPN_INC below, and
// MAME clocking the FM chip at 16/2 MHz), so 8.000.000 / 384 = 20.833,33 Hz.
// This used to say 19.200, taken from the Databook section on sampling, where
// that figure is the ceiling of the INPUT converter, not the playback rate:
// the same Databook whose note table the reference marks as wrong. At 19.200
// every sampled sound came out 8,5% low and 8,5% long.
// 3200 at 66.667 MHz gives 20.833,33 (it was 1200 at 25 MHz).
localparam int div_pcm = SCFREQ*1000/20833;
// FM synthesis tick. The YM2612 of the Towns is clocked at 8 MHz and makes one
// sample every 144 clocks: fs = 55.555.6 Hz. Three independent sources agree,
// and they agree against the Databook:
//   - the reference derives fs = phiM/(12*preScaler) = 55.555,56 Hz
//     (ym2612.h:554-600), and the figures taken from the Databook sit right
//     above, commented out and marked "Wrong values. Forget about it.", with
//     the one in use marked "Value calibrated for a real FM TOWNS";
//   - MAME clocks the chip at 16 MHz / 2 = 8 MHz (fmtowns.cpp), and
//     8.000.000 / 144 = 55.555,6 exactly;
//   - the crystals on the board are 4,9152, 28,63636 and 32 MHz: 8 MHz is
//     32/4, while the 7,2 MHz this used to assume comes from none of them.
// The 7,2 MHz came from the note table I-5-37 of the Databook, which is the
// very table the reference calls wrong; with it every note came out 182,40
// cents flat -- the whole music transposed down by a semitone and eighty --
// and, since the same tick paces timer A (one step per sample) and timer B
// (one every 16), the tempo ran 10% slow with it.
// OPN2 makes one sample every FSLENGTH = 198 pulses of `sft`, and 198 *
// 55.555,56 = 11.000.000 exactly, so `sft` runs at 11 MHz and FSLENGTH stays
// as it is. A fracdiv makes it exactly: 33 pulses every 200 clocks (periods
// of 6 and 7), so two pulses can never be adjacent -- the FM engine sees
// nothing new between pulses. (It was a 16-bit fractional accumulator, 10813
// at 66.667 MHz, -41 ppm: 16 registers and a 16-bit adder.)
localparam [27:0] RAM_ROMSTART = 28'h0000000;
localparam [27:0] RAM_SND      = 28'h0140000;

//----------------------------------------------------------------------------
// SIGNALS
//----------------------------------------------------------------------------
wire                     dotce;      // dot clock enable (tvideo): the CRTC main clock on sysclk
wire               [1:0] crtc_clksel; // CR1.CLKSEL, the CRTC main clock
wire                     deprstn;
logic                    cpurstn;
wire                     sysrstn;
wire                     ramrstn;
wire  [31:2]             mem_addr;
wire  [2:0]              mem_blen;
wire  [3:0]              mem_byteen;
wire                     mem_rd;
wire                     mem_wr;
wire  [31:0]             mem_rdata;
wire  [31:0]             mem_wdata;
wire                     mem_rdval;
wire                     mem_wait;
wire  [RAMAWIDTH-1:0]    sdr_cpuaddr;
wire  [15:0]             sdr_cpuwrdata;
wire                     sdr_cpuwr;
wire  [RAMAWIDTH-1:0]    sdr_comaddr;
wire  [15:0]             sdr_comwrdata;
wire                     sdr_comwr;
wire  [1:0]              sdr_combsel;
wire  [8:0]              sdr_comblen;
wire  [8:0]              sdr_cpublen;
wire  [1:0]              sdr_cpubsel;
wire  [8:0]              sdr_cpubnum;
wire                     sdr_cpudone;
wire                     sdr_initdone;
wire  [RAMAWIDTH-1:0]    sdr_pcmaddr;
wire  [15:0]             sdr_pcmrdata;
wire  [RAMAWIDTH:2]      ram_addr;
wire                     ram_rd;
wire                     ram_wr;
wire                     ram_rvrd;
wire                     ram_rvwr;
wire  [1:0]              ram_rvrsel;
wire  [3:0]              ram_rvwsel;
wire  [2:0]              ram_blen;
wire  [3:0]              ram_byteen;
wire  [31:0]             ram_rdat;
wire  [31:0]             ram_wdat;
wire                     ram_rdval;
wire                     ram_wait;
wire  [31:0]             ram_cpuwdata;
wire  [RAMAWIDTH:2]      ram_cpuaddr;
wire                     ram_cpurd;
wire                     ram_cpuwr;
wire  [2:0]              ram_cpublen;
wire  [3:0]              ram_cpubyteen;
wire  [RAMAWIDTH-1:0]    clr_addr;
wire                     clr_wr;
wire                     clr_rstn;
wire                     clr_done;
// the VRAM cleared again at every reset of the core (see RESET RELEASE)
wire  [RAMAWIDTH-1:0]    vclr_addr;
wire                     vclr_wr;
wire                     vclr_done;
wire                     vclr_rstn;
wire                     vclr_rstn_raw;
logic [1:0]              vclr_rstn_sr;
wire                     ramrstn_raw;
wire                     clr_rstn_raw;
wire                     ldr_rstn_raw;
wire                     sysrstn_raw;
// ramrstn is the asynchronous reset of the blocks of the memory side and the
// synchronous reset of the SDRAM controller (sdrc and sdrc_job reset
// synchronously). With one clock for the system and the memory the two uses
// are in the same clock domain, and the lint reports the register at its
// declaration too. The release is synchronous to the clock in both uses.
/* verilator lint_off SYNCASYNCNET */
logic [1:0]              ramrstn_sr;
/* verilator lint_on SYNCASYNCNET */
logic [1:0]              clr_rstn_sr;
logic [1:0]              ldr_rstn_sr;
logic [1:0]              sysrstn_sr;
wire  [4:0]              iocvr_addr;
wire  [3:0]              iocvr_byteen;
wire                     iocvr_rd;
wire                     iocvr_wr;
wire  [31:0]             iocvr_rdat;
wire  [31:0]             iocvr_wdat;
wire                     iocvr_rval;
wire                     iocvr_wait;
wire  [31:0]             io_dbus;
wire                     io_wait;
wire                     io_rd;
wire                     io_wr;
wire  [15:0]             io_baddr;
wire  [15:0]             io_swaddr;
wire  [15:0]             io_dwaddr;
wire  [3:0]              io_byteen;
wire  [31:0]             odat_cpu;
wire  [15:0]             io_swdat;
wire  [7:0]              io_bwdat;
wire  [31:0]             cpu_memaddr;
wire  [31:0]             cpu_memwdata;
wire  [31:0]             cpu_memrdata;
wire  [3:0]              cpu_membyteen;
wire                     cpu_memwr;
wire                     cpu_memrd;
wire  [2:0]              cpu_memblen;
wire                     cpu_memrval;
wire                     cpu_memwait;
wire  [15:0]             cpu_ioaddr;
wire  [31:0]             cpu_iowdata;
wire  [3:0]              cpu_iobyteen;
wire                     cpu_iowr;
wire                     cpu_iord;
wire                     cpu_iorval;
wire                     cpu_iowait;
wire                     cpu_a20en;
wire                     cpu_intdo;
wire  [7:0]              cpu_ivect;
wire                     cpu_intdone;
wire  [31:2]             mmap_memaddr;
wire  [2:0]              mmap_memblen;
wire  [3:0]              mmap_membyteen;
wire                     mmap_memrd;
wire                     mmap_memwr;
wire  [31:0]             mmap_memwdata;
wire  [20:2]             ldr_addr;
wire  [31:0]             ldr_wdat;
wire                     ldr_aen;
wire                     ldr_wr;
logic                    ldr_ack;
wire                     ldr_done;
wire                     ldr_rstn;
wire                     ldr_en;
wire  [9:0]              cmos_iaddr;
wire                     cmos_ics;
wire  [31:0]             cmos_irdat;
wire                     cmos_idoe;
wire                     cmos_iwait;
wire  [10:0]             cmos_maddr;
wire  [3:0]              cmos_mbsel;
wire                     cmos_mcs;
wire                     cmos_mrd;
wire                     cmos_mwr;
wire  [31:0]             cmos_mrdat;
wire  [31:0]             cmos_mwdat;
wire                     cmos_mwait;
wire                     cmos_mrval;
wire                     tint_cs;
wire  [7:0]              tint_odat;
wire                     tint_doe;
wire                     tint_int;
wire                     tint_snden;
wire                     tint_rdt1;
wire                     tint_wrt1;
wire                     ptc0_cs;
wire  [7:0]              ptc0_odat;
wire                     ptc0_doe;
wire  [2:0]              ptc0_cin;
wire  [2:0]              ptc0_cout;
wire                     ptc1_cs;
wire  [7:0]              ptc1_odat;
wire                     ptc1_doe;
wire  [2:0]              ptc1_cin;
wire  [2:0]              ptc1_cout;
reg                      sft_307k;
wire                     sft_1229k;
wire                     it2_cs;
wire  [31:0]             it2_rdat;
wire                     it2_doe;
wire                     it2_int;
wire                     it2_sft;
wire                     crtcr_cs;
wire  [31:0]             crtcr_odat;
wire                     crtcr_doe;
wire  [7:0]              crtcr_HSW1;
wire  [10:0]             crtcr_HSW2;
wire  [10:0]             crtcr_HST;
wire  [4:0]              crtcr_VST1;
wire  [4:0]              crtcr_VST2;
wire  [4:0]              crtcr_EET;
wire  [10:0]             crtcr_VST;
wire  [15:0]             crtcr_FA0;
wire  [10:0]             crtcr_HAJ0;
wire  [10:0]             crtcr_HAJ1;
wire  [10:0]             vid_poff0;      // videocont -> tvideo: pixel offset inside the row
wire  [10:0]             vid_poff1;
wire  [15:0]             crtcr_FO0;
wire  [15:0]             crtcr_LO0;
wire  [15:0]             crtcr_FA1;
wire  [15:0]             crtcr_FO1;
wire  [15:0]             crtcr_LO1;
wire  [10:0]             crtcr_HDS0;
wire  [10:0]             crtcr_HDE0;
wire  [10:0]             crtcr_HDS1;
wire  [10:0]             crtcr_HDE1;
wire  [10:0]             crtcr_VDS0;
wire  [10:0]             crtcr_VDE0;
wire  [10:0]             crtcr_VDS1;
wire  [10:0]             crtcr_VDE1;
wire  [3:0]              crtcr_ZH0;
wire  [3:0]              crtcr_ZV0;
wire  [3:0]              crtcr_ZH1;
wire  [3:0]              crtcr_ZV1;
wire                     crtcr_PMODE;
wire  [1:0]              crtcr_CL1;
wire  [1:0]              crtcr_CL0;
wire                     crtcr_PR1;
wire                     vidcr_cs;
wire  [3:0]              vidcr_clmode;
wire  [7:0]              vidcr_odat;
wire                     vidcr_doe;
wire                     vidcr_pmode;
wire  [1:0]              vidcr_plt;
wire                     vidcr_ys;
wire                     vidcr_ym;
wire                     vidcr_pr1;
wire                     vidcr_single_page;
wire                     vidcr_priority_page;
wire                     vidcr_showpage0;
wire                     vidcr_showpage1;
wire                     vid_show0;
wire                     vid_show1;
wire                     vid_field;      // tvideo -> CRTCREG (status FIELD), videocont (FO field offset), pVid_F1: the field of the frame
// the 15 kHz Marty output (tvconv): the native output of tvideo, the TV
// output, the palette addresses of whichever is shown, the rings of videocont
wire  [7:0]              vid_R;
wire  [7:0]              vid_G;
wire  [7:0]              vid_B;
wire                     vid_en;
wire                     vid_ce;
wire                     tvc_on;
wire                     tvc_15k;        // the CRTC mode is 15 kHz (tvconv)
wire                     tvc_fstart;
wire                     tvc_sample;
wire  [9:0]              tvc_a;
wire  [10:0]             tvc_vref;
wire  [10:0]             tvc0_addr;
wire  [2:0]              tvc0_bank;
wire  [15:0]             tvc0_data;
wire  [5:0]              tvc0_bval;
wire  [10:0]             tvc1_addr;
wire  [2:0]              tvc1_bank;
wire  [15:0]             tvc1_data;
wire  [5:0]              tvc1_bval;
wire  [10:0]             tvc_poff0;
wire  [10:0]             tvc_poff1;
wire  [7:0]              tvc_pal8no;
wire  [3:0]              tvc_pal41no;
wire  [3:0]              tvc_pal42no;
wire  [7:0]              apal_c8in;
wire  [3:0]              apal_c41in;
wire  [3:0]              apal_c42in;
wire  [7:0]              tvc_R;
wire  [7:0]              tvc_G;
wire  [7:0]              tvc_B;
wire                     tvc_HS;
wire                     tvc_VS;
wire                     tvc_DE;
wire                     tvc_F1;
wire                     tvc_ce;
wire                     kbif_cs;
wire  [31:0]             kbif_odat;
wire                     kbif_doe;
wire                     kbif_int;
wire  [9:0]              mous_xdat;
wire  [9:0]              mous_ydat;
wire  [1:0]              mous_swdat;
wire                     mous_recv;
wire                     mous_clr;
wire                     mous_atclr;
wire                     mous_rclr;
wire                     mous_rrecv;
wire  [5:0]              amous_pdat;
wire                     amous_com;
wire                     udly_cs;
wire                     udly_wait;
wire  [7:0]              udly_odat;
wire                     udly_doe;
wire                     macid_cs;
wire  [15:0]             macid_odat;
wire                     macid_doe;
wire                     idrom_cs;
wire  [7:0]              idrom_odat;
wire                     idrom_doe;
wire  [14:0]             pat_addr;
wire  [2:0]              pat_blen;
wire  [3:0]              pat_bsel;
wire                     pat_rd;
wire                     pat_wr;
wire  [31:0]             pat_rdat;
wire  [31:0]             pat_wdat;
wire                     pat_rval;
wire                     scsi_cs;
wire  [7:0]              scsi_odat;
wire                     scsi_doe;
wire                     scsi_int;
wire                     scsi_drq;
wire                     scsi_dackn;
wire  [15:0]             scsi_drdat;
wire  [15:0]             scsi_dwdat;
wire                     SCSI_SEL;
wire                     SCSI_RST;
wire                     SCSI_ATN;
wire                     SCSI_ACK;
wire                     SCSI_REQ;
wire                     SCSI_IO;
wire                     SCSI_MSG;
wire                     SCSI_CD;
wire                     SCSI_BSY;
wire  [7:0]              SCSI_DAT;
wire  [7:0]              SCSI_INI_DAT;
wire                     SCSI_MST_REQ;
wire                     SCSI_MST_IO;
wire                     SCSI_MST_MSG;
wire                     SCSI_MST_CD;
wire                     SCSI_MST_BSY;
wire  [7:0]              SCSI_MST_DAT;
wire  [63:0]             scsi_cap;
wire  [31:0]             scsi_lba;
wire                     scsi_rdreq;
wire                     scsi_wrreq;
wire                     scsi_syncreq;
wire  [8:0]              scsi_sectaddr;
wire  [7:0]              scsi_rdata;
wire  [7:0]              scsi_Wdata;
wire                     scsi_sbusy;
wire                     scsi_indisk;
wire  [31:0]             scsi_mistlba;
wire  [7:0]              scsi_mistdin;
wire                     scsi_mistbusy;
wire                     pad_cs;
wire  [31:0]             pad_odat;
wire                     pad_doe;
wire  [6:0]              pad_ain;
wire  [6:0]              pad_bin;
wire                     pad_atrg1;
wire                     pad_atrg2;
wire                     pad_btrg1;
wire                     pad_btrg2;
wire                     pad_acom;
wire                     pad_bcom;
wire                     pad_FMmute;
wire                     pad_PCMmute;
wire                     picm_cs;
wire  [7:0]              picm_odat;
wire                     picm_doe;
wire                     picm_int0;
wire                     picm_int1;
wire                     picm_int2;
wire                     picm_int3;
wire                     picm_int4;
wire                     picm_int5;
wire                     picm_int6;
wire                     picm_int7;
wire                     pics_cs;
wire  [7:0]              pics_odat;
wire                     pics_doe;
wire                     pics_int0;
wire                     pics_int1;
wire                     pics_int2;
wire                     pics_int3;
wire                     pics_int4;
wire                     pics_int5;
wire                     pics_int6;
wire                     pics_int7;
wire                     dmac_cs;
wire  [31:0]             dmac_rdat;
wire                     dmac_doe;
wire                     dmac_mbusy;
wire                     dmac_muse;
wire  [31:2]             dmac_maddr;
wire  [3:0]              dmac_mbsel;
wire  [31:0]             dmac_mwdat;
wire                     dmac_mrd;
wire                     dmac_mwr;
wire  [15:0]             dmac_dwdat0;
wire  [15:0]             dmac_dwdat1;
wire  [15:0]             dmac_dwdat2;
wire  [15:0]             dmac_dwdat3;
wire                     dma_tcn;
wire  [7:0]              io400_odat;
wire                     io400_cs;
wire                     io400_doe;
wire  [7:0]              io22_odat;
wire                     io22_cs;
wire                     io22_doe;
wire  [7:0]              io404_odat;
wire                     io404_doe;
wire                     io404_VRAMSELn;
wire  [7:0]              io480_odat;
wire                     io480_doe;
wire                     io480_BROMn;
wire                     io480_DIC;
wire  [7:0]              io484_odat;
wire                     io484_doe;
wire  [3:0]              io484_DICSEL;
wire                     apal_cs;
wire  [7:0]              apal_odat;
wire                     apal_doe;
wire                     dpal_cs;
wire  [7:0]              dpal_odat;
wire                     dpal_doe;
wire                     dpal_wrote;
wire                     rvid_mcs;
wire  [31:0]             rvid_modat;
wire                     rvid_mrval;
wire                     rvid_iocs;
wire                     rvid_iord;
wire                     rvid_iowr;
wire  [7:0]              rvid_ioodat;
wire                     rvid_iodoe;
wire  [3:0]              rvid_wrsel;
wire  [1:0]              rvid_rdsel;
wire  [1:0]              rvid_pgsel;
wire                     vidrmode;
wire                     dpmr_cs;
wire  [7:0]              dpmr_odat;
wire                     dpmr_doe;
wire                     vid_HS;
wire                     vid_VS;
wire                     vid_CS;
wire                     vid_hen0;
wire                     vid_hen1;
wire                     vid_ven0;
wire                     vid_ven1;
wire  [7:0]              vid_pal8no;
wire  [7:0]              vid_pal8red;
wire  [7:0]              vid_pal8grn;
wire  [7:0]              vid_pal8blu;
wire  [3:0]              vid_pal41no;
wire  [3:0]              vid_pal41red;
wire  [3:0]              vid_pal41grn;
wire  [3:0]              vid_pal41blu;
wire  [3:0]              vid_pal42no;
wire  [3:0]              vid_pal42red;
wire  [3:0]              vid_pal42grn;
wire  [3:0]              vid_pal42blu;
wire                     vidc_v1en;
wire                     vidc_v2en;
wire                     vid1en;
wire                     vid2en;
wire  [10:0]             vid1lineaddr;
wire  [10:0]             vid2lineaddr;
wire  [15:0]             vid1linedata;
wire  [15:0]             vid2linedata;
wire  [3:0]              vid1rlinedata;
wire  [3:0]              vid2rlinedata;
wire  [3:0]              vidrpen;
wire  [1:0]              vidrps;
wire                     vidHcomp;
wire                     vidHHcomp;
wire                     vidVcomp;
wire  [RAMAWIDTH-1:0]    vidram_addr;
wire  [8:0]              vidram_blen;
wire                     vidram_rd;
wire                     vidram_rval;
wire  [15:0]             vidram_rdat;
wire  [8:0]              vidram_num;
wire                     vidram_done;
wire                     kcg_mcs;
wire  [31:0]             kcg_mrdat;
wire                     kcg_mrval;
wire                     kcg_mwait;
wire                     kcg_iocs;
wire  [31:0]             kcg_iordat;
wire                     kcg_iodoe;
wire                     kcg_iowait;
wire  [RAMAWIDTH-1:0]    kcg_ramaddr;
wire                     kcg_ramrd;
wire                     kcg_ramwr;
wire  [1:0]              kcg_rambsel;
wire  [15:0]             kcg_ramrdat;
wire  [15:0]             kcg_ramwdat;
wire                     kcg_ramdone;
wire  [15:0]             kcg_code;
wire  [3:0]              kcg_cline;
wire  [3:0]              kcg_sline;
wire                     kcg_lineset;
wire                     kcg2_mcs;
wire  [31:0]             kcg2_mrdat;
wire                     kcg2_mrval;
wire                     kcg2_iocs;
wire  [31:0]             kcg2_iordat;
wire                     kcg2_iodoe;
wire  [RAMAWIDTH-1:0]    kram_addr;
wire                     kram_rd;
wire                     kram_wr;
wire                     kram_done;
wire                     rext_mcs;
wire  [31:0]             rext_mrdat;
wire                     rext_mrval;
wire                     rext_iocs;
wire  [7:0]              rext_iordat;
wire                     rext_iodoe;
wire                     rext_ANKCG;
wire                     rext_BEEPEN;
wire                     iodmy_mcs;
wire                     iodmy_mrval;
wire                     cvw_cs;
wire  [7:0]              cvw_rdat;
wire                     cvw_doe;
wire                     cvw_wrote;
wire                     vsint_cs;
wire                     vsint_int;
wire                     cdif_cs;
wire  [7:0]              cdif_rdat;
wire                     cdif_doe;
wire                     cdcap_cs;
wire                     cdcap_doe;
wire                     cdif_drq;
wire                     cdif_dackn;
wire                     cdif_int;
wire                     cdif_mistbusy;
wire  [3:0]              mnt_i;
wire  [63:0]             size_i;
wire                     cdif_tc;
wire  [15:0]             cdif_cc;
wire                     cdif_ccdone;
wire                     cdif_davail;
wire                     cdif_bdone;
wire                     cdif_secend;
wire  [7:0]              cdif_drdat;
wire                     fdc_cs;
wire  [7:0]              fdc_rdat;
wire                     fdc_doe;
wire                     fdc_drq;
wire                     fdc_dackn;
wire                     fdc_int;
wire                     fdc_mistbusy;
wire  [31:0]             fdc_mistlba;
wire  [7:0]              fdc_mistdin;
wire  [7:0]              fdc_drdat;
wire  [7:0]              fdc_dwdat;
wire                     fdcnt_cs;
wire  [7:0]              fdcnt_rdat;
wire                     fdcnt_doe;
wire                     fdc_head;
wire  [3:0]              fdc_dsel;
wire                     fdc_motor;
wire                     fdc_ready;
wire                     fdc_dskchg;
// Mode of the drive (0x20C bits 6 and 7): the controller needs it to know
// which kind of disk it can read and whether a 2D is searched at half track.
wire                     fdc_hispd;
wire                     fdc_modeb;
wire                     fdc_dtc;
wire                     fdc_irqmsk;
wire                     opn_cs;
wire  [7:0]              opn_rdat;
wire                     opn_doe;
wire                     opn_intn;
wire                     opn_sft;
wire  [15:0]             opn_sndL;
wire  [15:0]             opn_sndR;
wire  [15:0]             s_divpcm;
wire                     sndr_cs;
wire  [31:0]             sndr_rdat;
wire                     sndr_doe;
wire                     pcm_int;
wire                     pcm_on;
wire  [2:0]              pcm_chsel;
wire                     pcm_chon;
wire  [7:0]              pcm_env;
wire  [3:0]              pcm_panL;
wire  [3:0]              pcm_panR;
wire  [15:0]             pcm_fd;
wire  [15:0]             pcm_ls;
wire  [7:0]              pcm_st;
wire  [7:0]              pcm_stld;	// ST reload request per PCM channel
wire  [7:0]              pcm_intmsk;
wire  [7:0]              pcm_intrq;
wire                     pcm_intclr;
wire  [15:0]             pcm_ramaddr;
wire                     pcm_rd;
wire  [7:0]              pcm_ramdata;
wire                     pcm_rdval;
wire                     pcm_rd_req;      // one-ramclk pulse at the rising edge of pcm_rd
wire                     pcm_rdval_pulse; // SNDDONE of sdrc_towns2, one ramclk cycle
wire  [15:0]             pcm_sndL;
wire  [15:0]             pcm_sndR;
wire                     pcm_sft;
wire                     snd_mute;
wire                     snd_audon;
wire  [15:0]             opn_gL;
wire  [15:0]             opn_gR;
wire  [15:0]             pcm_gL;
wire  [15:0]             pcm_gR;
wire  [3:0]              pcm_rambnk;
wire  [15:0]             beep_snd;
wire  [15:0]             cd_sndL;
wire  [15:0]             cd_sndR;
wire                     cd_on;
wire   [8:0]             cdvol_l;
wire   [8:0]             cdvol_r;
wire  [15:0]             cd_gL;
wire  [15:0]             cd_gR;
logic [17:0]             snd_sumL;
logic [17:0]             snd_sumR;
wire                     vid_sprdpage;
wire                     rtc_cs;
wire  [7:0]              rtc_rdat;
wire                     rtc_doe;
wire                     uart_cs;
wire  [7:0]              uart_odat;
wire                     uart_doe;
wire                     uart_intn;
logic                    serint_en = 1'b0;
wire                     msiz_cs;
wire                     msiz_doe;
wire                     vmsk_cs;
wire  [31:0]             vmsk_odat;
wire                     vmsk_doe;
wire  [3:0]              vmsk_msel;
wire  [31:0]             vmsk_mask;
wire                     nmim_cs;
wire  [7:0]              nmim_odat;
wire                     nmim_doe;
wire                     nmim_mask;
wire                     pccs_cs;
wire  [7:0]              pccs_odat;
wire                     pccs_doe;
wire                     spc_cs;
wire  [7:0]              spc_odat;
wire                     spc_doe;
// Memory wait registers and FAST mode (Tsugaru townsio.cpp:141-165, 245-272).
// The waits do not slow anything down here; what matters is what the software
// reads back, and the lamp of 0x5EC is on when there is no RAM wait and the
// VRAM wait is below 3 (FASTModeLamp, towns.cpp:1351-1354).
logic [7:0]              mainram_wait, vram_wait;
wire                     wait_cs, wait_doe;
wire  [7:0]              wait_odat;
wire  [7:0]              fast_odat;
wire                     scsiw_doe;
// MX registers 0x470-0x473 (crtc.cpp:877-886, 1072-1078, 1504-1518)
logic [15:0]             mx_latch;
wire                     mxreg_cs, mxreg_doe;
wire                     nmix_doe;
wire  [7:0]              nmix_odat;
wire  [7:0]              mxreg_odat;
wire                     spr_acs;
wire                     spr_dcs;
wire  [7:0]              spr_odat;
wire                     spr_doe;
wire                     spr_spen;
wire  [9:0]              spr_spcount;
wire  [7:0]              spr_hofs0;
wire  [7:0]              spr_vofs0;
wire                     spr_hofs1;
wire                     spr_vofs1;
wire  [7:0]              spr_disppage;
wire                     spr_busy;
wire  [9:0]              spe_index;
wire  [14:0]             spe_paddr;
wire  [RAMAWIDTH-1:0]    spe_sub_addr;
wire  [15:0]             spe_sub_wdat;
wire  [1:0]              spe_sub_bsel;
wire  [8:0]              spe_sub_blen;
wire                     spe_sub_wr;
wire                     spe_sub_done;
wire  [8:0]              spe_sub_bnum;
wire                     spe_busy;
wire                     spe_rpage;
wire                     spe_dpage;
wire  [8:0]              spe_hofs;
wire  [8:0]              spe_vofs;
wire  [15:0]             pat_iposX;
wire  [15:0]             pat_iposY;
wire  [15:0]             pat_iattr;
wire  [15:0]             pat_ictable;
wire  [31:0]             pat_pdat;
wire                     rstc_cs;
wire  [7:0]              rstc_odat;
wire                     rstc_doe;
wire                     rstc_rst;
wire                     rstc_wrprot;   // 0x20 bit 7: NMI vector write protect
wire                     pcmcr_cs;
wire  [15:0]             pcmcr_odat;
wire                     pcmcr_doe;
wire                     freq_cs;
wire  [7:0]              freq_odat;
wire                     freq_doe;
wire  [6:0]              freq_bin;
wire                     cm3_cs;
wire  [7:0]              cm3_odat;
wire                     cm3_doe;
wire                     vsnc_cs;
wire  [7:0]              vsnc_odat;
wire                     vsnc_doe;
wire                     vlayw_cs;
wire                     vlayr_cs;
wire  [7:0]              vlayr_odat;
wire                     vlayr_doe;
wire  [3:0]              vlayval;
wire                     prn_cs;
wire  [7:0]              prn_odat;
wire                     prn_doe;
wire                     prn_int;
wire                     prn_drq;
wire                     prn_dack;
wire                     prn_tc;
wire                     usc_cs;
wire  [15:0]             usc_odat;
wire                     usc_doe;
wire                     pad6comA;
wire                     pad6comB;
wire  [5:0]              pad6_A;
wire  [5:0]              pad6_B;
wire                     MiST_BUSY;
logic                    wrwait;      // was a variable of the loader process
logic                    lwait;
logic [6:0]              delay;       // was a variable of the CPU reset process
logic                    lrstcrst;

//----------------------------------------------------------------------------
// RESET RELEASE, SYNCHRONISED PER DOMAIN: asynchronous and immediate
// assertion, release taken again by two flip-flops in the destination
// domain.
//----------------------------------------------------------------------------
assign ramrstn_raw  = plllock;
assign deprstn      = plllock & sdr_initdone & clr_done;
assign clr_rstn_raw = plllock & sdr_initdone;
// The ROM loader does not depend on the system reset: it starts with deprstn
// (PLL locked, SDRAM initialised and cleared), so the reset of the OSD or of
// a mount holds the CPU but not the path that writes the memory.
assign ldr_rstn_raw = deprstn;
// The VRAM is cleared again at every reset of the core (OSD Reset, CD mount):
// the CRTC restarts with its reset registers and showed the old picture of
// the VRAM, read with them, broken until the BIOS drew again. Only the VRAM
// (vclr below): the system ROM of boot.rom is in the SDRAM too and is not
// loaded again. The clear runs when the reset is released, after the
// power-up one (clr_done), and the system stays in reset until it is done.
assign vclr_rstn_raw = clr_done & rstn;
assign sysrstn_raw  = deprstn & rstn & ldr_done & vclr_done;

/* verilator lint_off SYNCASYNCNET */
always @(posedge ramclk or negedge ramrstn_raw) begin
	if(!ramrstn_raw) ramrstn_sr <= 2'b00;
	else             ramrstn_sr <= {ramrstn_sr[0], 1'b1};
end
assign ramrstn = ramrstn_sr[1];

always @(posedge ramclk or negedge clr_rstn_raw) begin
	if(!clr_rstn_raw) clr_rstn_sr <= 2'b00;
	else              clr_rstn_sr <= {clr_rstn_sr[0], 1'b1};
end
assign clr_rstn = clr_rstn_sr[1];

always @(posedge ramclk or negedge vclr_rstn_raw) begin
	if(!vclr_rstn_raw) vclr_rstn_sr <= 2'b00;
	else               vclr_rstn_sr <= {vclr_rstn_sr[0], 1'b1};
end
assign vclr_rstn = vclr_rstn_sr[1];

always @(posedge sysclk or negedge ldr_rstn_raw) begin
	if(!ldr_rstn_raw) ldr_rstn_sr <= 2'b00;
	else              ldr_rstn_sr <= {ldr_rstn_sr[0], 1'b1};
end
assign ldr_rstn = ldr_rstn_sr[1];

always @(posedge sysclk or negedge sysrstn_raw) begin
	if(!sysrstn_raw) sysrstn_sr <= 2'b00;
	else             sysrstn_sr <= {sysrstn_sr[0], 1'b1};
end
assign sysrstn = sysrstn_sr[1];
/* verilator lint_on SYNCASYNCNET */

sdrc_towns2 #(.ADRWIDTH(RAMAWIDTH), .COLSIZE(9), .CLKKHZ(SCFREQ), .REFTIME(8192), .REFCYC(64000), .MAP(1)) MEM (
	.PMEMCKE(pMemCke),
	.PMEMCS_N(pMemCs_n),
	.PMEMRAS_N(pMemRas_n),
	.PMEMCAS_N(pMemCas_n),
	.PMEMWE_N(pMemWe_n),
	.PMEMUDQ(pMemUdq),
	.PMEMLDQ(pMemLdq),
	.PMEMBA1(pMemBa1),
	.PMEMBA0(pMemBa0),
	.PMEMADR(pMemAdr),
	.PMEMDAT(pMemDat),
	.CPUADR(sdr_comaddr),
	.CPUWDAT(sdr_comwrdata),
	.CPUWR(sdr_comwr),
	.CPUBLEN(sdr_cpublen),
	.CPUBSEL(sdr_combsel),
	.CPUBNUM(sdr_cpubnum),
	.CPUDONE(sdr_cpudone),
	.SUBADR(spe_sub_addr),
	.SUBWDAT(spe_sub_wdat),
	.SUBWR(spe_sub_wr),
	.SUBBLEN(spe_sub_blen),
	.SUBBSEL(spe_sub_bsel),
	.SUBBNUM(spe_sub_bnum),
	.SUBDONE(spe_sub_done),
	.KCGADR(kcg_ramaddr),
	.KCGRD(kram_rd),
	.KCGWR(kram_wr),
	.KCGBSEL(kcg_rambsel),
	.KCGRDAT(kcg_ramrdat),
	.KCGWDAT(kcg_ramwdat),
	.KCGRVAL(),
	.KCGDONE(kram_done),
	.VIDADR(vidram_addr),
	.VIDDAT(vidram_rdat),
	.VIDRD(vidram_rd),
	.VIDBLEN(vidram_blen),
	.VIDRVAL(vidram_rval),
	.VIDBNUM(vidram_num),
	.VIDDONE(vidram_done),
	.SNDADR(sdr_pcmaddr),
	.SNDRD(pcm_rd_req),
	.SNDRDAT(sdr_pcmrdata),
	.SNDDONE(pcm_rdval_pulse),
	.mem_inidone(sdr_initdone),
	.bus_addr(ram_addr),
	.bus_rd(ram_rd),
	.bus_wr(ram_wr),
	.bus_rvrd(ram_rvrd),
	.bus_rvwr(ram_rvwr),
	.bus_rvrsel(ram_rvrsel),
	.bus_rvwsel(ram_rvwsel),
	.bus_blen(ram_blen),
	.bus_byteen(ram_byteen),
	.bus_rdat(ram_rdat),
	.bus_wdat(ram_wdat),
	.bus_rdval(ram_rdval),
	.bus_wait(ram_wait),
	.clk(ramclk),
	.rstn(ramrstn)
);
memclr #(.ADDRWIDTH(RAMAWIDTH), .COLSIZE(9)) clr (
	.ADDR(clr_addr),
	.WR(clr_wr),
	.WRDONE(sdr_cpudone),
	.DONE(clr_done),
	.clk(ramclk),
	.rstn(clr_rstn)
);

// The VRAM only, word addresses 0100000-013FFFF (VRAM0 to VRAMEND of
// videocont / mem_addr_pkg_MiSTer): 512 pages of 512 words.
localparam [27:0] VCLR_FIRST = 28'h0100000;
localparam [27:0] VCLR_LAST  = 28'h0140000;
memclr #(.ADDRWIDTH(RAMAWIDTH), .COLSIZE(9),
         .FIRST(VCLR_FIRST[RAMAWIDTH-1:0]), .LAST(VCLR_LAST[RAMAWIDTH-1:0])) vclr (
	.ADDR(vclr_addr),
	.WR(vclr_wr),
	.WRDONE(sdr_cpudone),
	.DONE(vclr_done),
	.clk(ramclk),
	.rstn(vclr_rstn)
);

// until the SDRAM is cleared memclr writes it; after a reset of the core
// vclr writes the VRAM again (the port is theirs only: see below)
assign sdr_comaddr   = !clr_done ? clr_addr : !vclr_done ? vclr_addr : sdr_cpuaddr;
assign sdr_comwrdata = (!clr_done || !vclr_done) ? 16'h0000 : sdr_cpuwrdata;
assign sdr_comwr     = !clr_done ? clr_wr   : !vclr_done ? vclr_wr   : sdr_cpuwr;
assign sdr_combsel   = (!clr_done || !vclr_done) ? 2'b11    : sdr_cpubsel;
assign sdr_comblen   = (!clr_done || !vclr_done) ? 9'd0     : sdr_cpublen;

// the bus side (memcont_sdrc) is inside sdrc_towns2, on a port of sdrc: the
// CPU job port is memclr's only
assign sdr_cpuaddr   = '0;
assign sdr_cpuwrdata = 16'h0000;
assign sdr_cpuwr     = 1'b0;
assign sdr_cpublen   = 9'd0;
assign sdr_cpubsel   = 2'b00;

// while the ROM loads, the memory is written by the loader
assign ram_addr   = ldr_aen ? {RAM_ROMSTART[RAMAWIDTH-2:19], ldr_addr} : ram_cpuaddr;
assign ram_rd     = ldr_aen ? 1'b0    : ram_cpurd;
assign ram_wr     = ldr_aen ? ldr_wr  : ram_cpuwr;
assign ram_blen   = ldr_aen ? 3'b001  : ram_cpublen;
assign ram_byteen = ldr_aen ? 4'b1111 : ram_cpubyteen;
assign ram_wdat   = ldr_aen ? ldr_wdat : ram_cpuwdata;

assign cpu_a20en = 1'b1;
// Waits on the I/O bus. kcg_iowait was missing: the I/O read of 0xFF96/0xFF97
// (row not in cache) started from the SDRAM but the CPU did not wait for it
// and took the previous pattern. rkanjcg raises iowait only for its own I/O
// reads, so it does not hold the accesses to the other peripherals (see
// rkanjcg.sv).
assign io_wait = udly_wait | cmos_iwait | kcg_iowait;

// CPU: the z486 (rtl/cpu/z486/z486.qip), through z486_towns, the wrapper that
// puts it on the buses of the core.
z486_towns #(.ENTRY_HEX("rm486ucode_entry.hex"), .GROUP_HEX("rm486ucode_group_entry.hex"), .UCODE_HEX("rm486ucode.hex"), .UCODE_MIF("rtl/cpu/z486/rm486ucode.mif"), .UCODE_ONBOARD(1'b1)) cpu (   // the clean-room microcode rm486ucode 1.0 (github.com/rmonic79/rm486ucode) in the bitstream; a boot1.rom on the SD replaces it
	.cpu_speed_sel(cpu_speed),
	.ucode_dl(UCODE_DL),
	.ucode_wr(UCODE_WR),
	.ucode_din(UCODE_DAT),
	.clk(sysclk),
	.rst_n(cpurstn),
	.interrupt_do(cpu_intdo),
	.interrupt_vector(cpu_ivect),
	.interrupt_done(cpu_intdone),
	// Every DMA write to memory drops that line from the instruction cache,
	// which is on for RAM and system ROM (l1_icache.sv).
	.snoop_do(dmac_mwr & dmac_muse),
	.snoop_address({dmac_maddr[31:2], 2'b00}),
	.avm_address(cpu_memaddr),
	.avm_writedata(cpu_memwdata),
	.avm_byteenable(cpu_membyteen),
	.avm_burstcount(cpu_memblen),
	.avm_write(cpu_memwr),
	.avm_read(cpu_memrd),
	.avm_waitrequest(cpu_memwait),
	.avm_readdatavalid(cpu_memrval),
	.avm_readdata(cpu_memrdata),
	.avalon_io_address(cpu_ioaddr),
	.avalon_io_byteenable(cpu_iobyteen),
	.avalon_io_read(cpu_iord),
	.avalon_io_readdatavalid(cpu_iorval),
	.avalon_io_readdata(io_dbus),
	.avalon_io_write(cpu_iowr),
	.avalon_io_writedata(cpu_iowdata),
	.avalon_io_waitrequest(cpu_iowait)
);
busbusy muse (
	.rdreq(cpu_memrd),
	.wrreq(cpu_memwr),
	.rdval(cpu_memrval),
	.ramwait(mem_wait),
	.busy(dmac_mbusy),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign dmac_cs = (io_dwaddr[15:4] == 12'h00A);

dma71071 dma (
	.cs(dmac_cs),
	.addr(io_dwaddr[3:2]),
	.bsel(io_byteen),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(dmac_rdat),
	.wdat(io_dbus),
	.doe(dmac_doe),
	.mbusyin(dmac_mbusy),
	.museout(dmac_muse),
	.maddr(dmac_maddr),
	.mbsel(dmac_mbsel),
	.mrd(dmac_mrd),
	.mwr(dmac_mwr),
	.mwait(mem_wait),
	.mrval(mem_rdval),
	.mrdat(cpu_memrdata),
	.mwdat(dmac_mwdat),
	.drq0(fdc_drq),
	.dack0(fdc_dackn),
	.drdat0({8'h00, fdc_drdat}),
	.dwdat0(dmac_dwdat0),
	.tc0(fdc_dtc),
	.drq1(scsi_drq),
	.dack1(scsi_dackn),
	.drdat1(scsi_drdat),
	.dwdat1(dmac_dwdat1),
	.tc1(),
	.drq2(prn_drq),
	.dack2(prn_dack),
	.drdat2('0),
	.dwdat2(dmac_dwdat2),
	.tc2(prn_tc),
	.drq3(cdif_drq),
	.dack3(cdif_dackn),
	.tc3(cdif_tc),
	.cc3(cdif_cc),
	.ccdone3(cdif_ccdone),
	.avail3(cdif_davail),
	.bdone3(cdif_bdone),
	.cdsecend(cdif_secend),
	.drdat3({8'h00, cdif_drdat}),
	.dwdat3(dmac_dwdat3),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign fdc_dwdat  = dmac_dwdat0[7:0];
assign scsi_dwdat = dmac_dwdat1;

//----------------------------------------------------------------------------
// I/O DATA BUS ON READ: priority in the order of the original. Every
// peripheral puts its byte in the lane of its own address (or in all of them).
//----------------------------------------------------------------------------
assign io_dbus =
	io_wr                   ? odat_cpu :
	picm_doe                ? {8'h00, picm_odat, 8'h00, picm_odat} :
	pics_doe                ? {8'h00, pics_odat, 8'h00, pics_odat} :
	vidcr_doe               ? {vidcr_odat, vidcr_odat, vidcr_odat, vidcr_odat} :
	dmac_doe                ? dmac_rdat :
	ptc0_doe                ? {8'h00, ptc0_odat, 8'h00, ptc0_odat} :
	ptc1_doe                ? {8'h00, ptc1_odat, 8'h00, ptc1_odat} :
	it2_doe                 ? it2_rdat :
	io22_doe                ? {8'h00, io22_odat, 16'h0000} :
	cmos_idoe               ? cmos_irdat :
	kbif_doe                ? kbif_odat :
	crtcr_doe               ? crtcr_odat :
	macid_doe               ? {16'h0000, macid_odat} :
	idrom_doe               ? {8'h00, idrom_odat, 16'h0000} :
	scsi_doe                ? {8'h00, scsi_odat, 8'h00, scsi_odat} :
	pad_doe                 ? pad_odat :
	tint_doe                ? {24'h000000, tint_odat} :
	io400_doe               ? {24'h000000, io400_odat} :
	io404_doe               ? {24'h000000, io404_odat} :
	io480_doe               ? {24'h000000, io480_odat} :
	io484_doe               ? {24'h000000, io484_odat} :
	rvid_iodoe              ? {rvid_ioodat, rvid_ioodat, rvid_ioodat, rvid_ioodat} :
	rext_iodoe              ? {rext_iordat, rext_iordat, rext_iordat, rext_iordat} :
	apal_doe                ? {8'h00, apal_odat, 8'h00, apal_odat} :
	dpal_doe                ? {dpal_odat, dpal_odat, dpal_odat, dpal_odat} :
	dpmr_doe                ? {24'h000000, dpmr_odat} :
	msiz_doe                ? {27'h0000000, ram_mb} :
	cdif_doe                ? {cdif_rdat, cdif_rdat, cdif_rdat, cdif_rdat} :
	cdcap_doe               ? 32'h0F0F0F0F :
	fdc_doe                 ? {8'h00, fdc_rdat, 8'h00, fdc_rdat} :
	fdcnt_doe               ? {8'h00, fdcnt_rdat, 8'h00, fdcnt_rdat} :
	rtc_doe                 ? {24'h000000, rtc_rdat} :
	opn_doe                 ? {8'h00, opn_rdat, 8'h00, opn_rdat} :
	cvw_doe                 ? {24'h000000, cvw_rdat} :
	vmsk_doe                ? vmsk_odat :
	uart_doe                ? {8'h00, uart_odat, 8'h00, uart_odat} :
	nmim_doe                ? {24'h000000, nmim_odat} :
	pccs_doe                ? {8'h00, pccs_odat, 16'h0000} :
	rstc_doe                ? {24'h000000, rstc_odat} :
	spc_doe                 ? {16'h0000, freq_odat, fast_odat} :
	wait_doe                ? {wait_odat, wait_odat, wait_odat, wait_odat} :
	scsiw_doe               ? 32'h7F7F7F7F :
	mxreg_doe               ? {mxreg_odat, mxreg_odat, mxreg_odat, mxreg_odat} :
	nmix_doe                ? {nmix_odat, nmix_odat, nmix_odat, nmix_odat} :
	freq_doe                ? {16'h0000, freq_odat, spc_odat} :
	spr_doe                 ? {8'h00, spr_odat, spr_odat, spr_odat} :
	pcmcr_doe               ? {16'h0000, pcmcr_odat} :
	udly_doe                ? {24'h000000, udly_odat} :
	(cm3_doe | usc_doe)     ? {usc_odat, 8'hFF, cm3_odat} :
	(vsnc_doe | vlayr_doe)  ? {8'h00, vlayr_odat, 8'h00, vsnc_odat} :
	sndr_doe                ? sndr_rdat :
	kcg_iodoe               ? kcg_iordat :
	kcg2_iodoe              ? kcg2_iordat :
	prn_doe                 ? {8'h00, prn_odat, 8'h00, prn_odat} :
	                          32'hFFFFFFFF;

// memory: the DMA takes precedence over the CPU when it has the bus
assign mmap_memaddr   = dmac_muse ? dmac_maddr[31:2] : cpu_memaddr[31:2];
assign mmap_memblen   = dmac_muse ? 3'b001           : cpu_memblen;
assign mmap_membyteen = dmac_muse ? dmac_mbsel       : cpu_membyteen;
assign mmap_memrd     = dmac_muse ? dmac_mrd         : cpu_memrd;
assign mmap_memwr     = dmac_muse ? dmac_mwr         : cpu_memwr;
assign mmap_memwdata  = dmac_muse ? dmac_mwdat       : cpu_memwdata;

// MAIN RAM SIZE, in MB, as Tsugaru's -MEMSIZE: port 0x5E8 answers it
// (physmem.cpp:239-240) and the RAM above 1 MB ends there, nothing beyond
// (towns.cpp:1356-1373). ram_sel is taken by the top while the core is held
// in reset, so the size holds until the next reset, as the reference fixes it
// for the session. 28 MB (the size the core always had) is the default;
// Indy 4 (CD) stops at its first spoken line with it and plays with 4 MB, on
// Tsugaru as on the core.
// The sizes of the MX (MAME fmtowns.cpp, townsmx) up to 28 MB; the OSD
// gives 0..10, anything above is the smallest.
reg [4:0] ram_mb;
always @* begin
	case(ram_sel)
		4'd0:    ram_mb = 5'd28;
		4'd1:    ram_mb = 5'd24;
		4'd2:    ram_mb = 5'd22;
		4'd3:    ram_mb = 5'd20;
		4'd4:    ram_mb = 5'd16;
		4'd5:    ram_mb = 5'd14;
		4'd6:    ram_mb = 5'd12;
		4'd7:    ram_mb = 5'd10;
		4'd8:    ram_mb = 5'd8;
		4'd9:    ram_mb = 5'd6;
		default: ram_mb = 5'd4;
	endcase
end

memorymap #(.ADDRWIDTH(RAMAWIDTH-1)) mmap (
	.ram_mb(ram_mb),
	.cpuaddr(mmap_memaddr),
	.cpublen(mmap_memblen),
	.cpubyteen(mmap_membyteen),
	.cpurd(mmap_memrd),
	.cpuwr(mmap_memwr),
	.cpuwdat(mmap_memwdata),
	.cpurdat(cpu_memrdata),
	.cpurval(mem_rdval),
	.cpuwait(mem_wait),
	.a20en(cpu_a20en),
	.nmiwp(rstc_wrprot),
	.rbooten(~io480_BROMn),
	.rviden(~io404_VRAMSELn),
	.rdicen(io480_DIC),
	.rdicsel(io484_DICSEL),
	.wpagesel(rvid_pgsel[1]),
	.wplanesel(rvid_wrsel),
	.rpagesel(rvid_pgsel[1]),
	.rplanesel(rvid_rdsel),
	.ankcgsel(rext_ANKCG),
	.vrammsel(vmsk_msel),
	.vrammsk(vmsk_mask),
	.pcmbank(pcm_rambnk),
	.sdraddr(ram_cpuaddr),
	.sdrblen(ram_cpublen),
	.sdrbyteen(ram_cpubyteen),
	.sdrrd(ram_cpurd),
	.sdrwr(ram_cpuwr),
	.sdrrvrd(ram_rvrd),
	.sdrrvwr(ram_rvwr),
	.sdrrvrsel(ram_rvrsel),
	.sdrrvwsel(ram_rvwsel),
	.sdrrdat(ram_rdat),
	.sdrwdat(ram_cpuwdata),
	.sdrrval(ram_rdval),
	.sdrwait(ram_wait),
	.spraddr(pat_addr),
	.sprblen(pat_blen),
	.sprbyteen(pat_bsel),
	.sprrd(pat_rd),
	.sprwr(pat_wr),
	.sprrdat(pat_rdat),
	.sprwdat(pat_wdat),
	.sprrval(pat_rval),
	.sprwait(1'b0),
	.cmosaddr(cmos_maddr),
	.cmosblen(),
	.cmosbyteen(cmos_mbsel),
	.cmosrd(cmos_mrd),
	.cmoswr(cmos_mwr),
	.cmosrdat(cmos_mrdat),
	.cmoswdat(cmos_mwdat),
	.cmosrval(cmos_mrval),
	.cmoswait(cmos_mwait),
	.iocvraddr(iocvr_addr),
	.iocvrblen(),
	.iocvrbyteen(iocvr_byteen),
	.iocvrrd(iocvr_rd),
	.iocvrwr(iocvr_wr),
	.iocvrrdat(iocvr_rdat),
	.iocvrwdat(iocvr_wdat),
	.iocvrrval(iocvr_rval),
	.iocvrwait(iocvr_wait),
	.cvwrote(cvw_wrote),
	.vidPmode(vidcr_pmode),
	.vidrmode(vidrmode),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign cpu_memwait = dmac_muse | mem_wait;
assign cpu_memrval = !dmac_muse ? mem_rdval : 1'b0;

// memory-mapped registers from 0xCFF80
assign iocvr_rdat = rvid_mrval ? rvid_modat :
                    kcg_mrval  ? kcg_mrdat  :
                    kcg2_mrval ? kcg2_mrdat :
                    rext_mrval ? rext_mrdat :
                    // 0xCFFA0, logical operation register: ESTART (bit 7) is
                    // always 0 (Databook table I-3-51). It read FFh here, i.e.
                    // "operation running".
                    (iocvr_addr == 5'b01000) ? 32'hFFFFFF00 : 32'hFFFFFFFF;
assign iocvr_rval = rvid_mrval | kcg_mrval | kcg2_mrval | rext_mrval | iodmy_mrval;
assign iocvr_wait = kcg_mwait;

assign ldr_en = (INI_INDEX == 16'h0000);

inicopy #(.AWIDTH(21)) loader (
	.ini_en(ldr_en),
	.ini_addr(INI_ADDR),
	.ini_oe(INI_OE),
	.ini_wdat(INI_WDAT),
	.ini_wr(INI_WR),
	.ini_ack(INI_ACK),
	.ini_done(INI_DONE),
	.wraddr(ldr_addr),
	.wdat(ldr_wdat),
	.aen(ldr_aen),
	.wr(ldr_wr),
	.ack(ldr_ack),
	.done(ldr_done),
	.clk(sysclk),
	.rstn(ldr_rstn)
);

always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn)
		INI_ULREQ <= 1'b0;
	else if(cmosstore)
		INI_ULREQ <= 1'b1;
	else if(INI_UL)
		INI_ULREQ <= 1'b0;
end

// ack to the loader when the write to the SDRAM is done
always @(posedge sysclk or negedge ldr_rstn) begin
	if(!ldr_rstn) begin
		ldr_ack <= 1'b0;
		wrwait  <= 1'b0;
		lwait   <= 1'b0;
	end
	else begin
		ldr_ack <= 1'b0;
		if(ldr_wr)
			wrwait <= 1'b1;
		else if(wrwait && lwait && !ram_wait) begin
			ldr_ack <= 1'b1;
			wrwait  <= 1'b0;
		end
		lwait <= ram_wait;
	end
end

iocont ioc (
	.cpuaddr(cpu_ioaddr[15:2]),
	.cpurd(cpu_iord),
	.cpuwr(cpu_iowr),
	.cpubyteen(cpu_iobyteen),
	.cpuwdat(cpu_iowdata),
	.dwaddr(io_dwaddr),
	.swaddr(io_swaddr),
	.baddr(io_baddr),
	.iobyteen(io_byteen),
	.iord(io_rd),
	.iowr(io_wr),
	.iowdat(odat_cpu),
	.ioswdat(io_swdat),
	.iobwdat(io_bwdat),
	.iowait(io_wait),
	.rdval(cpu_iorval),
	.waitreq(cpu_iowait),
	.clk(sysclk),
	.rstn(cpurstn)
);

// CPU reset: a pulse on the rising edge of rstc_rst (bit 0 of 0x20 or of
// 0x22, resetcont), after 98 cycles, two cycles long.
// 0x20 is as the reference: Tsugaru restarts only the CPU (townsio.cpp:43-47
// and RunScheduledTask, 347-350). 0x22 is NOT: Tsugaru calls Reset()
// (townsio.cpp:30-34), which resets the CPU and all the devices
// (towns.cpp:1202-1216); MAME implements neither. Here 0x22 restarts only the
// CPU. Noted and not changed: no software found writes 0x22 (ROM sys/dos/dic/
// f20, TownsOS 1.1 and 2.1 disks, MS-DOS 3.1 and 6.2), while the software
// reset of the operating systems goes all through 0x20.
always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn) begin
		cpurstn  <= 1'b0;
		delay    <= 7'd0;
		lrstcrst <= 1'b0;
	end
	else begin
		cpurstn <= 1'b1;
		// Tsugaru resets the CPU 1 ns after the OUT (townsio.cpp:43-47,
		// ScheduleDeviceCallBack(townsTime+1)) and the Databook asks for the
		// reset right after it, followed by HLT (table I-3-35). Here it came
		// 100 clocks (4 us) later: long enough for the halted CPU to take an
		// interrupt and start its handler, which the reset then cut before the
		// EOI, leaving that level in service after the resume. Now the reset
		// comes as soon as the bus is idle (delay 3, see below).
		if(rstc_rst && !lrstcrst && delay == 7'd0)
			delay <= 7'd3;
		else if(delay == 7'd3) begin
			// Tsugaru resets the CPU between two instructions (townsio.cpp:
			// 347-350, CPU().Reset()): nothing is in flight on its bus. Here
			// memcont_sdrc and the SDRAM are not reset with the CPU, so a read
			// still in flight was answered AFTER the reset: memcont_sdrc, busy in
			// BST_RWAIT, ignored the new code fetch at FFFFFFF0 and handed the
			// reset CPU the words of the old address, which it executed as the
			// first BIOS instructions. The reset now falls only in a cycle where
			// the CPU has no memory transaction open (busbusy idle): in that
			// cycle memcont_sdrc is idle too, and whatever the CPU starts on the
			// next edge is cleared by its asynchronous reset.
			if(!dmac_mbusy) begin
				delay   <= 7'd2;
				cpurstn <= 1'b0;
			end
		end
		else if(delay == 7'd2) begin
			delay   <= 7'd1;
			cpurstn <= 1'b0;
		end
		else if(delay != 7'd0)
			delay <= delay - 7'd1;
		lrstcrst <= rstc_rst;
	end
end

assign msiz_cs  = (io_baddr == 16'h05E8);
assign msiz_doe = msiz_cs ? io_rd : 1'b0;

assign picm_cs = (io_dwaddr == 16'h0000);
assign pics_cs = (io_dwaddr == 16'h0010);

// The two i8259A as one device, as TownsPIC of Tsugaru: the chip that fires
// and the vector are chosen looking at both, so the cascade does not go
// through IR7 of the primary (in the reference nothing ever sets that bit).
// See townspic.sv.
townspic pic (
	.cs_m(picm_cs),
	.cs_s(pics_cs),
	.addr(io_baddr[1]),
	.din(io_swdat[7:0]),
	.rd(io_rd),
	.wr(io_wr),
	.dout_m(picm_odat),
	.doe_m(picm_doe),
	.dout_s(pics_odat),
	.doe_s(pics_doe),
	.ir({pics_int7, pics_int6, pics_int5, pics_int4,
	     pics_int3, pics_int2, pics_int1, pics_int0,
	     picm_int7, picm_int6, picm_int5, picm_int4,
	     picm_int3, picm_int2, picm_int1, picm_int0}),
	.int_o(cpu_intdo),
	.ivect(cpu_ivect),
	.inta(cpu_intdone),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign picm_int0 = tint_int | fint[0];
assign picm_int1 = kbif_int | fint[1];
assign picm_int2 = (~uart_intn & serint_en) | fint[2];
assign picm_int3 = fint[3];
assign picm_int4 = fint[4];
assign picm_int5 = fint[5];
assign picm_int6 = (fdc_int & fdc_irqmsk) | fint[6];
assign picm_int7 = fint[7];

assign pics_int0 = scsi_int | fint[8];
assign pics_int1 = cdif_int | fint[9];
assign pics_int2 = fint[10];
assign pics_int3 = vsint_int | fint[11];
assign pics_int4 = fint[12];
assign pics_int5 = ~opn_intn | pcm_int | fint[13];
assign pics_int6 = fint[14];
assign pics_int7 = fint[15];

assign cmos_iaddr = io_dwaddr[11:2];
assign cmos_ics   = (io_dwaddr[15:12] == 4'h3);

cmosram cmosr (
	.mcs(1'b1),
	.maddr(cmos_maddr),
	.mbsel(cmos_mbsel),
	.mrd(cmos_mrd),
	.mwr(cmos_mwr),
	.mrdat(cmos_mrdat),
	.mwdat(cmos_mwdat),
	.mrval(cmos_mrval),
	.mwait(cmos_mwait),
	.iocs(cmos_ics),
	.ioaddr(cmos_iaddr),
	.iobsel(io_byteen),
	.iord(io_rd),
	.iowr(io_wr),
	.iordat(cmos_irdat),
	.iodoe(cmos_idoe),
	.iowdat(io_dbus),
	.iowait(cmos_iwait),
	.fast_on(cmos_fastmode),
	.memquick(cmos_memquick),
	// the SCSI hard disk is registered as drive D: while it is mounted
	.hdd_on(scsi_indisk),
	.ul(INI_UL),
	.uladdr(INI_ADDR[11:0]),
	.uldat(INI_RDAT),
	.dlwr(SRAM_WR),
	.dladdr(SRAM_ADDR),
	.dldat(SRAM_DAT),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign tint_cs  = (io_baddr == 16'h0060);

timerint tint (
	.cs(tint_cs),
	.rd(io_rd),
	.wr(io_wr),
	.rddat(tint_odat),
	.wrdat(io_dbus[7:0]),
	.doe(tint_doe),
	.\int (tint_int),
	.snden(tint_snden),
	.tout0(ptc0_cout[0]),
	.tout1(ptc0_cout[1]),
	.rdt1(tint_rdt1),
	.wrt1(tint_wrt1),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign ptc0_cs   = (io_baddr[15:4] == 12'h004);
assign tint_rdt1 = (io_baddr == 16'h0042) & io_rd;
assign tint_wrt1 = (io_baddr == 16'h0042) & io_wr;
assign ptc1_cs   = (io_baddr[15:4] == 12'h005);

// PCM sample divider, integer: 3200 cycles at 66.667 MHz
assign s_divpcm = 16'(div_pcm);

// THE FRACTIONAL TICKS (see the note on the dividers above): 1,2288 MHz for
// channel 4 of PTC1 and, one pulse out of four of it, 307,2 kHz for the 8253;
// 1 MHz for the interval timer 0x68 and the free-running counter 0x26.
fracdiv #(.CLK_NUM(SYSCLK_NUM), .CLK_DEN(SYSCLK_DEN), .FOUT(1_228_800)) sft1229 (
	.sft(sft_1229k),
	.clk(sysclk),
	.rstn(sysrstn)
);
reg [1:0] div307;
always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn) begin
		div307   <= 2'd0;
		sft_307k <= 1'b0;
	end
	else begin
		if(sft_1229k) div307 <= div307 + 2'd1;
		sft_307k <= sft_1229k & (div307 == 2'd3);
	end
end
fracdiv #(.CLK_NUM(SYSCLK_NUM), .CLK_DEN(SYSCLK_DEN), .FOUT(1_000_000)) sft1us (
	.sft(it2_sft),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign ptc0_cin = {sft_307k, sft_307k, sft_307k};
assign ptc1_cin = {sft_307k, sft_1229k, sft_307k};

PTC8253 ptc0 (
	.CS(ptc0_cs),
	.ADDR(io_baddr[2:1]),
	.RD(io_rd),
	.WR(io_wr),
	.RDAT(ptc0_odat),
	.WDAT(io_swdat[7:0]),
	.DOE(ptc0_doe),
	.CNTIN(ptc0_cin),
	.TRIG('1),
	.CNTOUT(ptc0_cout),
	.clk(sysclk),
	.rstn(sysrstn)
);
PTC8253 ptc1 (
	.CS(ptc1_cs),
	.ADDR(io_baddr[2:1]),
	.RD(io_rd),
	.WR(io_wr),
	.RDAT(ptc1_odat),
	.WDAT(io_swdat[7:0]),
	.DOE(ptc1_doe),
	.CNTIN(ptc1_cin),
	.TRIG('1),
	.CNTOUT(ptc1_cout),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign udly_cs   = (io_baddr == 16'h006C);
assign udly_odat = 8'h00;
assign udly_doe  = udly_cs & io_rd;

lenwait #(.len(SCFREQ/1000)) udly (
	.cs(udly_cs),
	.rd(io_rd),
	.wr(io_wr),
	.wreq(udly_wait),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign it2_cs = (io_dwaddr == 16'h0068);

inttim2 it2 (
	.cs(it2_cs),
	.rd(io_rd),
	.wr(io_wr),
	.bsel(io_byteen),
	.rdat(it2_rdat),
	.wdat(io_dbus),
	.doe(it2_doe),
	.\int (it2_int),
	.sft(it2_sft),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign usc_cs = (io_dwaddr == 16'h0024);

freecount usc (
	.cs(usc_cs),
	.rd(io_rd),
	.odat(usc_odat),
	.doe(usc_doe),
	.sft(it2_sft),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign kbif_cs    = (io_dwaddr == 16'h0600) | (io_dwaddr == 16'h0604);
assign mous_rrecv = (mousecon == 2'b11) ? mous_recv : 1'b0;

KBCONV #(.CLKCYC(SCFREQ), .SFTCYC(400), .RPSET(0)) kbif (
	.cs(kbif_cs),
	.addr(io_dwaddr[2]),
	.bsel(io_byteen),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(kbif_odat),
	.wdat(io_dbus),
	.doe(kbif_doe),
	.\int (kbif_int),
	.KBCLKIN(pPs2Clkin),
	.KBCLKOUT(pPs2Clkout),
	.KBDATIN(pPs2Datin),
	.KBDATOUT(pPs2Datout),
	.mous_recv(mous_rrecv),
	.mous_clr(mous_rclr),
	.mous_Xdat(mous_xdat),
	.mous_Ydat(mous_ydat),
	.mous_swdat(mous_swdat),
	.emuen(1'b0),
	.emurx(),
	.emurxdat(),
	.clk(sysclk),
	.rstn(sysrstn)
);
wire [9:0] ps2m_xdat;
wire [9:0] ps2m_ydat;
wire [1:0] ps2m_swdat;
wire       ps2m_recv;

MOUSERECV #(.CLKCYC(SCFREQ), .SFTCYC(400)) mous (
	.MCLKIN(pPmsClkin),
	.MCLKOUT(pPmsClkout),
	.MDATIN(pPmsDatin),
	.MDATOUT(pPmsDatout),
	.Xdat(ps2m_xdat),
	.Ydat(ps2m_ydat),
	.swdat(ps2m_swdat),
	.recv(ps2m_recv),
	.clr(mous_clr),
	.clk(sysclk),
	.rstn(sysrstn)
);

//----------------------------------------------------------------------------
// PAD MOUSE (OSD "Pad Mouse"): pad 1 takes the place of the PS/2 mouse, for
// the programs that need a pointer. It gives the same signals as MOUSERECV,
// so the port chosen by "Mouse" (PORT 1, PORT 2, FMR) works unchanged. The
// D-pad moves by one count every 4 ms (250 counts a second); button A is the
// left button, B the right one (pJoyA, active low: 0 up, 1 down, 2 left,
// 3 right, 4 A, 5 B). The counts accumulate until the reader clears them
// (mous_clr), as in MOUSERECV; they stay within +-127, the most atarimouse
// delivers in one read. Off, the counts are held at zero.
//----------------------------------------------------------------------------
localparam int PM_TICK = 4 * SCFREQ;
localparam int PMW     = $clog2(PM_TICK);
reg  [PMW-1:0] pm_cnt;
reg  [9:0]     pm_x, pm_y;
reg            pm_recv;
reg  [1:0]     pm_sw_d;
wire [1:0]     pm_sw   = {~pJoyA[5], ~pJoyA[4]};   // {right, left}, as swdat of MOUSERECV
wire           pm_tick = (pm_cnt == '0);

always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn) begin
		pm_cnt  <= '0;
		pm_x    <= 10'd0;
		pm_y    <= 10'd0;
		pm_recv <= 1'b0;
		pm_sw_d <= 2'b00;
	end
	else if(!padmouse) begin
		pm_cnt  <= '0;
		pm_x    <= 10'd0;
		pm_y    <= 10'd0;
		pm_recv <= 1'b0;
		pm_sw_d <= pm_sw;
	end
	else begin
		pm_cnt  <= pm_tick ? PMW'(PM_TICK - 1) : pm_cnt - 1'b1;
		pm_sw_d <= pm_sw;
		if(pm_tick) begin
			// right/left and down/up: one count, not when both of a pair are
			// pressed; 10'h07F is +127, 10'h381 is -127
			if(!pJoyA[3] &&  pJoyA[2] && pm_x != 10'h07F) pm_x <= pm_x + 10'd1;
			if( pJoyA[3] && !pJoyA[2] && pm_x != 10'h381) pm_x <= pm_x - 10'd1;
			if(!pJoyA[1] &&  pJoyA[0] && pm_y != 10'h07F) pm_y <= pm_y + 10'd1;
			if( pJoyA[1] && !pJoyA[0] && pm_y != 10'h381) pm_y <= pm_y - 10'd1;
			if(pJoyA[3:0] != 4'hF) pm_recv <= 1'b1;
		end
		if(mous_clr) begin
			pm_x    <= 10'd0;
			pm_y    <= 10'd0;
			pm_recv <= 1'b0;
		end
		// a button change is never lost to a clear in the same cycle
		if(pm_sw != pm_sw_d) pm_recv <= 1'b1;
	end
end

assign mous_xdat  = padmouse ? pm_x    : ps2m_xdat;
assign mous_ydat  = padmouse ? pm_y    : ps2m_ydat;
assign mous_swdat = padmouse ? pm_sw   : ps2m_swdat;
assign mous_recv  = padmouse ? pm_recv : ps2m_recv;

assign mous_clr = (mousecon == 2'b01) ? mous_atclr :
                  (mousecon == 2'b10) ? mous_atclr :
                  (mousecon == 2'b11) ? mous_rclr  : 1'b0;

atarimouse #(.CLKFREQ(SCFREQ), .TOUTLEN(150)) ATMOUS (
	.PADOUT(amous_pdat),
	.STROBE(amous_com),
	.Xdat(mous_xdat),
	.Ydat(mous_ydat),
	.SWdat(mous_swdat),
	.clear(mous_atclr),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign crtcr_cs = (io_dwaddr == 16'h0440);

CRTCREG CRTCR (
	.cs(crtcr_cs),
	.bsel(io_byteen),
	.rd(io_rd),
	.wr(io_wr),
	.odat(crtcr_odat),
	.wdat(io_dbus),
	.doe(crtcr_doe),
	.HSW1(crtcr_HSW1[7:1]),
	.HSW2(crtcr_HSW2[10:1]),
	.HST(crtcr_HST[10:1]),
	.VST1(crtcr_VST1),
	.VST2(crtcr_VST2),
	.EET(crtcr_EET),
	.VST(crtcr_VST),
	.HDS0(crtcr_HDS0),
	.HDE0(crtcr_HDE0),
	.HDS1(crtcr_HDS1),
	.HDE1(crtcr_HDE1),
	.VDS0(crtcr_VDS0),
	.VDE0(crtcr_VDE0),
	.VDS1(crtcr_VDS1),
	.VDE1(crtcr_VDE1),
	.FA0(crtcr_FA0),
	.HAJ0(crtcr_HAJ0),
	.FO0(crtcr_FO0),
	.LO0(crtcr_LO0),
	.FA1(crtcr_FA1),
	.HAJ1(crtcr_HAJ1),
	.FO1(crtcr_FO1),
	.LO1(crtcr_LO1),
	.EHAJ(),
	.EVAJ(),
	.ZV1(crtcr_ZV1),
	.ZH1(crtcr_ZH1),
	.ZV0(crtcr_ZV0),
	.ZH0(crtcr_ZH0),
	.CL0(crtcr_CL0),
	.CL1(crtcr_CL1),
	.CEN0(),
	.CEN1(),
	.ESM0(),
	.ESM1(),
	.ESYN(),
	.START(),
	.CLKSEL(crtc_clksel),
	.DSPTV1(vid_ven1),
	.DSPTV0(vid_ven0),
	.DSPTH1(vid_hen1),
	.DSPTH0(vid_hen0),
	.FIELD(vid_field),
	.VSYNC(vid_VS),
	.HSYNC(vid_HS),
	.VIDIN(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

// CRTCREG drives the high bits, here bit 0 is fixed (odd HST: the half line is exact)
assign crtcr_HSW1[0] = 1'b0;
assign crtcr_HSW2[0] = 1'b0;
assign crtcr_HST[0]  = 1'b1;

assign vidcr_cs = (io_dwaddr == 16'h0448);

VIDCREG vidcr (
	.cs(vidcr_cs),
	.addr(io_swaddr[1]),
	.wr(io_wr),
	.wdat(io_swdat[7:0]),
	.rd(io_rd),
	.odat(vidcr_odat),
	.doe(vidcr_doe),
	.CLMODE(vidcr_clmode),
	.PMODE(vidcr_pmode),
	.PLT(vidcr_plt),
	.YS(vidcr_ys),
	.YM(vidcr_ym),
	.PR1(vidcr_pr1),
	.single_page(vidcr_single_page),
	.priority_page(vidcr_priority_page),
	.showpage0(vidcr_showpage0),
	.showpage1(vidcr_showpage1),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign macid_cs   = (io_swaddr == 16'h0030);
assign macid_odat = {MACHINEID, CPUID};
assign macid_doe  = macid_cs ? io_rd : 1'b0;

assign idrom_cs = (io_swaddr == 16'h0032);

IDROMIF IDROM (
	.cs(idrom_cs),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(idrom_odat),
	.wdat(io_dbus[23:16]),
	.doe(idrom_doe),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign scsi_cs = (io_dwaddr == 16'h0C30);

scsiif SCSI (
	.cs(scsi_cs),
	.addr(io_baddr[1]),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(scsi_odat),
	.wdat(io_bwdat),
	.doe(scsi_doe),
	.\int (scsi_int),
	.drq(scsi_drq),
	.dack(~scsi_dackn),
	.drdat(scsi_drdat),
	.dwdat(scsi_dwdat),
	.SEL(SCSI_SEL),
	.RST(SCSI_RST),
	.ATN(SCSI_ATN),
	.ACK(SCSI_ACK),
	.REQ(SCSI_REQ),
	.IO(SCSI_IO),
	.MSG(SCSI_MSG),
	.CD(SCSI_CD),
	.BUSY(SCSI_BSY),
	.DATOUT(SCSI_INI_DAT),
	.DATIN(SCSI_DAT),
	.DOUTEN(),
	.clk(sysclk),
	.rstn(sysrstn)
);
scsidev #(.clkfreq(SCFREQ), .toutlen(0), .sectwid(9)) HDD_S (
	.IDAT(SCSI_DAT),
	.ODAT(SCSI_MST_DAT),
	.SEL(SCSI_SEL & scsi_indisk),
	.BSYI(SCSI_BSY),
	.BSYO(SCSI_MST_BSY),
	.REQ(SCSI_MST_REQ),
	.ACK(SCSI_ACK),
	.IO(SCSI_MST_IO),
	.CD(SCSI_MST_CD),
	.MSG(SCSI_MST_MSG),
	.ATN(SCSI_ATN),
	.RST(SCSI_RST),
	.idsel(3'b000),
	.unit(),
	.capacity(scsi_cap),
	.lba(scsi_lba),
	.rdreq(scsi_rdreq),
	.wrreq(scsi_wrreq),
	.syncreq(scsi_syncreq),
	.sectaddr(scsi_sectaddr),
	.rddat(scsi_rdata),
	.wrdat(scsi_Wdata),
	.sectbusy(scsi_sbusy),
	.clk(sysclk),
	.rstn(sysrstn)
);

// SCSI bus as a wired OR, like the open collector of the real bus
assign SCSI_DAT = SCSI_INI_DAT | SCSI_MST_DAT;
assign SCSI_REQ = SCSI_MST_REQ;
assign SCSI_IO  = SCSI_MST_IO;
assign SCSI_MSG = SCSI_MST_MSG;
assign SCSI_CD  = SCSI_MST_CD;
assign SCSI_BSY = SCSI_MST_BSY;

scsibuf #(.sectwidth(9)) HDD_B (
	.indisk(scsi_indisk),
	.capacity(scsi_cap),
	.lba(scsi_lba),
	.rdreq(scsi_rdreq),
	.wrreq(scsi_wrreq),
	.syncreq(scsi_syncreq),
	.sectaddr(scsi_sectaddr),
	.rddat(scsi_rdata),
	.wrdat(scsi_Wdata),
	.sectbusy(scsi_sbusy),
	.mist_mounted(mnt_i[3]),
	.mist_readonly(mist_readonly[3]),
	.mist_imgsize(size_i),
	.mist_lba(scsi_mistlba),
	.mist_rd(mist_rd[3]),
	.mist_wr(mist_wr[3]),
	.mist_ack(mist_ack[3]),
	.mist_buffaddr(mist_buffaddr[8:0]),
	.mist_buffdout(mist_buffdout),
	.mist_buffdin(scsi_mistdin),
	.mist_buffwr(mist_buffwr),
	.mist_busyout(scsi_mistbusy),
	.mist_busyin(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign pad_cs = (io_dwaddr == 16'h04D0) | (io_dwaddr == 16'h04D4);

padio PAD (
	.cs(pad_cs),
	.addr(io_dwaddr[2]),
	.bsel(io_byteen),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(pad_odat),
	.wdat(io_dbus),
	.doe(pad_doe),
	.padain(pad_ain),
	.padbin(pad_bin),
	.triga1(pad_atrg1),
	.triga2(pad_atrg2),
	.trigb1(pad_btrg1),
	.trigb2(pad_btrg2),
	.coma(pad_acom),
	.comb(pad_bcom),
	.fmmute(pad_FMmute),
	.pcmmute(pad_PCMmute),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign io400_cs   = (io_baddr == 16'h0400);
assign io400_doe  = io400_cs & io_rd;
assign io400_odat = 8'h00;

// 0x0022 legge 0x00 (townsio.cpp:204-208)
assign io22_cs   = (io_baddr == 16'h0022);
assign io22_doe  = io22_cs & io_rd;
assign io22_odat = 8'h00;

iorw #(.ioaddr('h0404), .regen('h80)) io404 (
	.addr(io_baddr),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(io404_odat),
	.wdat(io_dbus[7:0]),
	.doe(io404_doe),
	.do0(),
	.do1(),
	.do2(),
	.do3(),
	.do4(),
	.do5(),
	.do6(),
	.do7(io404_VRAMSELn),
	.clk(sysclk),
	.rstn(sysrstn)
);
iorw #(.ioaddr('h0480), .regen('h03)) io480 (
	.addr(io_baddr),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(io480_odat),
	.wdat(io_dbus[7:0]),
	.doe(io480_doe),
	.do0(io480_DIC),
	.do1(io480_BROMn),
	.do2(),
	.do3(),
	.do4(),
	.do5(),
	.do6(),
	.do7(),
	.clk(sysclk),
	.rstn(sysrstn)
);
iorw #(.ioaddr('h0484), .regen('h0F)) io484 (
	.addr(io_baddr),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(io484_odat),
	.wdat(io_dbus[7:0]),
	.doe(io484_doe),
	.do0(io484_DICSEL[0]),
	.do1(io484_DICSEL[1]),
	.do2(io484_DICSEL[2]),
	.do3(io484_DICSEL[3]),
	.do4(),
	.do5(),
	.do6(),
	.do7(),
	.clk(sysclk),
	.rstn(sysrstn)
);
townspad6 padA (
	.Un(pJoyA[0]),
	.Dn(pJoyA[1]),
	.Ln(pJoyA[2]),
	.Rn(pJoyA[3]),
	.An(pJoyA[4]),
	.Bn(pJoyA[5]),
	.Cn(pJoyA[6]),
	.Xn(pJoyA[7]),
	.Yn(pJoyA[8]),
	.Zn(pJoyA[9]),
	.seln(pJoyA[10]),
	.runn(pJoyA[11]),
	.com(pad6comA),
	.cpsf(padcpsf),
	.pin1(pad6_A[0]),
	.pin2(pad6_A[1]),
	.pin3(pad6_A[2]),
	.pin4(pad6_A[3]),
	.pin6(pad6_A[4]),
	.pin7(pad6_A[5])
);
townspad6 padb (
	.Un(pJoyB[0]),
	.Dn(pJoyB[1]),
	.Ln(pJoyB[2]),
	.Rn(pJoyB[3]),
	.An(pJoyB[4]),
	.Bn(pJoyB[5]),
	.Cn(pJoyB[6]),
	.Xn(pJoyB[7]),
	.Yn(pJoyB[8]),
	.Zn(pJoyB[9]),
	.seln(pJoyB[10]),
	.runn(pJoyB[11]),
	.com(pad6comB),
	.cpsf(padcpsf),
	.pin1(pad6_B[0]),
	.pin2(pad6_B[1]),
	.pin3(pad6_B[2]),
	.pin4(pad6_B[3]),
	.pin6(pad6_B[4]),
	.pin7(pad6_B[5])
);

assign pad_ain  = (mousecon == 2'b01) ? {pad_acom, amous_pdat} : {pad_acom, pad6_A};
assign pad_bin  = (mousecon == 2'b10) ? {pad_bcom, amous_pdat} :
                  (mousecon == 2'b01) ? {pad_bcom, pad6_A}     : {pad_bcom, pad6_B};
// The COM output switches the pad only when it is the 6-button one. The
// standard 2-button pad has the directions on bits 3:0 whatever COM is
// (Tsugaru gameport.cpp:206-261); the 6-button pad puts Z/Y/X/C there with
// COM high (gameport.cpp:494-531). Raiden Densetsu writes 0x4D6 = 3Fh (COM
// high on both ports) and reads the directions: with the 6-button pad always
// on, its directions were four of the six buttons. COM is still read back on
// bit 6 in both cases (gameport.cpp:142-145). The Capcom CPSF switches on COM
// too (gameport.cpp:454-475).
assign pad6comA = (pad6btn | padcpsf) & ((mousecon == 2'b01) ? pad_bcom : pad_acom);
assign pad6comB = (pad6btn | padcpsf) & pad_bcom;
assign pStrA    = (mousecon == 2'b01) ? pad_bcom : pad_acom;
assign pStrB    = (mousecon == 2'b10) ? 1'b1     : pad_bcom;
assign amous_com = (mousecon == 2'b01) ? pad_acom :
                   (mousecon == 2'b10) ? pad_bcom : 1'b0;

assign apal_cs = (io_baddr[15:3] == {12'hFD9, 1'b0});

anapal apal (
	.cs(apal_cs),
	.addr(io_baddr[2:1]),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(apal_odat),
	.wdat(io_bwdat),
	.doe(apal_doe),
	.plt(vidcr_plt),
	.c8in(apal_c8in),
	.c8red(vid_pal8red),
	.c8grn(vid_pal8grn),
	.c8blu(vid_pal8blu),
	.c41in(apal_c41in),
	.c41red(vid_pal41red),
	.c41grn(vid_pal41grn),
	.c41blu(vid_pal41blu),
	.c42in(apal_c42in),
	.c42red(vid_pal42red),
	.c42grn(vid_pal42grn),
	.c42blu(vid_pal42blu),
	.sclk(sysclk),
	.vclk(vidclk),
	.rstn(sysrstn)
);

// the palettes answer tvideo, or tvconv while the TV picture is shown
assign apal_c8in  = tvc_on ? tvc_pal8no  : vid_pal8no;
assign apal_c41in = tvc_on ? tvc_pal41no : vid_pal41no;
assign apal_c42in = tvc_on ? tvc_pal42no : vid_pal42no;

assign dpal_cs = (io_baddr[15:3] == {12'hFD9, 1'b1});

digpal dpal (
	.cs(dpal_cs),
	.addr(io_baddr[2:0]),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(dpal_odat),
	.wdat(io_bwdat),
	.doe(dpal_doe),
	.wrote(dpal_wrote),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign dpmr_cs = (io_baddr == 16'h044C);

dpmreg dpmr (
	.cs(dpmr_cs),
	.rd(io_rd),
	.rdat(dpmr_odat),
	.doe(dpmr_doe),
	.palwr(dpal_wrote),
	.spbusy(spr_busy),
	.sbpage(spe_rpage),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign rvid_mcs  = (iocvr_addr[4:1] == 4'b0000);
assign rvid_iocs = (io_baddr[15:3] == 13'b1111111110000);

rvidreg rvidr (
	.mcs(rvid_mcs),
	.maddr(iocvr_addr[0]),
	.mbsel(iocvr_byteen),
	.mrd(iocvr_rd),
	.mwr(iocvr_wr),
	.mrdat(rvid_modat),
	.mwdat(iocvr_wdat),
	.mrval(rvid_mrval),
	.iocs(rvid_iocs),
	.ioaddr(io_baddr[2:0]),
	.iord(io_rd),
	.iowr(io_wr),
	.iordat(rvid_ioodat),
	.iowdat(io_bwdat),
	.iodoe(rvid_iodoe),
	.rvid_dispen(vidrpen),
	.rvid_disppage(vidrps),
	.rvid_wrsel(rvid_wrsel),
	.rvid_rdsel(rvid_rdsel),
	.rvid_cpupage(rvid_pgsel),
	.hsync(vid_HS),
	.vsync(vid_VS),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign rext_mcs  = (iocvr_addr[4:0] == 5'b00110);
assign rext_iocs = (io_baddr[15:1] == 15'b111111111001100);

rextreg rext (
	.mcs(rext_mcs),
	.mbsel(iocvr_byteen),
	.mrd(iocvr_rd),
	.mwr(iocvr_wr),
	.mrdat(rext_mrdat),
	.mwdat(iocvr_wdat),
	.mrval(rext_mrval),
	.iocs(rext_iocs),
	.ioaddr(io_baddr[0]),
	.iord(io_rd),
	.iowr(io_wr),
	.iordat(rext_iordat),
	.iowdat(io_bwdat),
	.iodoe(rext_iodoe),
	.ANKCG(rext_ANKCG),
	.BEEPEN(rext_BEEPEN),
	.clk(sysclk),
	.rstn(sysrstn)
);

// kcg2 answers by itself in the same cycle (rkanjcg2: mrval = mcs & mrd): it
// was missing here, so a read of 0xCFF9C got TWO read-valid pulses, one from
// kcg2 and one a cycle later from this dummy.
assign iodmy_mcs = !(kcg_mcs | kcg2_mcs | rext_mcs | rvid_mcs);

dummyreg dmyr (
	.mcs(iodmy_mcs),
	.mrd(iocvr_rd),
	.mrval(iodmy_mrval),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign vid_show0 = (vlayval[3:2] != 2'b00) & vidcr_showpage0;
assign vid_show1 = (vlayval[1:0] != 2'b00) & vidcr_showpage1;

tvideo vid (
	.HSW1(crtcr_HSW1),
	.HSW2(crtcr_HSW2),
	.HST(crtcr_HST),
	.VST1(crtcr_VST1),
	.VST2(crtcr_VST2),
	.EET(crtcr_EET),
	.VST(crtcr_VST),
	.HDS0(crtcr_HDS0),
	.HDE0(crtcr_HDE0),
	.HDS1(crtcr_HDS1),
	.HDE1(crtcr_HDE1),
	.VDS0(crtcr_VDS0),
	.VDE0(crtcr_VDE0),
	.VDS1(crtcr_VDS1),
	.VDE1(crtcr_VDE1),
	.ZH0(crtcr_ZH0),
	.ZH1(crtcr_ZH1),
	.HCOMP(vidHcomp),
	.HHCOMP(vidHHcomp),
	.VCOMP(vidVcomp),
	.RMODE(vidrmode),
	.PMODE(vidcr_pmode),
	.single_page(vidcr_single_page),
	.priority_page(vidcr_priority_page),
	.show0(vid_show0),
	.show1(vid_show1),
	.CL1(crtcr_CL1),
	.CL0(crtcr_CL0),
	.RPEN(vidrpen),
	.VID1EN(vid1en),
	.VID1LINE(),
	.VID1ADDR(vid1lineaddr),
	.VID1DATA(vid1linedata),
	.VID1RDATA(vid1rlinedata),
	.VID2EN(vid2en),
	.VID2LINE(),
	.VID2ADDR(vid2lineaddr),
	.VID2DATA(vid2linedata),
	.PR1(vidcr_pr1),
	.PAL8ADDR(vid_pal8no),
	.PAL8RED(vid_pal8red),
	.PAL8GRN(vid_pal8grn),
	.PAL8BLU(vid_pal8blu),
	.PAL41ADDR(vid_pal41no),
	.PAL41RED(vid_pal41red),
	.PAL41GRN(vid_pal41grn),
	.PAL41BLU(vid_pal41blu),
	.PAL42ADDR(vid_pal42no),
	.PAL42RED(vid_pal42red),
	.PAL42GRN(vid_pal42grn),
	.PAL42BLU(vid_pal42blu),
	.vidR(vid_R),
	.vidG(vid_G),
	.vidB(vid_B),
	.vidHS(vid_HS),
	.vidCS(vid_CS),
	.vidVS(vid_VS),
	.vidHen(),
	.vidVen(),
	.viden(vid_en),
	.vidce(vid_ce),
	.hven0(vid_hen0),
	.hven1(vid_hen1),
	.vven0(vid_ven0),
	.vven1(vid_ven1),
	.dotce(dotce),
	.CLKSEL(crtc_clksel),
	.clk(vidclk),
	.rstn(sysrstn),
	.POFF0(vid_poff0),
	.POFF1(vid_poff1),
	.FIELD(vid_field),
	.interlace(interlace),
	.HAJ0(crtcr_HAJ0),
	.HAJ1(crtcr_HAJ1)
);

// the output: tvideo's, or the TV picture of tvconv with the OSD option on
// and a 24/31 kHz mode (tvconv.sv); the software side (vsint, CRTCREG
// status) keeps vid_HS/vid_VS of tvideo either way
assign pVid_R   = tvc_on ? tvc_R  : vid_R;
assign pVid_G   = tvc_on ? tvc_G  : vid_G;
assign pVid_B   = tvc_on ? tvc_B  : vid_B;
assign pVid_HS  = tvc_on ? tvc_HS : vid_HS;
assign pVid_VS  = tvc_on ? tvc_VS : vid_VS;
assign pVid_En  = tvc_on ? tvc_DE : vid_en;
assign pVid_Clk = tvc_on ? tvc_ce : vid_ce;
assign pVid_F1  = tvc_on ? tvc_F1 : vid_field;
assign pVid_TV  = tvc_on;
assign pVid_CLKSEL = crtc_clksel;
assign pVid_15K = tvc_on | tvc_15k;
assign pVid_HST = crtcr_HST;
assign pVid_VST = crtcr_VST;

tvconv tvc (
	.clk(vidclk),
	.rstn(sysrstn),
	.marty(marty),
	.HST(crtcr_HST),
	.CLKSEL(crtc_clksel),
	.HDS0(crtcr_HDS0),
	.HDE0(crtcr_HDE0),
	.HDS1(crtcr_HDS1),
	.HDE1(crtcr_HDE1),
	.HAJ0(crtcr_HAJ0),
	.HAJ1(crtcr_HAJ1),
	.ZH0(crtcr_ZH0),
	.ZH1(crtcr_ZH1),
	.RMODE(vidrmode),
	.single_page(vidcr_single_page),
	.priority_page(vidcr_priority_page),
	.show0(vid_show0),
	.show1(vid_show1),
	.CL0(crtcr_CL0),
	.CL1(crtcr_CL1),
	.RPEN(vidrpen),
	.HCOMP(vidHcomp),
	.VCOMP(vidVcomp),
	.tv0_addr(tvc0_addr),
	.tv0_bank(tvc0_bank),
	.tv0_data(tvc0_data),
	.tv0_bval(tvc0_bval),
	.tv1_addr(tvc1_addr),
	.tv1_bank(tvc1_bank),
	.tv1_data(tvc1_data),
	.tv1_bval(tvc1_bval),
	.tv_poff0(tvc_poff0),
	.tv_poff1(tvc_poff1),
	.tv_on(tvc_on),
	.tv_15k(tvc_15k),
	.tv_fstart(tvc_fstart),
	.tv_sample(tvc_sample),
	.tv_a(tvc_a),
	.tv_vref(tvc_vref),
	.PAL8ADDR(tvc_pal8no),
	.PAL8RED(vid_pal8red),
	.PAL8GRN(vid_pal8grn),
	.PAL8BLU(vid_pal8blu),
	.PAL41ADDR(tvc_pal41no),
	.PAL41RED(vid_pal41red),
	.PAL41GRN(vid_pal41grn),
	.PAL41BLU(vid_pal41blu),
	.PAL42ADDR(tvc_pal42no),
	.PAL42RED(vid_pal42red),
	.PAL42GRN(vid_pal42grn),
	.PAL42BLU(vid_pal42blu),
	.tvR(tvc_R),
	.tvG(tvc_G),
	.tvB(tvc_B),
	.tvHS(tvc_HS),
	.tvVS(tvc_VS),
	.tvDE(tvc_DE),
	.tvF1(tvc_F1),
	.tvce(tvc_ce)
);
assign vidc_v1en = (vlayval[3:2] == 2'b00) ? 1'b0 : vid1en;
assign vidc_v2en = (vlayval[1:0] == 2'b00) ? 1'b0 : vid2en;

videocont #(.ADDRWIDTH(RAMAWIDTH), .COLSIZE(9)) vidc (
	.HDS0(crtcr_HDS0),
	.HDE0(crtcr_HDE0),
	.ZH0(crtcr_ZH0),
	.ZV0(crtcr_ZV0),
	.FA0(crtcr_FA0),
	.FO0(crtcr_FO0),
	.LO0(crtcr_LO0),
	.CL0(crtcr_CL0),
	.V0EN(vidc_v1en),
	.PAGESEL0(vidrps[1]),
	.HDS1(crtcr_HDS1),
	.HDE1(crtcr_HDE1),
	.ZH1(crtcr_ZH1),
	.ZV1(crtcr_ZV1),
	.FA1(crtcr_FA1),
	.FO1(crtcr_FO1),
	.LO1(crtcr_LO1),
	.CL1(crtcr_CL1),
	.PMODE(vidcr_pmode),
	.single_page(vidcr_single_page),
	.V1EN(vidc_v2en),
	.PAGESEL1(vid_sprdpage),
	.HCOMP(vidHcomp),
	.HHCOMP(vidHHcomp),
	.VCOMP(vidVcomp),
	.ram_addr(vidram_addr),
	.ram_blen(vidram_blen),
	.ram_rd(vidram_rd),
	.ram_rval(vidram_rval),
	.ram_num(vidram_num),
	.ram_rdat(vidram_rdat),
	.ram_done(vidram_done),
	.fram0_addr(vid1lineaddr),
	.fram0_data(vid1linedata),
	.fram0r_data(vid1rlinedata),
	.fram1_addr(vid2lineaddr),
	.fram1_data(vid2linedata),
	.fram1r_data(vid2rlinedata),
	.vclk(vidclk),
	.vce(dotce),
	.rclk(ramclk),
	.rstn(sysrstn),
	.HAJ0(crtcr_HAJ0),
	.HAJ1(crtcr_HAJ1),
	.POFF0(vid_poff0),
	.POFF1(vid_poff1),
	.FIELD(vid_field),
	.tv_on(tvc_on),
	.tv_fstart(tvc_fstart),
	.tv_sample(tvc_sample),
	.tv_a(tvc_a),
	.tv_vref(tvc_vref),
	.tv_rmode(vidrmode),
	.VDS0(crtcr_VDS0),
	.VDE0(crtcr_VDE0),
	.VDS1(crtcr_VDS1),
	.VDE1(crtcr_VDE1),
	.tv0_addr(tvc0_addr),
	.tv0_bank(tvc0_bank),
	.tv0_data(tvc0_data),
	.tv0_bval(tvc0_bval),
	.tv1_addr(tvc1_addr),
	.tv1_bank(tvc1_bank),
	.tv1_data(tvc1_data),
	.tv1_bval(tvc1_bval),
	.tv_poff0(tvc_poff0),
	.tv_poff1(tvc_poff1)
);

assign kcg_mcs  = (iocvr_addr == 5'b00101);
assign kcg_iocs = (io_dwaddr == 16'hFF94);

rkanjcg #(.awidth(RAMAWIDTH)) rknj (
	.mcs(kcg_mcs),
	.mbsel(iocvr_byteen),
	.mrd(iocvr_rd),
	.mwr(iocvr_wr),
	.mrdat(kcg_mrdat),
	.mwdat(iocvr_wdat),
	.mrval(kcg_mrval),
	.mwait(kcg_mwait),
	.iocs(kcg_iocs),
	.iobsel(io_byteen),
	.iord(io_rd),
	.iowr(io_wr),
	.iordat(kcg_iordat),
	.iowdat(io_dbus),
	.iodoe(kcg_iodoe),
	.iowait(kcg_iowait),
	.kjcode(kcg_code),
	.cline(kcg_cline),
	.sline(kcg_sline),
	.lineset(kcg_lineset),
	.ramaddr(kcg_ramaddr),
	.ramrd(kcg_ramrd),
	.ramwr(kcg_ramwr),
	.rambsel(kcg_rambsel),
	.ramrdat(kcg_ramrdat),
	.ramwdat(kcg_ramwdat),
	.ramdone(kcg_ramdone),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign kcg2_mcs  = (iocvr_addr == 5'b00111);
assign kcg2_iocs = (io_dwaddr == 16'hFF9C);

rkanjcg2 rknj2 (
	.mcs(kcg2_mcs),
	.mbsel(iocvr_byteen),
	.mrd(iocvr_rd),
	.mwr(iocvr_wr),
	.mrdat(kcg2_mrdat),
	.mwdat(iocvr_wdat),
	.mrval(kcg2_mrval),
	.iocs(kcg2_iocs),
	.iobsel(io_byteen),
	.iord(io_rd),
	.iowr(io_wr),
	.iordat(kcg2_iordat),
	.iowdat(io_dbus),
	.iodoe(kcg2_iodoe),
	.kjcode(kcg_code),
	.cline(kcg_cline),
	.sline(kcg_sline),
	.lineset(kcg_lineset),
	.clk(sysclk),
	.rstn(sysrstn)
);
kcgmemcont #(.addrlen(RAMAWIDTH)) kmem (
	.bus_rd(kcg_ramrd),
	.bus_wr(kcg_ramwr),
	.bus_done(kcg_ramdone),
	.busclk(sysclk),
	.mem_rd(kram_rd),
	.mem_wr(kram_wr),
	.mem_done(kram_done),
	.memclk(ramclk),
	.rstn(sysrstn)
);

assign cvw_cs = (io_baddr == 16'h05C8);

tvwrote cvw (
	.cs(cvw_cs),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(cvw_rdat),
	.doe(cvw_doe),
	.wrote(cvw_wrote),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign vsint_cs = (io_baddr == 16'h05CA);

vsint vsi (
	.cs(vsint_cs),
	.wr(io_wr),
	.vsync(vid_VS),
	.\int (vsint_int),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign cdif_cs   = (io_baddr[15:4] == 12'h04C);

// Source of the CD sectors, chosen from the OSD. Both offer cdif the same
// signals; in direct mode the ARM is told there is no room (CD_DATA_READY low)
// so it does not push sectors, and its bytes are not used anyway.
wire        cdif_ready;
wire        dir_ack, dir_wr, dir_rd;
wire [13:0] dir_addr;
wire  [7:0] dir_dat;
wire [31:0] dir_lba;

cd_direct #(.CLKHZ(SYSCLK_HZ)) cddir (
	.cd_out(CD_OUT),
	.cd_ack(dir_ack),
	.cd_data_ready(cdif_ready & cd_direct),
	.cd_wr(dir_wr),
	.cd_addr(dir_addr),
	.cd_dat(dir_dat),
	.mist_lba(dir_lba),
	.mist_rd(dir_rd),
	.mist_ack(mist_ack[2]),
	.mist_bufaddr(mist_buffaddr),
	.mist_buffdout(mist_buffdout),
	.mist_buffwr(mist_buffwr),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign CD_DATA_READY = cdif_ready & ~cd_direct;
assign cdcap_cs  = (io_baddr == 16'h04B0);
assign cdcap_doe = cdcap_cs & io_rd;

cdif #(.CLKHZ(SYSCLK_HZ)) CD (
	.cs(cdif_cs),
	.addr(io_baddr[3:0]),
	.rd(io_rd),
	.wr(io_wr),
	.rddat(cdif_rdat),
	.wrdat(io_bwdat),
	.doe(cdif_doe),
	.drq(cdif_drq),
	.dack(~cdif_dackn),
	.dma_bdone(cdif_bdone),
	.dma_avail(cdif_davail),
	.cc(cdif_cc),
	.secend(cdif_secend),
	.irq(cdif_int),
	.drdat(cdif_drdat),
	.mist_mounted(mnt_i[2]),
	.mist_imgsize(size_i),
	.mist_busyout(cdif_mistbusy),
	.mist_busyin(1'b0),
	.cd_out(CD_OUT),
	.cd_in(CD_IN),
	.cd_data_ready(cdif_ready),
	.cd_ack (cd_direct ? dir_ack  : CD_ACK),
	.cd_wr  (cd_direct ? dir_wr   : CD_WR),
	.cd_addr(cd_direct ? dir_addr : CD_ADDR),
	.cd_dat (cd_direct ? dir_dat  : CD_DAT),
	.toc_wr(TOC_WR),
	.toc_addr(TOC_ADDR),
	.toc_dat(TOC_DAT),
	.cdda_L(cd_sndL),
	.cdda_R(cd_sndR),
	.cdda_on(cd_on),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign mist_rd[2] = dir_rd & cd_direct;
assign fdc_cs = (io_baddr[15:4] == 12'h020) & !io_baddr[3];

MiST8877 #(.drives(2), .sysfreq(SCFREQ)) fdc (
	.cs(fdc_cs),
	.addr(io_baddr[2:1]),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(fdc_rdat),
	.wdat(io_bwdat),
	.doe(fdc_doe),
	.drq(fdc_drq),
	.drdat(fdc_drdat),
	.dwdat(fdc_dwdat),
	.dack(~fdc_dackn),
	.dtc(fdc_dtc),
	.\int (fdc_int),
	.dsel(fdc_dsel[1:0]),
	.head(fdc_head),
	.motor({2{fdc_motor}}),
	.dready(fdc_ready),
	.dskchg(fdc_dskchg),
	.seekwait(fdd_seekwait),
	.txwait(fdd_txwait),
	.hispd(fdc_hispd),
	.modeb(fdc_modeb),
	.mist_mounted(mnt_i[1:0]),
	.mist_readonly(mist_readonly[1:0]),
	.mist_imgsize(size_i),
	.mist_lba(fdc_mistlba),
	.mist_rd(mist_rd[1:0]),
	.mist_wr(mist_wr[1:0]),
	.mist_ack(mist_ack[0] | mist_ack[1]),
	.mist_buffaddr(mist_buffaddr[8:0]),
	.mist_buffdout(mist_buffdout),
	.mist_buffdin(fdc_mistdin),
	.mist_buffwr(mist_buffwr),
	.mist_busyout(fdc_mistbusy),
	.mist_busyin(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign fdcnt_cs = (io_baddr[15:4] == 12'h020) & io_baddr[3];

fdcont fdcnt (
	.cs(fdcnt_cs),
	.addr(io_baddr[2:0]),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(fdcnt_rdat),
	.wdat(io_bwdat),
	.doe(fdcnt_doe),
	.ready(fdc_ready),
	.irqmsk(fdc_irqmsk),
	.dden(),
	.hdsel(fdc_head),
	.motor(fdc_motor),
	.clksel(),
	.dsel(fdc_dsel),
	.inuse(),
	.speed(fdc_hispd),
	.modeb(fdc_modeb),
	.drvchg(),
	.dskchg(fdc_dskchg),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign rtc_cs = (io_baddr == 16'h0070) | (io_baddr == 16'h0080);

// the clock in Hz, exact: the second of the RTC is SYSCLK_HZ cycles
rtc58321 #(.clkfreq(SYSCLK_HZ), .YEAROFF(8'h00)) rtc (
	.cs(rtc_cs),
	.addr(io_baddr[7]),
	.rd(io_rd),
	.wr(io_wr),
	.wdat(io_bwdat),
	.rdat(rtc_rdat),
	.doe(rtc_doe),
	.RTCIN(sysrtc),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign mist_lba0     = fdc_mistlba;
assign mist_lba1     = fdc_mistlba;
assign mist_lba2     = dir_lba;
assign mist_blkcnt2  = 6'd0;
assign mist_lba3     = scsi_mistlba;
assign mist_buffdin0 = fdc_mistdin;
assign mist_buffdin1 = fdc_mistdin;
assign mist_buffdin2 = 8'h00;
assign mist_buffdin3 = scsi_mistdin;
assign MiST_BUSY     = fdc_mistbusy | cdif_mistbusy | scsi_mistbusy;
// eject from the OSD = mount with size zero
assign mnt_i  = mist_mounted | mist_eject;
assign size_i = (mist_eject != 4'b0000) ? 64'd0 : mist_imgsize;

assign opn_cs = (io_baddr[15:4] == 12'h04D) & io_baddr[3] & !io_baddr[0];

// FM synthesis tick, 33 pulses every 200 clocks = 11 MHz exactly (see the
// note on the FM tick above)
fracdiv #(.CLK_NUM(SYSCLK_NUM), .CLK_DEN(SYSCLK_DEN), .FOUT(11_000_000)) opnsft (
	.sft(opn_sft),
	.clk(sysclk),
	.rstn(sysrstn)
);
OPN2 #(.res(16)) FMS (
	.DIN(io_bwdat),
	.DOUT(opn_rdat),
	.DOE(opn_doe),
	.CSn(~opn_cs),
	.ADR(io_baddr[2:1]),
	.RDn(~io_rd),
	.WRn(~io_wr),
	.INTn(opn_intn),
	.sndL(opn_sndL),
	.sndR(opn_sndR),
	.clk(sysclk),
	.cpuclk(sysclk),
	.sft(opn_sft),
	.rstn(sysrstn)
);

assign pLed = MiST_BUSY;

// The buzzer sounds if the SOUND bit of 0x60 is on OR if the read of 0xCFF98
// turned it on (rextreg, BEEPEN): Tsugaru IsBuzzerPlaying() =
// SOUND || SOUND_MEMIO (timer.cpp:437-445, memaccess.cpp:220-222 and 401-403).
// Before, BEEPEN was not connected. MAME does not map 0xCFF98 (fmtowns_v.cpp).
assign beep_snd = !(tint_snden | rext_BEEPEN) ? 16'h0000 :
                  ptc0_cout[2]                 ? 16'h1000 : 16'hF000;	// +-4096, BUZZER_VOLUME of the reference (timer.h:53-56); the low half was -8192

// CD volume, the law of the reference (cdrom.cpp AddWaveForNumSamples): the
// channel disabled gives silence; C32 gives -32 dB (0.025); C0 gives 0 dB; else
// 63 is 0 dB and every step below is -0.5 dB, 10^(0.5*(vol-63)/20), times
// 0.7071 (-3 dB, the user's "a little lower" for the CD music of Splatterhouse
// and Truxton II against their PCM effects): 23170 at 0 dB. Gains in Q15,
// 32768 = 1.0.
function automatic [15:0] cdgain(input [8:0] v);
	if(!v[8])      cdgain = 16'd0;
	else if(v[6])  cdgain = 16'd579;	// C32 is looked at before C0, as in the reference
	else if(v[7])  cdgain = 16'd23170;
	else case(v[5:0])
	6'd0: cdgain = 16'd616;
	6'd1: cdgain = 16'd653;
	6'd2: cdgain = 16'd692;
	6'd3: cdgain = 16'd733;
	6'd4: cdgain = 16'd776;
	6'd5: cdgain = 16'd822;
	6'd6: cdgain = 16'd871;
	6'd7: cdgain = 16'd922;
	6'd8: cdgain = 16'd977;
	6'd9: cdgain = 16'd1035;
	6'd10: cdgain = 16'd1096;
	6'd11: cdgain = 16'd1161;
	6'd12: cdgain = 16'd1230;
	6'd13: cdgain = 16'd1303;
	6'd14: cdgain = 16'd1380;
	6'd15: cdgain = 16'd1462;
	6'd16: cdgain = 16'd1549;
	6'd17: cdgain = 16'd1640;
	6'd18: cdgain = 16'd1738;
	6'd19: cdgain = 16'd1840;
	6'd20: cdgain = 16'd1950;
	6'd21: cdgain = 16'd2065;
	6'd22: cdgain = 16'd2187;
	6'd23: cdgain = 16'd2317;
	6'd24: cdgain = 16'd2454;
	6'd25: cdgain = 16'd2600;
	6'd26: cdgain = 16'd2754;
	6'd27: cdgain = 16'd2917;
	6'd28: cdgain = 16'd3090;
	6'd29: cdgain = 16'd3273;
	6'd30: cdgain = 16'd3467;
	6'd31: cdgain = 16'd3672;
	6'd32: cdgain = 16'd3890;
	6'd33: cdgain = 16'd4120;
	6'd34: cdgain = 16'd4364;
	6'd35: cdgain = 16'd4623;
	6'd36: cdgain = 16'd4897;
	6'd37: cdgain = 16'd5187;
	6'd38: cdgain = 16'd5494;
	6'd39: cdgain = 16'd5820;
	6'd40: cdgain = 16'd6165;
	6'd41: cdgain = 16'd6530;
	6'd42: cdgain = 16'd6917;
	6'd43: cdgain = 16'd7327;
	6'd44: cdgain = 16'd7761;
	6'd45: cdgain = 16'd8221;
	6'd46: cdgain = 16'd8708;
	6'd47: cdgain = 16'd9224;
	6'd48: cdgain = 16'd9771;
	6'd49: cdgain = 16'd10350;
	6'd50: cdgain = 16'd10963;
	6'd51: cdgain = 16'd11613;
	6'd52: cdgain = 16'd12301;
	6'd53: cdgain = 16'd13029;
	6'd54: cdgain = 16'd13801;
	6'd55: cdgain = 16'd14619;
	6'd56: cdgain = 16'd15486;
	6'd57: cdgain = 16'd16403;
	6'd58: cdgain = 16'd17375;
	6'd59: cdgain = 16'd18405;
	6'd60: cdgain = 16'd19495;
	6'd61: cdgain = 16'd20650;
	6'd62: cdgain = 16'd21874;
	6'd63: cdgain = 16'd23170;
	default: cdgain = 16'd0;
	endcase
endfunction
// CD MUSIC 6 dB LOWER. On the hardware, with the CD at 0.7071 of the law, the
// effects of Splatterhouse and Truxton II came up but the music still sat on
// top of them. Halving the whole law keeps its shape (0 dB, -0.5 dB per step,
// the muted and -32 dB cases) and only moves the CD down against FM and PCM,
// which are the sources that must be heard over it.
// The halving is done on a wire of its own: Quartus 17.0 does not take a part
// select applied to the result of a function call.
wire [15:0] cd_law_l = cdgain(cdvol_l);
wire [15:0] cd_law_r = cdgain(cdvol_r);
assign cd_gL = {1'b0, cd_law_l[15:1]};
assign cd_gR = {1'b0, cd_law_r[15:1]};
// the samples through the volume, gated by 0x4EC bit 6 only (sound.cpp:430)
wire signed [32:0] cd_pL = $signed({{17{cd_sndL[15]}}, cd_sndL}) * $signed({17'd0, cd_gL});
wire signed [32:0] cd_pR = $signed({{17{cd_sndR[15]}}, cd_sndR}) * $signed({17'd0, cd_gR});
wire [15:0] cd_vL = (cd_on & snd_audon) ? cd_pL[30:15] : 16'h0000;
wire [15:0] cd_vR = (cd_on & snd_audon) ? cd_pR[30:15] : 16'h0000;
// FM and PCM come out only if enabled by 0x4D5 and by 0x4EC bit 6 (sound.cpp:375 and 394)
// Balance set from the user's listening on the hardware (the build with the
// timer-flag fix: FM output as it comes from OPN2, 8191 for one channel at full
// scale, PCM 15180, CD 32767 at 0 dB): Monkey Island 2, FM music very low
// against some PCM effects, to be raised a lot; Splatterhouse and Truxton II,
// CD music to be lowered a little against the PCM effects. So: FM x4 (+12 dB,
// saturated when the OPN2 output is beyond +-8191); PCM as it is; CD-DA at
// 0.7071 of the law (-3 dB).
// FM AT ITS OWN LEVEL, NO GAIN. The x4 that was here clipped everything past
// half scale, and a piece of music with several voices is past half scale most
// of the time: the wave came out squared off and the tune became unrecognisable
// ("wrong, cacophonous notes" on Monkey Island 2). A gain that clips is not
// a louder sound, it is a different sound. The level is already right without
// it: a channel of OPN2 peaks at 8190 at full scale (a Q14 sine, then the /2
// average of its two blocks), against 8192 in the reference and 15180 for the
// PCM, so FM and PCM stand as they do in Tsugaru, which is what Monkey Island 2
// needs. Where the music was still on top of the effects it is the CD, not the
// FM: that is lowered below instead.
assign opn_gL = (pad_FMmute  & snd_audon) ? opn_sndL : 16'h0000;
assign opn_gR = (pad_FMmute  & snd_audon) ? opn_sndR : 16'h0000;
assign pcm_gL = (pad_PCMmute & snd_audon) ? pcm_sndL : 16'h0000;
assign pcm_gR = (pad_PCMmute & snd_audon) ? pcm_sndR : 16'h0000;

// sum on 18 bits and saturation, in two registered stages
always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn) begin
		snd_sumL <= 18'd0;
		snd_sumR <= 18'd0;
		pSnd_L   <= 16'h0000;
		pSnd_R   <= 16'h0000;
	end
	else begin
		// four voices of 16 bits into 18: no overflow before the saturation
		snd_sumL <= {{2{opn_gL[15]}}, opn_gL} + {{2{pcm_gL[15]}}, pcm_gL} + {{2{beep_snd[15]}}, beep_snd} + {{2{cd_vL[15]}}, cd_vL};
		snd_sumR <= {{2{opn_gR[15]}}, opn_gR} + {{2{pcm_gR[15]}}, pcm_gR} + {{2{beep_snd[15]}}, beep_snd} + {{2{cd_vR[15]}}, cd_vR};

		if(!snd_sumL[17] && snd_sumL[16:15] != 2'b00)      pSnd_L <= 16'h7FFF;
		else if(snd_sumL[17] && snd_sumL[16:15] != 2'b11)  pSnd_L <= 16'h8000;
		else                                               pSnd_L <= snd_sumL[15:0];

		if(!snd_sumR[17] && snd_sumR[16:15] != 2'b00)      pSnd_R <= 16'h7FFF;
		else if(snd_sumR[17] && snd_sumR[16:15] != 2'b11)  pSnd_R <= 16'h8000;
		else                                               pSnd_R <= snd_sumR[15:0];
	end
end

PATRAM PATR (
	.addr(pat_addr),
	.blen(pat_blen),
	.rd(pat_rd),
	.wr(pat_wr),
	.bsel(pat_bsel),
	.rdat(pat_rdat),
	.rval(pat_rval),
	.wdat(pat_wdat),
	.index(spe_index),
	.posX(pat_iposX),
	.posY(pat_iposY),
	.attr(pat_iattr),
	.ctable(pat_ictable),
	.ctno('0),
	.cno('0),
	.palout(),
	.paddr(spe_paddr),
	.pdat(pat_pdat),
	.clk(sysclk),
	.vclk(ramclk),
	.rstn(sysrstn)
);

assign spe_hofs = {spr_hofs1, spr_hofs0};
assign spe_vofs = {spr_vofs1, spr_vofs0};

sprite_engine #(.ADRWIDTH(RAMAWIDTH), .CLKKHZ(SCFREQ)) spe (
	.spen(spr_spen),
	.firstidx(spr_spcount),
	.hofs(spe_hofs),
	.vofs(spe_vofs),
	.vsync(vid_VS),
	.fastmode(fast_odat[0]),
	.si_index(spe_index),
	.si_posX(pat_iposX),
	.si_posY(pat_iposY),
	.si_attr(pat_iattr),
	.si_ctable(pat_ictable),
	.sp_paddr(spe_paddr),
	.sp_pdat(pat_pdat),
	.sub_addr(spe_sub_addr),
	.sub_wdat(spe_sub_wdat),
	.sub_bsel(spe_sub_bsel),
	.sub_blen(spe_sub_blen),
	.sub_wr(spe_sub_wr),
	.sub_done(spe_sub_done),
	.sub_bnum(spe_sub_bnum),
	.busy(spe_busy),
	.rpage(spe_rpage),
	.dpage(spe_dpage),
	.clk(ramclk),
	.rstn(ramrstn)
);

assign vmsk_cs = (io_dwaddr[15:4] == 12'h045) & io_dwaddr[3];

vmaskreg vmsk (
	.cs(vmsk_cs),
	.wr(io_wr),
	.rd(io_rd),
	.bsel(io_byteen),
	.rdat(vmsk_odat),
	.wdat(cpu_iowdata),
	.doe(vmsk_doe),
	.mbsel(vmsk_msel),
	.mask(vmsk_mask),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign uart_cs = (io_baddr == 16'h0A00) | (io_baddr == 16'h0A02);

// 0x0A08: enables the IRQ of the serial port if one of bits 2:0 is on
always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn)
		serint_en <= 1'b0;
	else if(io_baddr == 16'h0A08 && io_wr)
		serint_en <= (io_dbus[2:0] != 3'b000);
end

e8251 uart (
	.WRn(~io_wr),
	.RDn(~io_rd),
	.C_Dn(io_baddr[1]),
	.CSn(~uart_cs),
	.DATIN(io_dbus[7:0]),
	.DATOUT(uart_odat),
	.DATOE(uart_doe),
	.INTn(uart_intn),
	.TXD(),
	.RxD(1'b1),
	.DSRn(1'b1),
	.DTRn(),
	.RTSn(),
	.CTSn(1'b1),
	.TxRDY(),
	.TxEMP(),
	.RxRDY(),
	.TxCn(1'b1),
	.RxCn(1'b1),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign nmim_cs = (io_baddr == 16'h0028);

nmimskr nmsk (
	.cs(nmim_cs),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(nmim_odat),
	.wdat(io_dbus[7:0]),
	.doe(nmim_doe),
	.nmimsk(nmim_mask),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign pccs_cs = (io_baddr == 16'h048A);

iobin pccs (
	.cs(pccs_cs),
	.rd(io_rd),
	.odat(pccs_odat),
	.doe(pccs_doe),
	.in0(1'b0),
	.in1(1'b1),
	.in2(1'b1),
	.in3(1'b0),
	.in4(1'b0),
	.in5(1'b0),
	.in6(1'b0),
	.in7(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign rstc_cs = (io_baddr[15:2] == 14'b00000000001000);

resetcont rstc (
	.cs(rstc_cs),
	.addr(io_baddr[1]),
	.rd(io_rd),
	.wr(io_wr),
	.rdat(rstc_odat),
	.wdat(io_swdat[7:0]),
	.doe(rstc_doe),
	.shutdown(1'b0),
	.wrprot(rstc_wrprot),
	.poff0(),
	.poff2(),
	.rst(rstc_rst),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign spc_cs = (io_baddr == 16'h05EC);

assign wait_cs   = (io_baddr == 16'h05E0) | (io_baddr == 16'h05E2) | (io_baddr == 16'h05E6);
assign wait_doe  = wait_cs & io_rd;

// Expansion NMI registers (Databook tables I-3-43 and I-3-44). 0x05C0: BNMI
// (bit 3) masks the NMI of the expansion bus, written and read back. 0x05C2:
// BNMI (bit 3) says whether an NMI came from the expansion bus; with no
// expansion unit it always holds 0. Both were missing and read FFh, i.e. an
// expansion NMI pending. The undefined bits read 1, as an unhandled port.
reg nmi_bnmi;
always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn)                              nmi_bnmi <= 1'b0;
	else if(io_wr && io_baddr == 16'h05C0)    nmi_bnmi <= io_bwdat[3];
end
assign nmix_doe  = io_rd && (io_baddr == 16'h05C0 || io_baddr == 16'h05C2);
assign nmix_odat = (io_baddr == 16'h05C0) ? {4'hF, nmi_bnmi, 3'b111} : 8'hF7;
assign wait_odat = (io_baddr == 16'h05E6) ? vram_wait : mainram_wait;
assign fast_odat = ((mainram_wait == 8'd0) && (vram_wait < 8'd3)) ? 8'h01 : 8'h00;

always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn) begin
		mainram_wait <= 8'd0;
		vram_wait    <= 8'd0;
	end
	else if(io_wr) begin
		case(io_baddr)
			16'h05E0, 16'h05E2: mainram_wait <= io_bwdat;
			16'h05E6:           vram_wait    <= io_bwdat;
			16'h05EC: begin
				// FAST bit on: no waits; off: six on both (townsio.cpp:153-165)
				mainram_wait <= io_bwdat[0] ? 8'd0 : 8'd6;
				vram_wait    <= io_bwdat[0] ? 8'd0 : 8'd6;
			end
			default: ;
		endcase
	end
end

// 0xC34: word transfer of the SCSI interface is available from the UG on
// (scsi.cpp:576-581)
assign scsiw_doe = (io_baddr == 16'h0C34) & io_rd;

// 0x470: no high resolution (80h); 0x471: 01h from the MX on; 0x472/0x473 the
// address latch of the high resolution CRTC. The write of 0x473 is copied as
// the reference has it, "((data<<8)&0xff)", which always clears the high byte.
assign mxreg_cs   = (io_baddr[15:2] == 14'h011C);   // 0x470-0x473
assign mxreg_doe  = mxreg_cs & io_rd;
assign mxreg_odat = (io_baddr[1:0] == 2'd0) ? 8'h80 :
                    (io_baddr[1:0] == 2'd1) ? 8'h01 :
                    (io_baddr[1:0] == 2'd2) ? mx_latch[7:0] : mx_latch[15:8];

always @(posedge sysclk or negedge sysrstn) begin
	if(!sysrstn) mx_latch <= 16'd0;
	else if(io_wr && mxreg_cs) begin
		if(io_baddr[1:0] == 2'd2) mx_latch[7:0]  <= io_bwdat;
		if(io_baddr[1:0] == 2'd3) mx_latch[15:8] <= 8'h00;
	end
end

spcont spc (
	.cs(spc_cs),
	.rd(io_rd),
	.wr(io_wr),
	.rddat(spc_odat),
	.wrdat(io_bwdat),
	.doe(spc_doe),
	.HISPEED(),
	.HSPDEN(1'b1),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign spr_acs = (io_baddr == 16'h0450);
assign spr_dcs = (io_baddr == 16'h0452);

spreg spr (
	.acs(spr_acs),
	.dcs(spr_dcs),
	.rd(io_rd),
	.wr(io_wr),
	.rddat(spr_odat),
	.wrdat(io_bwdat),
	.doe(spr_doe),
	.spen(spr_spen),
	.spcount(spr_spcount),
	.hofs0(spr_hofs0),
	.vofs0(spr_vofs0),
	.hofs1(spr_hofs1),
	.vofs1(spr_vofs1),
	.disppage(spr_disppage),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign spr_busy     = spe_busy;
assign vid_sprdpage = spr_spen ? spe_dpage : spr_disppage[7];
// Port 0x5ED: the CPU clock of the machine in MHz. It is the speed the OSD
// chose for the cpu_throttle, not the FPGA clock (it read 25 or 33 with the
// old clock selector).
assign freq_bin     = (cpu_speed == 3'd1) ? 7'd33 :
                      (cpu_speed == 3'd2) ? 7'd25 :
                      (cpu_speed == 3'd3) ? 7'd20 :
                      (cpu_speed == 3'd4) ? 7'd16 : 7'd66;
assign freq_cs      = (io_baddr == 16'h05ED);

iobin freq (
	.cs(freq_cs),
	.rd(io_rd),
	.odat(freq_odat),
	.doe(freq_doe),
	.in0(freq_bin[0]),
	.in1(freq_bin[1]),
	.in2(freq_bin[2]),
	.in3(freq_bin[3]),
	.in4(freq_bin[4]),
	.in5(freq_bin[5]),
	.in6(freq_bin[6]),
	.in7(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign pcmcr_cs = (io_swaddr == 16'h0490);

pcmcreg pcmcr (
	.cs(pcmcr_cs),
	.rd(io_rd),
	.wr(io_wr),
	.ben(io_byteen[1:0]),
	.rdat(pcmcr_odat),
	.wdat(io_swdat),
	.doe(pcmcr_doe),
	.bank(),
	.\reg (),
	.ver4(1'b1),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign sndr_cs = (io_baddr[15:5] == {8'h04, 3'b111});

sndreg sndr (
	.cs(sndr_cs),
	.addr(io_baddr[4:2]),
	.rd(io_rd),
	.wr(io_wr),
	.byteen(io_byteen),
	.rddat(sndr_rdat),
	.wrdat(io_dbus),
	.doe(sndr_doe),
	.vol00(),
	.vol01(),
	.vol02(),
	.vol03(),
	.vol10(),
	.vol11(),
	.vol12(),
	.vol13(),
	.cdvolL(cdvol_l),
	.cdvolR(cdvol_r),
	.adsmplin('0),
	.adsflag(1'b0),
	.fiford(),
	.fifoclr(),
	.intfm(~opn_intn),
	.intpcm(pcm_int),
	.intpcmmsk(pcm_intmsk),
	.intpcmrq(pcm_intrq),
	.intpcmclr(pcm_intclr),
	.ledoff(snd_audon),
	.mute(snd_mute),
	.chin(pcm_chsel),
	.env(pcm_env),
	.panL(pcm_panL),
	.panR(pcm_panR),
	.FD(pcm_fd),
	.LS(pcm_ls),
	.ST(pcm_st),
	.CHON(pcm_chon),
	.BNKSEL(pcm_rambnk),
	.PCMON(pcm_on),
	.stld(pcm_stld),
	.clk(sysclk),
	.rstn(sysrstn)
);
pcm5c68 pcmu (
	.pcmon(pcm_on),
	.chsel(pcm_chsel),
	.chon(pcm_chon),
	.env(pcm_env),
	.panL(pcm_panL),
	.panR(pcm_panR),
	.FD(pcm_fd),
	.LS(pcm_ls),
	.ST(pcm_st),
	.intmsk(pcm_intmsk),
	.intrq(pcm_intrq),
	.intclr(pcm_intclr),
	.\int (pcm_int),
	.ramaddr(pcm_ramaddr),
	.ramrd(pcm_rd),
	.ramdata(pcm_ramdata),
	.ramrval(pcm_rdval),
	.sndoutL(pcm_sndL),
	.sndoutR(pcm_sndR),
	.stld(pcm_stld),
	.pcmsft(pcm_sft),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign sdr_pcmaddr = {RAM_SND[RAMAWIDTH-1:15], pcm_ramaddr[15:1]};
assign pcm_ramdata = !pcm_ramaddr[0] ? sdr_pcmrdata[7:0] : sdr_pcmrdata[15:8];

// PCM sample reads through the SND port of sdrc_towns2. pcm5c68 raises ramrd
// and holds it until it sees ramrval; the job port takes a job on EVERY cycle
// the request is high and answers with a one-cycle pulse. With the original
// controller, wired straight, each sample read cost 3 to 6 SDRAM jobs, and
// while the request stayed high the SND and SUB ports alternated and kept
// the CPU port out for up to 72000 cycles (measured on a bench).
// The bridge: one job per rising edge of the request, the done held until
// the request drops. The data (sdr_pcmrdata) is a register of sdrc_job that
// keeps the last word of the port until the next SND read.
reg pcm_rd_d, pcm_rdval_hold;
always @(posedge ramclk or negedge ramrstn) begin
	if(!ramrstn) begin
		pcm_rd_d       <= 1'b0;
		pcm_rdval_hold <= 1'b0;
	end
	else begin
		pcm_rd_d <= pcm_rd;
		if(pcm_rdval_pulse) pcm_rdval_hold <= 1'b1;
		else if(!pcm_rd)    pcm_rdval_hold <= 1'b0;
	end
end
assign pcm_rd_req = pcm_rd & ~pcm_rd_d;
assign pcm_rdval  = pcm_rdval_hold;

sftgen #(.maxlen(div_pcm)) pcmsft (
	.len(s_divpcm),
	.sft(pcm_sft),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign cm3_cs   = (io_baddr == 16'h0024);

iobin cm3 (
	.cs(cm3_cs),
	.rd(io_rd),
	.odat(cm3_odat),
	.doe(cm3_doe),
	.in0(1'b1),
	.in1(1'b1),
	.in2(1'b1),
	.in3(1'b0),
	.in4(1'b0),
	.in5(1'b0),
	.in6(1'b0),
	.in7(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign vsnc_cs  = (io_baddr == 16'hFDA0);

iobin vsnc (
	.cs(vsnc_cs),
	.rd(io_rd),
	.odat(vsnc_odat),
	.doe(vsnc_doe),
	.in0(vid_VS),
	.in1(vid_HS),
	.in2(1'b0),
	.in3(1'b0),
	.in4(1'b0),
	.in5(1'b0),
	.in6(1'b0),
	.in7(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign vlayw_cs = (io_baddr == 16'hFDA0);

iobout #(.RSTVAL('h0F)) vlayw (
	.cs(vlayw_cs),
	.wr(io_wr),
	.indat(io_dbus[7:0]),
	.out0(vlayval[0]),
	.out1(vlayval[1]),
	.out2(vlayval[2]),
	.out3(vlayval[3]),
	.out4(),
	.out5(),
	.out6(),
	.out7(),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign vlayr_cs = (io_baddr == 16'hFDA2);

iobin vrayr (
	.cs(vlayr_cs),
	.rd(io_rd),
	.odat(vlayr_odat),
	.doe(vlayr_doe),
	.in0(vlayval[0]),
	.in1(vlayval[1]),
	.in2(vlayval[2]),
	.in3(vlayval[3]),
	.in4(1'b0),
	.in5(1'b0),
	.in6(1'b0),
	.in7(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

assign prn_cs = (io_baddr[15:4] == 12'h080) & !io_baddr[3];

printerif prif (
	.cs(prn_cs),
	.addr(io_baddr[2:1]),
	.rd(io_rd),
	.wr(io_wr),
	.wrdat(io_bwdat),
	.rddat(prn_odat),
	.doe(prn_doe),
	.drq(prn_drq),
	.dack(prn_dack),
	.tc(prn_tc),
	.\int (prn_int),
	.pstb(),
	.pd(),
	.ack(1'b0),
	.busy(1'b0),
	.pe(1'b0),
	.slct(1'b0),
	.rinf('0),
	.pow(1'b0),
	.inprm(),
	.exprm(),
	.fault(1'b0),
	.fuse(1'b0),
	.thsn(1'b0),
	.clk(sysclk),
	.rstn(sysrstn)
);

endmodule
