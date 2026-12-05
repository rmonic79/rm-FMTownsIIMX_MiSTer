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
// memorymap -- decoding of the CPU addresses and routing to SDRAM,
// sprite/CVRAM, IO-CVRAM and CMOS. From the original VHDL.
//
// The 25 selectors of the original enum are localparams; the chains of
// "when memsel=sel_X" stay one by one, in the same priority order as the
// original, because the order IS the specification: the first true condition
// wins, and changing it changes the memory map.
//
// The address constants were generated from the address package of the
// original (mem_addr_pkg_MiSTer), not copied by hand. That package is not
// part of this core: the constants are kept here.
//
// Ports identical to the original.
//============================================================================

module memorymap #(
	parameter ADDRWIDTH = 23
)
(
	input  [31:2] cpuaddr,
	input   [2:0] cpublen,
	input   [3:0] cpubyteen,
	input         cpurd,
	input         cpuwr,
	input  [31:0] cpuwdat,
	output [31:0] cpurdat,
	output        cpurval,
	output        cpuwait,

	input         a20en,
	input         rbooten,
	input         rviden,
	input         rdicen,
	input   [3:0] rdicsel,
	input         wpagesel,
	input   [3:0] wplanesel,
	input         rpagesel,
	input   [1:0] rplanesel,
	input         ankcgsel,
	input   [3:0] vrammsel,
	input  [31:0] vrammsk,
	input   [3:0] pcmbank,
	// main RAM in MB (TOWNSMiSTer: the OSD choice taken at reset); the window
	// above 1 MB ends there, as Tsugaru's main RAM (towns.cpp:1356-1373)
	input   [4:0] ram_mb,

	output [ADDRWIDTH-1:0] sdraddr,
	output          [2:0]  sdrblen,
	output          [3:0]  sdrbyteen,
	output                 sdrrd,
	output                 sdrwr,
	output                 sdrrvrd,
	output                 sdrrvwr,
	output          [1:0]  sdrrvrsel,
	output          [3:0]  sdrrvwsel,
	input          [31:0]  sdrrdat,
	output         [31:0]  sdrwdat,
	input                  sdrrval,
	input                  sdrwait,

	output [14:0] spraddr,
	output  [2:0] sprblen,
	output  [3:0] sprbyteen,
	output        sprrd,
	output        sprwr,
	input  [31:0] sprrdat,
	output [31:0] sprwdat,
	input         sprrval,
	input         sprwait,

	output [10:0] cmosaddr,
	output  [2:0] cmosblen,
	output  [3:0] cmosbyteen,
	output        cmosrd,
	output        cmoswr,
	input  [31:0] cmosrdat,
	output [31:0] cmoswdat,
	input         cmosrval,
	input         cmoswait,

	output  [4:0] iocvraddr,
	output  [2:0] iocvrblen,
	output  [3:0] iocvrbyteen,
	output        iocvrrd,
	output        iocvrwr,
	input  [31:0] iocvrrdat,
	output [31:0] iocvrwdat,
	input         iocvrrval,
	input         iocvrwait,

	output        cvwrote,

	input         vidPmode,
	output reg    vidrmode,
	// 'cacheen' of the original is gone: its top did not connect it, so it was
	// an output computed and never read.

	// WRPROT of 0x0020 (Databook table I-3-35): write-protects the NMI vector,
	// the four bytes at physical 0x8 (real mode vector of INT 2). 0 at power-on
	// and system reset.
	input         nmiwp,

	input         clk,
	input         rstn
);

	//------------------------------------------------------------------------
	// Constants generated from the VHDL package
	//------------------------------------------------------------------------
	localparam [27:0] RAM_ROMSTART = 28'h0000000;
	localparam [27:0] RAM_DOS = 28'h0000000;
	localparam [27:0] RAM_DIC = 28'h0040000;
	localparam [27:0] RAM_FNT = 28'h0080000;
	localparam [27:0] RAM_ANK8 = 28'h009E800;
	localparam [27:0] RAM_ANK16 = 28'h009EC00;
	localparam [27:0] RAM_F20 = 28'h00A0000;
	localparam [27:0] RAM_SYS = 28'h00E0000;
	localparam [27:0] RAM_BOOT = 28'h00FC000;
	localparam [27:0] RAM_VRAM0 = 28'h0100000;
	localparam [27:0] RAM_VRAM0P0 = 28'h0100000;
	localparam [27:0] RAM_VRAM0P1 = 28'h0110000;
	localparam [27:0] RAM_VRAM1 = 28'h0120000;
	localparam [27:0] RAM_VRAM1P0 = 28'h0120000;
	localparam [27:0] RAM_VRAM1P1 = 28'h0130000;
	localparam [27:0] RAM_VRAMEND = 28'h0140000;
	localparam [27:0] RAM_SND = 28'h0140000;
	localparam [27:0] RAM_CVRAM = 28'h0150000;
	localparam [27:0] RAM_KVRAM = 28'h0152000;
	localparam [27:0] RAM_MAIN = 28'h0200000;
	localparam [31:0] ADDR_MRAM = 32'h00000000;
	localparam [31:0] WIDTH_MRAM = 32'h000C0000;
	localparam [31:0] WIDTH_RAM = 32'h00100000;
	localparam [31:0] ADDR_UMB = 32'h000C0000;
	localparam [31:0] WIDTH_UMB = 32'h00040000;
	localparam [31:0] ADDR_RVRAM = 32'h000C0000;
	localparam [31:0] WIDTH_RVRAM = 32'h00008000;
	localparam [31:0] ADDR_CVRAM = 32'h000C8000;
	localparam [31:0] WIDTH_CVRAM = 32'h00001000;
	localparam [31:0] WIDTH_CVRAMres = 32'h00008000;
	localparam [31:0] ADDR_IOCVRAM = 32'h000CFF80;
	localparam [31:0] WIDTH_IOCVRAM = 32'h00000080;
	localparam [31:0] ADDR_KVRAM = 32'h000CA000;
	localparam [31:0] WIDTH_KVRAM = 32'h00001000;
	localparam [31:0] ADDR_ANKCG8 = 32'h000CA000;
	localparam [31:0] WIDTH_ANKCG8 = 32'h00000800;
	localparam [31:0] ADDR_ANKCG16 = 32'h000CB000;
	localparam [31:0] WIDTH_ANKCG16 = 32'h00001000;
	localparam [31:0] ADDR_RDIC = 32'h000D0000;
	localparam [31:0] WIDTH_RDIC = 32'h00008000;
	localparam [31:0] ADDR_RGAIJ = 32'h000D8000;
	localparam [31:0] WIDTH_RGAIJ = 32'h00002000;
	localparam [31:0] ADDR_BOOT = 32'h000F8000;
	localparam [31:0] WIDTH_BOOT = 32'h00008000;
	localparam [31:0] ADDR_XRAM = 32'h00100000;
	localparam [31:0] WIDTH_HMA = 32'h0000FFF0;
	localparam [31:0] WIDTH_XRAM = 32'h01B00000;
	localparam [31:0] ADDR_VRAM0 = 32'h80000000;
	localparam [31:0] WIDTH_VRAM0 = 32'h00040000;
	localparam [31:0] ADDR_VRAM1 = 32'h80040000;
	localparam [31:0] WIDTH_VRAM1 = 32'h00040000;
	localparam [31:0] ADDR_VRAM2 = 32'h80100000;
	localparam [31:0] WIDTH_VRAM2 = 32'h00080000;
	localparam [31:0] ADDR_SPRITE = 32'h81000000;
	localparam [31:0] WIDTH_SPRITE = 32'h00020000;
	localparam [31:0] ADDR_DOS = 32'hC2000000;
	localparam [31:0] WIDTH_DOS = 32'h00080000;
	localparam [31:0] ADDR_DIC = 32'hC2080000;
	localparam [31:0] WIDTH_DIC = 32'h00080000;
	localparam [31:0] ADDR_FNT = 32'hC2100000;
	localparam [31:0] WIDTH_FNT = 32'h00040000;
	localparam [31:0] ADDR_CMOS = 32'hC2140000;
	localparam [31:0] WIDTH_CMOS = 32'h00020000;
	localparam [31:0] ADDR_F20 = 32'hC2180000;
	localparam [31:0] WIDTH_F20 = 32'h00080000;
	localparam [31:0] ADDR_PCMWIN = 32'hC2200000;
	localparam [31:0] WIDTH_PCMWIN = 32'h00001000;
	localparam [31:0] ADDR_SYS = 32'hFFFC0000;
	localparam [31:0] WIDTH_SYS = 32'h00040000;
	localparam [7:0] MEMSIZE = 8'h1C;

	//------------------------------------------------------------------------
	// Selectors
	//------------------------------------------------------------------------
	localparam [4:0] SEL_MRAM     = 5'd0,  SEL_UMB      = 5'd1,  SEL_RVRAM   = 5'd2,
	                 SEL_CVRAM    = 5'd3,  SEL_KVRAM    = 5'd4,  SEL_CVRAMRES= 5'd5,
	                 SEL_IOCVRAM  = 5'd6,  SEL_RDIC     = 5'd7,  SEL_RGAIJ   = 5'd8,
	                 SEL_BOOT     = 5'd9,  SEL_XRAM     = 5'd10, SEL_VRAM0   = 5'd11,
	                 SEL_VRAM1    = 5'd12, SEL_VRAM2    = 5'd13, SEL_SPRITE  = 5'd14,
	                 SEL_ANK8     = 5'd15, SEL_ANK16    = 5'd16, SEL_DOS     = 5'd17,
	                 SEL_DIC      = 5'd18, SEL_FNT      = 5'd19, SEL_CMOS    = 5'd20,
	                 SEL_F20      = 5'd21, SEL_SYS      = 5'd22, SEL_PCM     = 5'd23,
	                 SEL_OTHER    = 5'd24;

	//------------------------------------------------------------------------
	// A20 mask. a20reset starts high and drops at the first access to the BOOT
	// ROM, as in the original.
	//------------------------------------------------------------------------
	reg a20reset;
	wire a20emod = a20reset | a20en;
	wire [31:0] cpuaddrf = a20emod ? {cpuaddr, 2'b00}
	                               : {cpuaddr[31:21], 1'b0, cpuaddr[19:2], 2'b00};

	reg [4:0] memsel;

	always @(posedge clk or negedge rstn) begin
		if(!rstn)                   a20reset <= 1'b1;
		else if(memsel == SEL_BOOT) a20reset <= 1'b0;
	end

	//------------------------------------------------------------------------
	// Decoding: the FIRST true condition wins, as the when/else chain
	//------------------------------------------------------------------------
	// ADDR_MRAM is 0, so "cpuaddrf >= ADDR_MRAM" is always true: it is so in
	// the original too, where the condition is written the same. It is kept so
	// as not to alter the form of the chain, which is the specification.
	/* verilator lint_off UNSIGNED */
	always @(*) begin
		if      (cpuaddrf >= ADDR_RVRAM   && cpuaddrf < (ADDR_RVRAM   + WIDTH_RVRAM)   && rviden) memsel = SEL_RVRAM;
		else if (cpuaddrf >= ADDR_IOCVRAM && cpuaddrf < (ADDR_IOCVRAM + WIDTH_IOCVRAM) && rviden) memsel = SEL_IOCVRAM;
		else if (cpuaddrf >= ADDR_ANKCG8  && cpuaddrf < (ADDR_ANKCG8  + WIDTH_ANKCG8)  && rviden && ankcgsel) memsel = SEL_ANK8;
		else if (cpuaddrf >= ADDR_ANKCG16 && cpuaddrf < (ADDR_ANKCG16 + WIDTH_ANKCG16) && rviden && ankcgsel) memsel = SEL_ANK16;
		else if (cpuaddrf >= ADDR_CVRAM   && cpuaddrf < (ADDR_CVRAM   + WIDTH_CVRAM)   && rviden) memsel = SEL_CVRAM;
		else if (cpuaddrf >= ADDR_KVRAM   && cpuaddrf < (ADDR_KVRAM   + WIDTH_KVRAM)   && rviden) memsel = SEL_KVRAM;
		else if (cpuaddrf >= ADDR_CVRAM   && cpuaddrf < (ADDR_CVRAM   + WIDTH_CVRAMres)&& rviden) memsel = SEL_CVRAMRES;
		else if (cpuaddrf >= ADDR_RDIC    && cpuaddrf < (ADDR_RDIC    + WIDTH_RDIC)    && rdicen && rviden) memsel = SEL_RDIC;
		else if (cpuaddrf >= ADDR_RGAIJ   && cpuaddrf < (ADDR_RGAIJ   + WIDTH_RGAIJ)   && rdicen && rviden) memsel = SEL_RGAIJ;
		else if (cpuaddrf >= ADDR_BOOT    && cpuaddrf < (ADDR_BOOT    + WIDTH_BOOT)    && rbooten) memsel = SEL_BOOT;
		else if (cpuaddrf >= ADDR_MRAM    && cpuaddrf < (ADDR_MRAM    + WIDTH_MRAM))   memsel = SEL_MRAM;
		else if (cpuaddrf >= ADDR_UMB     && cpuaddrf < (ADDR_UMB     + WIDTH_UMB))    memsel = SEL_UMB;
		else if (cpuaddrf >= ADDR_XRAM    && cpuaddrf < {7'd0, ram_mb, 20'h00000})   memsel = SEL_XRAM;
		else if (cpuaddrf >= ADDR_VRAM0   && cpuaddrf < (ADDR_VRAM0   + WIDTH_VRAM0))  memsel = SEL_VRAM0;
		else if (cpuaddrf >= ADDR_VRAM1   && cpuaddrf < (ADDR_VRAM1   + WIDTH_VRAM1))  memsel = SEL_VRAM1;
		else if (cpuaddrf >= ADDR_VRAM2   && cpuaddrf < (ADDR_VRAM2   + WIDTH_VRAM2))  memsel = SEL_VRAM2;
		else if (cpuaddrf >= ADDR_SPRITE  && cpuaddrf < (ADDR_SPRITE  + WIDTH_SPRITE)) memsel = SEL_SPRITE;
		else if (cpuaddrf >= ADDR_DOS     && cpuaddrf < (ADDR_DOS     + WIDTH_DOS))    memsel = SEL_DOS;
		else if (cpuaddrf >= ADDR_DIC     && cpuaddrf < (ADDR_DIC     + WIDTH_DIC))    memsel = SEL_DIC;
		else if (cpuaddrf >= ADDR_FNT     && cpuaddrf < (ADDR_FNT     + WIDTH_FNT))    memsel = SEL_FNT;
		else if (cpuaddrf >= ADDR_CMOS    && cpuaddrf < (ADDR_CMOS    + WIDTH_CMOS))   memsel = SEL_CMOS;
		else if (cpuaddrf >= ADDR_F20     && cpuaddrf < (ADDR_F20     + WIDTH_F20))    memsel = SEL_F20;
		else if (cpuaddrf >= ADDR_PCMWIN  && cpuaddrf < (ADDR_PCMWIN  + WIDTH_PCMWIN)) memsel = SEL_PCM;
		else if (cpuaddrf >= ADDR_SYS)                                                 memsel = SEL_SYS;
		else                                                                           memsel = SEL_OTHER;
	end
	/* verilator lint_on UNSIGNED */

	//------------------------------------------------------------------------
	// SDRAM
	//------------------------------------------------------------------------
	assign sdraddr =
		(memsel == SEL_RDIC)  ? {RAM_DIC[ADDRWIDTH:18], rdicsel, cpuaddrf[14:2]} :
		(memsel == SEL_BOOT)  ? {RAM_BOOT[ADDRWIDTH:14], cpuaddrf[14:2]} :
		(memsel == SEL_MRAM)  ? (RAM_MAIN[ADDRWIDTH:1] + cpuaddrf[ADDRWIDTH+1:2]) :
		(memsel == SEL_UMB)   ? (RAM_MAIN[ADDRWIDTH:1] + cpuaddrf[ADDRWIDTH+1:2]) :
		(memsel == SEL_XRAM)  ? (RAM_MAIN[ADDRWIDTH:1] + cpuaddrf[ADDRWIDTH+1:2]) :
		(memsel == SEL_RVRAM && cpuwr) ? {RAM_VRAM0[ADDRWIDTH:17], wpagesel, cpuaddrf[14:2], 2'b00} :
		(memsel == SEL_RVRAM) ? {RAM_VRAM0[ADDRWIDTH:17], rpagesel, cpuaddrf[14:2], 2'b00} :
		(memsel == SEL_VRAM0) ? {RAM_VRAM0[ADDRWIDTH:17], cpuaddrf[17:2]} :
		(memsel == SEL_VRAM1) ? {RAM_VRAM1[ADDRWIDTH:17], cpuaddrf[17:2]} :
		(memsel == SEL_VRAM2) ? {RAM_VRAM0[ADDRWIDTH:18], cpuaddrf[18:2]} :
		(memsel == SEL_ANK8)  ? {RAM_ANK8[ADDRWIDTH:10], cpuaddrf[10:2]} :
		(memsel == SEL_ANK16) ? {RAM_ANK16[ADDRWIDTH:10], cpuaddrf[10:2]} :
		(memsel == SEL_DOS)   ? {RAM_DOS[ADDRWIDTH:18], cpuaddrf[18:2]} :
		(memsel == SEL_DIC)   ? {RAM_DIC[ADDRWIDTH:18], cpuaddrf[18:2]} :
		(memsel == SEL_FNT)   ? {RAM_FNT[ADDRWIDTH:17], cpuaddrf[17:2]} :
		(memsel == SEL_F20)   ? {RAM_F20[ADDRWIDTH:18], cpuaddrf[18:2]} :
		(memsel == SEL_SYS)   ? {RAM_SYS[ADDRWIDTH:17], cpuaddrf[17:2]} :
		(memsel == SEL_PCM)   ? {RAM_SND[ADDRWIDTH:15], pcmbank, cpuaddrf[11:2]} :
		                        {ADDRWIDTH{1'b1}};

	wire sdr_sel_blen = (memsel==SEL_RDIC) |(memsel==SEL_BOOT) |(memsel==SEL_MRAM) |
	                    (memsel==SEL_UMB)  |(memsel==SEL_RVRAM)|(memsel==SEL_XRAM) |
	                    (memsel==SEL_VRAM0)|(memsel==SEL_VRAM1)|(memsel==SEL_VRAM2)|
	                    (memsel==SEL_ANK8) |(memsel==SEL_ANK16)|(memsel==SEL_DOS)  |
	                    (memsel==SEL_DIC)  |(memsel==SEL_FNT)  |(memsel==SEL_F20)  |
	                    (memsel==SEL_PCM)  |(memsel==SEL_SYS);
	assign sdrblen = sdr_sel_blen ? cpublen : 3'b000;

	// byteen: on the VRAMs it goes through masked by vrammsel, as in the original
	assign sdrbyteen =
		((memsel==SEL_VRAM0)|(memsel==SEL_VRAM1)|(memsel==SEL_VRAM2)) ? (cpubyteen & vrammsel) :
		sdr_sel_blen ? cpubyteen : 4'b0000;

	wire sdr_sel_rd = (memsel==SEL_RDIC) |(memsel==SEL_BOOT) |(memsel==SEL_MRAM) |
	                  (memsel==SEL_UMB)  |(memsel==SEL_XRAM) |(memsel==SEL_VRAM0)|
	                  (memsel==SEL_VRAM1)|(memsel==SEL_VRAM2)|(memsel==SEL_ANK8) |
	                  (memsel==SEL_ANK16)|(memsel==SEL_DOS)  |(memsel==SEL_DIC)  |
	                  (memsel==SEL_FNT)  |(memsel==SEL_F20)  |(memsel==SEL_PCM)  |
	                  (memsel==SEL_SYS);
	assign sdrrd = sdr_sel_rd ? cpurd : 1'b0;

	// write: NOT to ROM, ANK, DOS, DIC, SYS, BOOT, RDIC (as the original, where
	// those lines are commented out)
	wire sdr_sel_wr = (memsel==SEL_MRAM) |(memsel==SEL_UMB)  |(memsel==SEL_XRAM) |
	                  (memsel==SEL_VRAM0)|(memsel==SEL_VRAM1)|(memsel==SEL_VRAM2)|
	                  (memsel==SEL_FNT)  |(memsel==SEL_F20)  |(memsel==SEL_PCM);
	wire nmivec  = (memsel == SEL_MRAM) && (cpuaddrf[31:2] == 30'd2);
	assign sdrwr = (sdr_sel_wr && !(nmiwp && nmivec)) ? cpuwr : 1'b0;

	assign sdrwdat = ((memsel==SEL_VRAM0)|(memsel==SEL_VRAM1)|(memsel==SEL_VRAM2))
	                 ? (cpuwdat & vrammsk) : cpuwdat;

	assign sdrrvwr   = (memsel == SEL_RVRAM) ? cpuwr : 1'b0;
	assign sdrrvrd   = (memsel == SEL_RVRAM) ? cpurd : 1'b0;
	assign sdrrvrsel = rplanesel;
	assign sdrrvwsel = wplanesel;

	//------------------------------------------------------------------------
	// Sprite / CVRAM
	//------------------------------------------------------------------------
	wire spr_cv = (memsel==SEL_CVRAM)|(memsel==SEL_KVRAM)|(memsel==SEL_CVRAMRES);
	wire spr_any = spr_cv | (memsel==SEL_SPRITE);

	assign spraddr   = spr_cv ? {2'b00, cpuaddrf[14:2]} : cpuaddrf[16:2];
	assign sprblen   = spr_any ? cpublen   : 3'b000;
	assign sprbyteen = spr_any ? cpubyteen : 4'b0000;
	// The strobes are hidden while memcont_sdrc holds the master (sdrwait).
	// sdrwait is global (see cpuwait below), so an access to this target that
	// follows a write to the SDRAM is held by the CPU for as long as
	// memcont_sdrc is busy; the sprite RAM has no wait of its own and executed
	// the held request again at every cycle: a held write burst put its beats
	// at the wrong dwords, a held read burst restarted from its first word at
	// every cycle. Reproduced on the bench of the memory path (Verilator) with
	// the real PATRAM: 3942 bytes read back wrong with CPU traffic alone, none
	// when every access to the sprite RAM starts with the bus side idle. Now the
	// target sees a beat only in the cycle in which the master advances. The
	// DMA is not affected: it gets the bus only after busbusy has seen the bus
	// side idle, so sdrwait is low on its pulses.
	assign sprrd     = spr_any ? (cpurd & ~sdrwait) : 1'b0;
	assign sprwr     = spr_any ? (cpuwr & ~sdrwait) : 1'b0;
	assign sprwdat   = cpuwdat;

	//------------------------------------------------------------------------
	// IO-CVRAM
	//------------------------------------------------------------------------
	// Strobes hidden while memcont_sdrc holds the master (sdrwait), as for the
	// sprite RAM above. A read of these registers that follows a write to the
	// SDRAM is held by the CPU for as long as memcont_sdrc is busy, and the
	// target answered it at once: the rval came BEFORE the master was let
	// through. A CPU that takes readdatavalid in any cycle would not mind, and
	// would drop the read at the last beat; the z486 counts a response only in
	// or after the cycle its request is accepted (memory.sv, direct_rd_resp_now),
	// so the answer was lost, the read stayed up and the target ran it again at
	// every cycle. rkanjcg advances its row on every read of 0xCFF97: the
	// boot ROM draws its characters with 0xCFF96/0xCFF97 right after a VRAM
	// write (FFFE1FAC-FFFE1FBB), and the glyphs came out as a dot. Now the
	// target sees the access only in the cycle in which the master advances.
	assign iocvraddr   = cpuaddrf[6:2];
	assign iocvrblen   = (memsel==SEL_IOCVRAM) ? cpublen   : 3'b000;
	assign iocvrbyteen = (memsel==SEL_IOCVRAM) ? cpubyteen : 4'b0000;
	assign iocvrrd     = (memsel==SEL_IOCVRAM) ? (cpurd & ~sdrwait) : 1'b0;
	assign iocvrwr     = (memsel==SEL_IOCVRAM) ? (cpuwr & ~sdrwait) : 1'b0;
	assign iocvrwdat   = cpuwdat;

	//------------------------------------------------------------------------
	// CMOS (and the GAIJ window, which the original sends here)
	//------------------------------------------------------------------------
	wire cmos_any = (memsel==SEL_CMOS) | (memsel==SEL_RGAIJ);
	assign cmosaddr   = cpuaddrf[12:2];
	assign cmosblen   = cmos_any ? cpublen : 3'b000;
	// The FMR window at 0xD8000-0xD9FFF (learning/backup RAM, byte access only,
	// Databook memory map note 4) is the same CMOS as 0xC2140000: Tsugaru
	// stores to CMOSRAM[addr-0xD8000] (memaccess.cpp:447-452). Its byte enables
	// were forced to zero here, so every write through it was dropped -- the
	// user dictionary of the input method (T_OAK2, run first by CONTROL.EXE)
	// lives there.
	assign cmosbyteen = cmos_any ? cpubyteen : 4'b0000;
	// hidden while memcont_sdrc holds the master, as the I/O-CVRAM above
	assign cmosrd     = cmos_any ? (cpurd & ~sdrwait) : 1'b0;
	assign cmoswr     = cmos_any ? (cpuwr & ~sdrwait) : 1'b0;
	assign cmoswdat   = cpuwdat;

	//------------------------------------------------------------------------
	// Return path to the CPU
	//------------------------------------------------------------------------
	reg        other_rval;
	reg  [2:0] other_blen;

	assign cpurdat = spr_any            ? sprrdat   :
	                 (memsel==SEL_IOCVRAM) ? iocvrrdat :
	                 cmos_any           ? cmosrdat  :
	                 (memsel==SEL_OTHER)? 32'hFFFFFFFF : sdrrdat;

	assign cpurval = spr_any            ? sprrval   :
	                 (memsel==SEL_IOCVRAM) ? iocvrrval :
	                 cmos_any           ? cmosrval  :
	                 (memsel==SEL_OTHER)? other_rval : sdrrval;

	// WAIT TOWARDS THE MASTER.
	// It used to be the OR of the four waits. memcont_sdrc takes a write beat
	// on every cycle in which bus_wr is high while it is idle or receiving
	// (BST_IDLE/BST_WRECV), and its memory side starts a read whenever it is
	// idle and bus_rd is high: both assume that the master is NOT being held
	// back in that cycle. That holds for sdrwait (memcont_sdrc is busy then and
	// looks at nothing) and for the DMA (the mux of the top hides the CPU), but
	// not for the waits of the other targets. rkanjcg keeps mwait up for the
	// whole SDRAM job that follows a write to the kanji RAM, also when the
	// write came from the I/O ports 0xFF96/0xFF97 (rkanjcg.sv, ST_WRITE_IO). A
	// CPU access to the RAM falling in that window was held by the CPU and
	// taken by the bus side again at every cycle: the write beat was replicated
	// over the following dwords, and a held read started a second read whose
	// result was handed to the NEXT transaction. Reproduced on the Verilator
	// bench of the memory path (kanji wait raised between two CPU operations):
	// 49448 bytes read back wrong out of 2.7 million; none without that wait.
	// Now a target holds the master only while it is the one addressed.
	// sdrwait stays global: whatever the master does next has to queue behind
	// memcont_sdrc, which is what busbusy and the DMA arbiter rely on, and
	// memcont_sdrc ignores its inputs while it is busy.
	assign cpuwait = sdrwait
	               | (spr_any                 & sprwait)
	               | ((memsel == SEL_IOCVRAM) & iocvrwait)
	               | (cmos_any                & cmoswait);

	// access to an unmapped area: a fake answer, as many cycles as the burst
	// asks for, otherwise the CPU would wait for ever
	always @(posedge clk or negedge rstn) begin
		if(!rstn) begin
			other_rval <= 1'b0;
			other_blen <= 3'b001;
		end
		else begin
			other_rval <= 1'b0;
			// answered only when the master advances, as the targets above
			if(memsel == SEL_OTHER && cpurd && !sdrwait) begin
				other_blen <= cpublen;
				other_rval <= 1'b1;
			end
			else if(other_blen != 3'b001) begin
				other_blen <= other_blen - 3'd1;
				other_rval <= 1'b1;
			end
		end
	end

	always @(posedge clk or negedge rstn) begin
		if(!rstn) vidrmode <= 1'b1;
		else begin
			if(!vidPmode)                                          vidrmode <= 1'b0;
			else if(memsel == SEL_RVRAM && (cpurd | cpuwr))        vidrmode <= 1'b1;
			else if(memsel == SEL_VRAM0 && (cpurd | cpuwr))        vidrmode <= 1'b0;
		end
	end

	assign cvwrote = ((memsel==SEL_CVRAM) | (memsel==SEL_KVRAM)) & cpuwr;

endmodule
