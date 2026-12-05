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
// sdrc_towns2 -- the SDRAM controller of the core (rmSdram, sdrc) with its
// ports.
//
// The job ports of the core (video, sound, CPU, KCG, sprite), plus the bus
// side (the bus_* ports, as memorymap and the ROM loader drive them):
// memcont_sdrc puts it straight on a port of sdrc, with no job and no
// handshake between (rtl/towns/memcont_sdrc.sv). The CPU job port stays for
// memclr, at power-up.
//
// Ports of sdrc (in a tie the lower index goes first):
//   0 VID  read, urgent while its job runs
//   1 SND  read, urgent while its job runs
//   2 BUS  read and write: the bus side (CPU, DMA, ROM loader)
//   3 CPU  write: job port of memclr (power-up and VRAM clear)
//   4 KCG  read and write
//   5 SUB  write: the sprite engine
// What a port never does is not built, in sdrc_job (HAS_RD/HAS_WR) and in
// sdrc (RD_PORTS/WR_PORTS/URG_PORTS).
//============================================================================
module sdrc_towns2 #(
	parameter int ADRWIDTH = 24,
	parameter int COLSIZE  = 9,
	parameter int CLKKHZ   = 66667,  // clock of this module, kHz
	parameter int REFTIME  = 8192,
	parameter int REFCYC   = 64000,
	parameter int MAP      = 1,
	parameter int CAP_H_FORCE = -1   // -1: sdrc computes the read capture edge (benches only)
)(
	output                   PMEMCKE,
	output                   PMEMCS_N,
	output                   PMEMRAS_N,
	output                   PMEMCAS_N,
	output                   PMEMWE_N,
	output                   PMEMUDQ,
	output                   PMEMLDQ,
	output                   PMEMBA1,
	output                   PMEMBA0,
	output            [12:0] PMEMADR,
	inout             [15:0] PMEMDAT,

	input  [ADRWIDTH-1:0]    CPUADR,
	input             [15:0] CPUWDAT,
	input                    CPUWR,
	input   [COLSIZE-1:0]    CPUBLEN,
	input              [1:0] CPUBSEL,
	output  [COLSIZE-1:0]    CPUBNUM,
	output                   CPUDONE,

	input  [ADRWIDTH-1:0]    SUBADR,
	input             [15:0] SUBWDAT,
	input                    SUBWR,
	input   [COLSIZE-1:0]    SUBBLEN,
	input              [1:0] SUBBSEL,
	output  [COLSIZE-1:0]    SUBBNUM,
	output                   SUBDONE,

	input  [ADRWIDTH-1:0]    KCGADR,
	input                    KCGRD,
	input                    KCGWR,
	input              [1:0] KCGBSEL,
	output            [15:0] KCGRDAT,
	input             [15:0] KCGWDAT,
	output                   KCGRVAL,
	output                   KCGDONE,

	input  [ADRWIDTH-1:0]    VIDADR,
	output            [15:0] VIDDAT,
	input                    VIDRD,
	input   [COLSIZE-1:0]    VIDBLEN,
	output                   VIDRVAL,
	output  [COLSIZE-1:0]    VIDBNUM,
	output                   VIDDONE,

	input  [ADRWIDTH-1:0]    SNDADR,
	input                    SNDRD,
	output            [15:0] SNDRDAT,
	output                   SNDDONE,

	output                   mem_inidone,

	// bus side (memcont_sdrc)
	input  [ADRWIDTH-2:0]    bus_addr,
	input                    bus_rd,
	input                    bus_wr,
	input                    bus_rvrd,
	input                    bus_rvwr,
	input              [1:0] bus_rvrsel,
	input              [3:0] bus_rvwsel,
	input              [2:0] bus_blen,
	input              [3:0] bus_byteen,
	output            [31:0] bus_rdat,
	input             [31:0] bus_wdat,
	output                   bus_rdval,
	output                   bus_wait,

	input                    clk,
	input                    rstn
);
	localparam int NP = 6;
	localparam int LB = 10;             // sdrc reads up to 1023 halfwords: a job of 512 in one piece

	wire [NP-1:0]         req, we, urgent, port_ready, rvalid;
	wire [NP*26-1:0]      addr;      // port g: addr[g*26 +: 26]
	wire [NP*LB-1:0]      len;       // port g: len[g*LB +: LB]
	wire [NP*32-1:0]      wdata;     // port g: wdata[g*32 +: 32]
	wire [NP*4-1:0]       wbe;       // port g: wbe[g*4 +: 4]
	wire [15:0]           rdata;
	wire [NP-1:0]         busy;

	wire [COLSIZE-1:0] one = {{(COLSIZE-1){1'b0}}, 1'b1};
	wire [COLSIZE-1:0] bn_kcg, bn_snd;
	wire               rv_snd;

	// job ports: adr, rd, wr, blen, bsel, wdat -> rdat, rval, bnum, done
	sdrc_job #(.ADR_BITS(ADRWIDTH), .BL_BITS(COLSIZE), .LEN_BITS(LB), .HAS_WR(0)) j_vid (
		.clk(clk), .rst_n(rstn),
		.adr(VIDADR), .rd(VIDRD), .wr(1'b0), .blen(VIDBLEN), .bsel(2'b11), .wdat(16'hffff),
		.rdat(VIDDAT), .rval(VIDRVAL), .bnum(VIDBNUM), .done(VIDDONE), .busy(busy[0]),
		.p_req(req[0]), .p_we(we[0]), .p_addr(addr[0*26 +: 26]), .p_len(len[0*LB +: LB]), .p_wdata(wdata[0*32 +: 32]), .p_wbe(wbe[0*4 +: 4]),
		.p_ready(port_ready[0]), .p_rdata(rdata), .p_rvalid(rvalid[0])
	);
	sdrc_job #(.ADR_BITS(ADRWIDTH), .BL_BITS(COLSIZE), .LEN_BITS(LB), .FIXED1(1), .HAS_WR(0)) j_snd (
		.clk(clk), .rst_n(rstn),
		.adr(SNDADR), .rd(SNDRD), .wr(1'b0), .blen(one), .bsel(2'b11), .wdat(16'h0000),
		.rdat(SNDRDAT), .rval(rv_snd), .bnum(bn_snd), .done(SNDDONE), .busy(busy[1]),
		.p_req(req[1]), .p_we(we[1]), .p_addr(addr[1*26 +: 26]), .p_len(len[1*LB +: LB]), .p_wdata(wdata[1*32 +: 32]), .p_wbe(wbe[1*4 +: 4]),
		.p_ready(port_ready[1]), .p_rdata(rdata), .p_rvalid(rvalid[1])
	);
	memcont_sdrc #(.ADDRLEN(ADRWIDTH), .LEN_BITS(LB)) j_bus (
		.bus_addr(bus_addr), .bus_rd(bus_rd), .bus_wr(bus_wr), .bus_rvrd(bus_rvrd), .bus_rvwr(bus_rvwr),
		.bus_rvrsel(bus_rvrsel), .bus_rvwsel(bus_rvwsel), .bus_blen(bus_blen), .bus_byteen(bus_byteen),
		.bus_rdat(bus_rdat), .bus_wdat(bus_wdat), .bus_rdval(bus_rdval), .bus_wait(bus_wait), .clk(clk),
		.p_req(req[2]), .p_we(we[2]), .p_addr(addr[2*26 +: 26]), .p_len(len[2*LB +: LB]), .p_wdata(wdata[2*32 +: 32]), .p_wbe(wbe[2*4 +: 4]),
		.p_ready(port_ready[2]), .p_rdata(rdata), .p_rvalid(rvalid[2]),
		.rstn(rstn)
	);
	assign busy[2] = 1'b0;
	sdrc_job #(.ADR_BITS(ADRWIDTH), .BL_BITS(COLSIZE), .LEN_BITS(LB), .HAS_RD(0)) j_cpu (
		.clk(clk), .rst_n(rstn),
		.adr(CPUADR), .rd(1'b0), .wr(CPUWR), .blen(CPUBLEN), .bsel(CPUBSEL), .wdat(CPUWDAT),
		.rdat(), .rval(), .bnum(CPUBNUM), .done(CPUDONE), .busy(busy[3]),
		.p_req(req[3]), .p_we(we[3]), .p_addr(addr[3*26 +: 26]), .p_len(len[3*LB +: LB]), .p_wdata(wdata[3*32 +: 32]), .p_wbe(wbe[3*4 +: 4]),
		.p_ready(port_ready[3]), .p_rdata(rdata), .p_rvalid(rvalid[3])
	);
	sdrc_job #(.ADR_BITS(ADRWIDTH), .BL_BITS(COLSIZE), .LEN_BITS(LB), .FIXED1(1)) j_kcg (
		.clk(clk), .rst_n(rstn),
		.adr(KCGADR), .rd(KCGRD), .wr(KCGWR), .blen(one), .bsel(KCGBSEL), .wdat(KCGWDAT),
		.rdat(KCGRDAT), .rval(KCGRVAL), .bnum(bn_kcg), .done(KCGDONE), .busy(busy[4]),
		.p_req(req[4]), .p_we(we[4]), .p_addr(addr[4*26 +: 26]), .p_len(len[4*LB +: LB]), .p_wdata(wdata[4*32 +: 32]), .p_wbe(wbe[4*4 +: 4]),
		.p_ready(port_ready[4]), .p_rdata(rdata), .p_rvalid(rvalid[4])
	);
	sdrc_job #(.ADR_BITS(ADRWIDTH), .BL_BITS(COLSIZE), .LEN_BITS(LB), .HAS_RD(0)) j_sub (
		.clk(clk), .rst_n(rstn),
		.adr(SUBADR), .rd(1'b0), .wr(SUBWR), .blen(SUBBLEN), .bsel(SUBBSEL), .wdat(SUBWDAT),
		.rdat(), .rval(), .bnum(SUBBNUM), .done(SUBDONE), .busy(busy[5]),
		.p_req(req[5]), .p_we(we[5]), .p_addr(addr[5*26 +: 26]), .p_len(len[5*LB +: LB]), .p_wdata(wdata[5*32 +: 32]), .p_wbe(wbe[5*4 +: 4]),
		.p_ready(port_ready[5]), .p_rdata(rdata), .p_rvalid(rvalid[5])
	);

	// real-time ports: urgent while their job runs
	assign urgent = {4'b0000, busy[1], busy[0]};

	wire [1:0] ba, dqm;
	// no command stage: at this clock the command goes on the pins at the edge
	// that ends its decision, without the cycle more of read latency
	sdrc #(.CLK_KHZ(CLKKHZ), .N_PORTS(NP), .LEN_BITS(LB), .MAP(MAP), .CAP_H_FORCE(CAP_H_FORCE), .CMD_STAGE(0),
	       .RD_PORTS(6'b010111), .WR_PORTS(6'b111100), .URG_PORTS(6'b000011)) ctl (
		.clk(clk), .rst_n(rstn), .ready(mem_inidone),
		.req(req), .we(we), .urgent(urgent), .addr(addr), .len(len), .wdata(wdata), .wbe(wbe),
		.port_ready(port_ready), .rdata(rdata), .rvalid(rvalid),
		.sdram_ncs(PMEMCS_N), .sdram_nras(PMEMRAS_N), .sdram_ncas(PMEMCAS_N), .sdram_nwe(PMEMWE_N),
		.sdram_ba(ba), .sdram_a(PMEMADR), .sdram_dqm(dqm), .sdram_dq(PMEMDAT)
	);
	assign PMEMCKE = 1'b1;
	assign PMEMBA1 = ba[1];
	assign PMEMBA0 = ba[0];
	assign PMEMUDQ = dqm[1];
	assign PMEMLDQ = dqm[0];
endmodule
