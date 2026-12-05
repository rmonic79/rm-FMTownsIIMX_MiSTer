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
// uPD71071 -- 4-channel DMA controller of the FM Towns
//
// From the original VHDL (dma71071, dma1ch, busbusy). References, in the
// order they matter:
//
//  1. Tsugaru, src/towns/dmac/dmac.cpp -- register map, effect of the software
//     reset, mask gating, auto-init.
//  2. The boot ROM, disassembled. The CD driver (@1FD9A7-@1FDE3C) programs the
//     DMAC like this, and it is the only code that drives it at start-up:
//        0xA0=03h  software reset
//        0xA1=03h  chsel=3 (the CD), rbase=0
//        0xA8=20h  rql=0, ddma=0 (DMA on), exw=1
//        0xA9=00h
//        0xAA=54h  tmode="01", auti=1, tdir="01" (device->memory), w_bn=0
//        0xA2/A3   07FFh -> 2048 bytes, one MODE1 sector
//        0xAF      and al,7 unmasks channel 3 / or al,8 masks it again
//        0xA8=24h  ddma=1, DMA off at the end of the transfer
//
// tmode="01" is the datum that drives everything: in that mode the start of
// the channel depends ONLY on the latched request (rqe), not on the level of
// DRQ.
//
// The ports are identical to those of the original, name by name.
//============================================================================

//----------------------------------------------------------------------------
// busbusy -- tells whether the CPU is using the memory bus. The arbiter does
// not grant the bus to the DMA while this signal is high.
//----------------------------------------------------------------------------
module busbusy
(
	input      rdreq,
	input      wrreq,
	input      rdval,
	input      ramwait,

	output     busy,

	input      clk,
	input      rstn
);

	localparam [2:0] ST_IDLE   = 3'd0,
	                 ST_READ1  = 3'd1,
	                 ST_READ2  = 3'd2,
	                 ST_WRITE1 = 3'd3,
	                 ST_WRITE2 = 3'd4;

	reg [2:0] state;

	always @(posedge clk or negedge rstn) begin
		if(!rstn) state <= ST_IDLE;
		else begin
			// A beat already in the cycle of the request (a target answering in
			// the same cycle, rkanjcg2 does: mrval = mcs & mrd) goes straight to
			// READ2, which ends when rdval drops. READ1 would wait for a beat
			// that has already gone, busy stays up and the DMA never gets the
			// bus: the next read of the CPU would end it, but z486 runs
			// the BIOS loops from its cache and may read nothing for a long time.
			if(rdreq)      state <= rdval ? ST_READ2 : ST_READ1;
			else if(wrreq) state <= ST_WRITE1;
			else case(state)
				ST_READ1:  if(rdval)    state <= ST_READ2;
				ST_READ2:  if(!rdval)   state <= ST_IDLE;
				ST_WRITE1:              state <= ST_WRITE2;
				ST_WRITE2: if(!ramwait) state <= ST_IDLE;
				default: ;
			endcase
		end
	end

	assign busy = rdreq                          ? 1'b1    :
	              wrreq                          ? 1'b1    :
	              (state == ST_READ2)            ? rdval   :
	              (state == ST_WRITE2)           ? ramwait :
	              (state == ST_IDLE)             ? 1'b0    : 1'b1;

endmodule


//----------------------------------------------------------------------------
// dma1ch -- one channel: the programmed registers (counts and addresses), the
// request with its latch, and the data read from memory for the device.
//
// The transfer itself is done by dma_engine, below, one for the four
// channels. The arbiter grants the bus to one channel at a time, and a
// channel only ever moved past ST_WAITBUS with the bus granted, so of the
// four transfer machines at most one worked while the other three stood
// still with their own address, lane and data registers. The engine runs the
// transfer of the channel that holds the bus and tells it when its request
// drops (ST_NEXT), when to step address and count (addrnxt), when it is done
// with it, and what it read from memory (dwdat stays here, per channel: the
// FDC and the SCSI take it on their dack, which comes with the data).
//----------------------------------------------------------------------------
module dma1ch
(
	input         reset,           // software reset of the DMAC (0xA0 bit0)
	input  [15:0] countwdat,
	input   [1:0] countwr,
	output [15:0] bcountdat,
	output [15:0] ccountdat,
	output [16:0] ccount_o,        // current count with its underflow bit, for the engine
	output        ccdone,
	input  [31:0] addrwdat,
	input   [3:0] addrwr,
	output [31:0] baddrdat,
	output [31:0] caddrdat,
	input         rbase,
	input         rql,
	input   [1:0] tmode,
	input         adir,
	input         auti,
	input         w_bn,
	output        rq,
	input         srq,
	input         msk,

	input         drq,
	output reg [15:0] dwdat,
	// DMAAvailable of Tsugaru (cdrom.cpp:1181): the channel is not masked and
	// its current count is neither zero nor exhausted.
	output        avail,

	output reg    busreq,
	// From the engine, qualified by the top with the channel that holds the bus
	input         eng_nxt,         // one pulse per byte handed to memory: address and count step
	input         eng_busreq_clr,  // ST_NEXT: the request drops at this edge
	input         eng_done,        // the engine leaves this channel at this edge (was state <= ST_IDLE)
	input         eng_dwdat_we_lo, // the engine read the low byte of dwdat
	input         eng_dwdat_we_hi, // ... the high byte
	input  [15:0] eng_dwdat,
	// The next current address and count of the channel that holds the bus,
	// made once by the top (dma71071): eng_nxt only comes to that channel, so
	// they are this channel's caddr and ccount stepped, whenever they are used.
	input  [31:0] caddr_nx,
	input  [16:0] ccount_nx,

	input         clk,
	input         rstn
);

	reg [15:0]  bcount;
	reg [16:0]  ccount;
	reg [31:0]  baddr;
	reg [31:0]  caddr;
	reg         lrq;
	reg         rqe;          // LATCHED request: the only start in tmode=01
	reg         active;       // the channel holds a transfer: was state != ST_IDLE

	wire rqsum = srq | (drq ^ rql);
	wire rqmsk = rqsum & ~msk;

	assign rq        = rqsum;
	assign bcountdat = bcount;
	assign ccountdat = ccount[15:0];
	assign ccount_o  = ccount;
	assign baddrdat  = baddr;
	assign caddrdat  = caddr;

	// "exhausted" = underflow, but only WITHOUT auto-init: with auti=1 the count
	// reloads in the same cycle as the underflow, so the bit would pulse at every
	// terminal count and cdif would take it for the end of the transfer.
	assign ccdone = ccount[16] & ~auti;

	// GetDMAChannel returns nothing for a masked channel (dmac.cpp:416-424) and
	// the device asks for 0<currentCount && 0xFFFFFFFF!=currentCount: here the
	// underflow is the bit 16 of the count.
	assign avail  = ~msk & ~ccount[16] & (ccount[15:0] != 16'd0);

	//------------------------------------------------------------------------
	// Count and address
	//------------------------------------------------------------------------
	always @(posedge clk or negedge rstn) begin
		if(!rstn) begin
			bcount <= 16'd0;
			ccount <= 17'd0;
			baddr  <= 32'd0;
			caddr  <= 32'd0;
		end
		else if(reset) begin
			// Software reset of the DMAC (0xA0 bit0). Tsugaru clears counts and
			// addresses of every channel in State::Reset (dmac.cpp:151-170); the
			// core kept them, so a channel restarted with the counts of the
			// transfer before.
			bcount <= 16'd0;
			ccount <= 17'd0;
			baddr  <= 32'd0;
			caddr  <= 32'd0;
		end
		else begin
			// Count write: with BASE=1 only the base count, with BASE=0 current
			// and base, as Tsugaru (dmac.cpp:212-239) and as the address below.
			// Before, the current count was written with BASE=1 too, so setting
			// the reload value during a transfer restarted the transfer count.
			if(countwr[0]) begin
				bcount[7:0] <= countwdat[7:0];
				if(!rbase) begin
					ccount[7:0] <= countwdat[7:0];
					ccount[16]  <= 1'b0;
				end
			end
			if(countwr[1]) begin
				bcount[15:8] <= countwdat[15:8];
				if(!rbase) begin
					ccount[15:8] <= countwdat[15:8];
					ccount[16]   <= 1'b0;
				end
			end
			if(addrwr[0]) begin
				baddr[7:0] <= addrwdat[7:0];
				if(!rbase) caddr[7:0] <= addrwdat[7:0];
			end
			if(addrwr[1]) begin
				baddr[15:8] <= addrwdat[15:8];
				if(!rbase) caddr[15:8] <= addrwdat[15:8];
			end
			if(addrwr[2]) begin
				baddr[23:16] <= addrwdat[23:16];
				if(!rbase) caddr[23:16] <= addrwdat[23:16];
			end
			if(addrwr[3]) begin
				baddr[31:24] <= addrwdat[31:24];
				if(!rbase) caddr[31:24] <= addrwdat[31:24];
			end

			if(eng_nxt) begin
				if(ccount[16]) begin
					// already in underflow: it reloads only with auto-init
					if(auti) begin
						ccount <= {1'b0, bcount};
						caddr  <= baddr;
					end
				end
				else if(ccount == 17'd0 && auti) begin
					// Auto-init at terminal count. Tsugaru (dmac.cpp:81-83): "Both
					// address and count need to be initialized at ~END or terminal
					// count. Shadow of the Beast demands both address and count be
// initialized." So the address reloads TOO.
					ccount <= {1'b0, bcount};
					caddr  <= baddr;
				end
				else begin
					// ccount - 1 and caddr +1/+2/-1/-2 by {adir, w_bn}, made once
					// for the four channels in dma71071 (caddr_nx, ccount_nx)
					ccount <= ccount_nx;
					caddr  <= caddr_nx;
				end
			end
		end
	end

	//------------------------------------------------------------------------
	// Request and start: the ST_IDLE of the machine
	//------------------------------------------------------------------------
	always @(posedge clk or negedge rstn) begin
		if(!rstn) begin
			lrq    <= 1'b0;
			rqe    <= 1'b0;
			busreq <= 1'b0;
			active <= 1'b0;
			dwdat  <= 16'd0;
		end
		else if(reset) begin
			// Software reset of the DMAC. The ROM issues it before EVERY CD read
			// (0xA0=03h inside @1FDCBF), so whatever stays hung here restarts at
			// the next transfer.
			lrq    <= 1'b0;
			rqe    <= 1'b0;   // an old request would start the DMA empty:
			                  // stale drdat, caddr advanced, sector shifted
			                  // by one byte from then on.
			busreq <= 1'b0;
			active <= 1'b0;
		end
		else begin
			if(!lrq && rqmsk) rqe <= 1'b1;
			lrq <= rqmsk;

			// A latched request does NOT survive the masking of the channel.
			// The ROM closes every read by masking the channel (0xAF or 8) and
			// opens it again for the next read: an edge caught while it was
			// masked would start the next transfer empty.
			// The DMA disable bit of 0x4A8 is NOT in here: Tsugaru keeps only bit
			// 3 of that register and drops the rest (dmac.cpp:291-295), so no
			// transfer of its depends on it. The boot ROM writes 0xA8=24h after
			// every sector and 20h before the next one.
			if(msk) rqe <= 1'b0;

			// tmode 00 = demand (follows the level); every other mode follows
			// the latched edge. The ROM programs 01 for the CD.
			if(!active) begin
				if(((tmode == 2'b00 && rqmsk) || (tmode != 2'b00 && rqe))
				   && !ccount[16]) begin
					rqe    <= 1'b0;
					busreq <= 1'b1;
					active <= 1'b1;
				end
			end

			if(eng_busreq_clr)  busreq      <= 1'b0;
			if(eng_done)        active      <= 1'b0;
			if(eng_dwdat_we_lo) dwdat[7:0]  <= eng_dwdat[7:0];
			if(eng_dwdat_we_hi) dwdat[15:8] <= eng_dwdat[15:8];
		end
	end

endmodule


//----------------------------------------------------------------------------
// dma_engine -- the transfer of a byte (or of a 16-bit word) between the
// device and memory for the channel that holds the bus. It is the machine
// every dma1ch had, from ST_WAITBUS with the bus granted to ST_NEXT2, written
// once: its inputs are those of the active channel (the top picks them with
// actch), its pulses go back to that channel.
//----------------------------------------------------------------------------
module dma_engine
(
	input         reset,           // software reset of the DMAC (0xA0 bit0)
	input         go,              // the channel that holds the bus asked for it: its ST_WAITBUS with busact
	input  [31:0] caddr,           // of that channel
	input  [16:0] ccount,
	input  [15:0] drdat,
	input   [1:0] tdir,
	input         w_bn,

	output        busreq_clr,      // ST_NEXT: the channel drops its request at this edge
	output        done,            // the channel is released at this edge
	output reg    dackx,
	output reg    addrnxt,         // one pulse per byte handed to memory: the channel steps address and count
	output reg    tc,
	output [15:0] dwdat_nx,        // what ST_READ / ST_READ2 put into the channel's dwdat
	output        dwdat_we_lo,
	output        dwdat_we_hi,

	output reg [31:2] maddr,
	output reg  [3:0] mbsel,
	output reg    mrd,
	output reg    mwr,
	input  [31:0] mrdat,
	output reg [31:0] mwdat,
	input         mrval,
	input         mwait,

	input         clk,
	input         rstn
);

	// ST_IDLE is the old ST_IDLE and ST_WAITBUS in one: the request itself
	// is in dma1ch, the engine waits for go.
	localparam [2:0] ST_IDLE    = 3'd0,
	                 ST_READ    = 3'd2,
	                 ST_WRITE   = 3'd3,
	                 ST_NEXT    = 3'd4,
	                 ST_NEXT2   = 3'd5,
	                 ST_READ2   = 3'd6;

	// 16-bit transfer at an address with bits 1:0 = 11: the low byte is lane 3
	// of dword n, the high byte lane 0 of dword n+1, so two memory accesses.
	// Set when the first write goes out, cleared when the second one does.
	reg         split;

	reg  [2:0]  state;
	reg  [1:0]  cwait;

	wire run = (cwait == 2'd0);
	assign busreq_clr = run && (state == ST_NEXT);
	// The channel is released after ST_NEXT2, or at once when its direction
	// is neither device->memory nor memory->device (the old default branch of
	// ST_WAITBUS, which went back to ST_IDLE).
	assign done       = run && ((state == ST_NEXT2) ||
	                            (state == ST_IDLE && go && tdir != 2'b01 && tdir != 2'b10));

	// The lanes a read puts into the channel's dwdat, at the edge the old
	// machine wrote its own dwdat.
	reg [15:0] dwdat_nx_r;
	reg        we_lo_r, we_hi_r;
	always @(*) begin
		dwdat_nx_r = 16'd0;
		we_lo_r    = 1'b0;
		we_hi_r    = 1'b0;
		if(run && !reset && mrval) begin
			if(state == ST_READ) begin
				if(w_bn && caddr[1:0] == 2'b11) begin
					// low byte is lane 3 here, high byte lane 0 of dword n+1
					dwdat_nx_r[7:0] = mrdat[31:24];
					we_lo_r = 1'b1;
				end
				else begin
					if(w_bn) begin
						case(caddr[1:0])
							2'b00:   dwdat_nx_r = mrdat[15:0];
							2'b01:   dwdat_nx_r = mrdat[23:8];
							default: dwdat_nx_r = mrdat[31:16];
						endcase
					end
					else begin
						case(caddr[1:0])
							2'b00: dwdat_nx_r = {mrdat[7:0],   mrdat[7:0]};
							2'b01: dwdat_nx_r = {mrdat[15:8],  mrdat[15:8]};
							2'b10: dwdat_nx_r = {mrdat[23:16], mrdat[23:16]};
							2'b11: dwdat_nx_r = {mrdat[31:24], mrdat[31:24]};
						endcase
					end
					we_lo_r = 1'b1;
					we_hi_r = 1'b1;
				end
			end
			else if(state == ST_READ2) begin
				dwdat_nx_r[15:8] = mrdat[7:0];
				we_hi_r = 1'b1;
			end
		end
	end
	assign dwdat_nx    = dwdat_nx_r;
	assign dwdat_we_lo = we_lo_r;
	assign dwdat_we_hi = we_hi_r;

	//------------------------------------------------------------------------
	// Transfer machine
	//------------------------------------------------------------------------
	always @(posedge clk or negedge rstn) begin
		if(!rstn) begin
			state   <= ST_IDLE;
			maddr   <= 30'd0;
			mbsel   <= 4'd0;
			mwdat   <= 32'd0;
			mrd     <= 1'b0;
			mwr     <= 1'b0;
			dackx   <= 1'b0;
			addrnxt <= 1'b0;
			tc      <= 1'b0;
			cwait   <= 2'd0;
			split   <= 1'b0;
		end
		else if(reset) begin
			// Software reset of the DMAC: whatever stays hung here restarts at
			// the next transfer (see dma1ch).
			state   <= ST_IDLE;
			maddr   <= 30'd0;
			mbsel   <= 4'd0;
			mwdat   <= 32'd0;
			// Without these, a reset arriving with mwr high leaves it high for
			// its whole length (until the next write to the DMAC): memcont_sdrc
			// stays in BST_WRECV and gathers a burst of spurious words.
			mrd     <= 1'b0;
			mwr     <= 1'b0;
			dackx   <= 1'b0;
			addrnxt <= 1'b0;
			tc      <= 1'b0;
			cwait   <= 2'd0;
			split   <= 1'b0;
		end
		else begin
			mrd     <= 1'b0;
			mwr     <= 1'b0;
			dackx   <= 1'b0;
			addrnxt <= 1'b0;
			tc      <= 1'b0;

			if(cwait != 2'd0) cwait <= cwait - 2'd1;
			else case(state)

				ST_IDLE: begin
					if(go) begin
						case(tdir)
							2'b01: begin	// device -> memory
								maddr <= caddr[31:2];
								// 16-bit: low byte at caddr, high byte at caddr+1,
								// for ANY caddr, as Tsugaru stores them one byte
								// at a time (dmac.cpp:52-65). The lanes used to come
								// from caddr[1] alone, so at an odd address the word
								// landed one byte low and, with bits 1:0 = 11, its
								// high byte never reached dword n+1.
								if(w_bn) begin
									case(caddr[1:0])
										2'b00: begin mbsel <= 4'b0011; mwdat <= {16'h0000, drdat}; end
										2'b01: begin mbsel <= 4'b0110; mwdat <= {8'h00, drdat, 8'h00}; end
										2'b10: begin mbsel <= 4'b1100; mwdat <= {drdat, 16'h0000}; end
										2'b11: begin mbsel <= 4'b1000; mwdat <= {drdat[7:0], 24'h000000};
										             split <= 1'b1; end
									endcase
								end
								else begin
									case(caddr[1:0])
										2'b00: mbsel <= 4'b0001;
										2'b01: mbsel <= 4'b0010;
										2'b10: mbsel <= 4'b0100;
										2'b11: mbsel <= 4'b1000;
									endcase
									mwdat <= {drdat[7:0], drdat[7:0], drdat[7:0], drdat[7:0]};
								end
								dackx <= 1'b1;
								if(!ccount[16]) mwr <= 1'b1;
								cwait <= 2'd2;	// two cycles for memcont_sdrc to take the write
								state <= ST_WRITE;
							end
							2'b10: begin	// memory -> device
								maddr <= caddr[31:2];
								mbsel <= 4'b1111;
								mrd   <= 1'b1;
								state <= ST_READ;
							end
							default: state <= ST_IDLE;
						endcase
					end
				end

				ST_READ: begin
					if(mrval && w_bn && caddr[1:0] == 2'b11) begin
						// low byte is lane 3 here (dwdat_nx), high byte lane 0 of dword n+1
						maddr <= maddr + 30'd1;
						mrd   <= 1'b1;
						state <= ST_READ2;
					end
					else if(mrval) begin
						dackx <= 1'b1;
						state <= ST_NEXT;
					end
				end

				ST_READ2: begin
					if(mrval) begin
						dackx <= 1'b1;
						state <= ST_NEXT;
					end
				end

				ST_WRITE: begin
					// mwait is NOT the wait of THIS write: it is cpuwait of
					// memorymap (sprwait|iocvrwait|sdrwait|cmoswait), high every
					// time someone uses the memory. It must be waited for anyway,
					// because sdrwait IS the bus_wait of memcont_sdrc and while it
					// is high memcont_sdrc ignores bus_wr.
					//
					// NO TIME LIMIT. There was one (255 cycles, 10 us at 25 MHz)
					// and it LOST BYTES: in the original SDRAM controller the port
					// of the CPU and of the DMA had the lowest priority (video,
					// sprite, kanji, sound and the rest were served first), so
					// under load the write could take longer than that; the channel
					// then went on to the next byte while the memory controller was
					// still busy, and a write arriving when it is not idle is
					// ignored -- the byte never reached memory, and nothing said
					// so. It hit every DMA transfer, the CD and the floppy alike, at
					// a different place on every boot. A uPD71071 waits for the bus
					// without a limit, and Tsugaru moves a whole block at once: here
					// the channel waits until the write is done.
					if(!mwait) begin
						if(split) begin
							// second half of an odd 16-bit word: high byte,
							// lane 0 of the next dword
							split <= 1'b0;
							maddr <= maddr + 30'd1;
							mbsel <= 4'b0001;
							mwdat <= {24'h000000, drdat[15:8]};
							if(!ccount[16]) mwr <= 1'b1;
							cwait <= 2'd2;
						end
						else state <= ST_NEXT;
					end
				end

				ST_NEXT: begin
					// busreq of the channel drops at this edge (busreq_clr)
					addrnxt <= 1'b1;
					// TERMINAL COUNT: it rises every time the count runs out,
					// auto-init included. In Tsugaru (dmac.cpp 35-89) they are two
					// separate things, not alternatives:
					//     if (currentCount==0) termCount = true;   // inside the loop
					//     ...
					//     if (termCount) this->terminalCount = true;        // ALWAYS
					//     if (currentCount+1==0 && AUTI()) { reinit addr+count; }
					// that is auto-init RELOADS as well, it does not replace ~END.
					// Here there was '&& !auti', which suppressed it: the ~END flag
					// never rose on a channel in auto-init, and whoever waited for
					// it to know the transfer was over stayed stuck.
					if(ccount == 17'd0) tc <= 1'b1;
					state <= ST_NEXT2;
				end

				ST_NEXT2: begin
					// The channel is released and the arbiter frees the bus at
					// this edge: the memory side goes back to zero, as the
					// selection by actch of the per-channel outputs gave before.
					state <= ST_IDLE;
					maddr <= 30'd0;
					mbsel <= 4'd0;
					mwdat <= 32'd0;
				end

				default: state <= ST_IDLE;
			endcase
		end
	end

endmodule


//----------------------------------------------------------------------------
// dma71071 -- the four channels, the registers and the bus arbiter.
//----------------------------------------------------------------------------
module dma71071
(
	input         cs,
	input   [1:0] addr,
	input   [3:0] bsel,
	input         rd,
	input         wr,
	output [31:0] rdat,
	input  [31:0] wdat,
	output        doe,

	input         mbusyin,
	output reg    museout,
	output [31:2] maddr,
	output  [3:0] mbsel,
	output        mrd,
	output        mwr,
	input         mwait,
	input         mrval,
	input  [31:0] mrdat,
	output [31:0] mwdat,

	input         drq0,
	output        dack0,
	input  [15:0] drdat0,
	output [15:0] dwdat0,
	output        tc0,

	input         drq1,
	output        dack1,
	input  [15:0] drdat1,
	output [15:0] dwdat1,
	output        tc1,

	input         drq2,
	output        dack2,
	input  [15:0] drdat2,
	output [15:0] dwdat2,
	output        tc2,

	input         drq3,
	output        dack3,
	input  [15:0] drdat3,
	output [15:0] dwdat3,
	output        tc3,
	output [15:0] cc3,
	output        ccdone3,
	// Towards the CD: the channel is available (Tsugaru DMAAvailable) and one
	// pulse per byte written to memory.
	output        avail3,
	output        bdone3,
	input         cdsecend,

	// tcn/endn of the original are gone: its top did not connect them, and
	// 'endn' was not used anywhere in the body. In Verilog an unconnected
	// input has no default value, so keeping them would have left a port
	// floating.
	input         clk,
	input         rstn
);

	//------------------------------------------------------------------------
	// Global registers (Device Control) and per-channel registers (Mode Control)
	//------------------------------------------------------------------------
	reg  [1:0] chsel;
	reg        rbase;
	reg        reset_r;
	reg [15:0] cntsetval;
	reg [31:0] addrsetval;
	reg        akl, rql, exw, rot, cmp, ddma, ahld, mtm, wev, bhld;
	reg  [3:0] adir, auti, w_bn;
	reg  [3:0] srq, msk;
	reg  [1:0] tmodes [4];
	reg  [1:0] tdirs  [4];
	reg  [1:0] cntsets  [4];
	reg  [3:0] addrsets [4];

	wire [15:0] bcountdat [4];
	wire [15:0] ccountdat [4];
	wire        ccdonedat [4];
	wire [31:0] baddrdat  [4];
	wire [31:0] caddrdat  [4];
	wire [16:0] ccounts   [4];
	wire [15:0] dwdat     [4];
	wire  [3:0] rq;
	wire  [3:0] tci;
	wire  [3:0] dacks;
	wire  [3:0] avails;
	wire  [3:0] busreq;
	reg   [3:0] busact;
	reg   [3:0] tc;
	reg   [2:0] actch;     // 0..3 = active channel, 4 = none

	wire [3:0] drqs = {drq3, drq2, drq1, drq0};
	wire [15:0] drdat [4];
	assign drdat[0] = drdat0;
	assign drdat[1] = drdat1;
	assign drdat[2] = drdat2;
	assign drdat[3] = drdat3;

	integer i;

	always @(posedge clk or negedge rstn) begin
		if(!rstn) begin
			chsel      <= 2'd0;
			rbase      <= 1'b0;
			reset_r    <= 1'b0;
			cntsetval  <= 16'd0;
			addrsetval <= 32'd0;
			akl <= 1'b0; rql <= 1'b0; exw <= 1'b0; rot <= 1'b0; cmp <= 1'b0;
			ddma <= 1'b0; ahld <= 1'b0; mtm <= 1'b0; wev <= 1'b0; bhld <= 1'b0;
			adir <= 4'd0; auti <= 4'd0; w_bn <= 4'd0;
			srq  <= 4'd0;
			msk  <= 4'hF;	// after reset all the channels are masked
			for(i=0;i<4;i=i+1) begin
				tmodes[i]   <= 2'b00;
				tdirs[i]    <= 2'b00;
				cntsets[i]  <= 2'b00;
				addrsets[i] <= 4'b0000;
			end
		end
		else begin
			for(i=0;i<4;i=i+1) begin
				cntsets[i]  <= 2'b00;
				addrsets[i] <= 4'b0000;
			end

			if(cs && wr) begin
				reset_r <= 1'b0;
				case(addr)
					2'b00: begin
						cntsetval <= wdat[31:16];
						if(bsel[0]) begin
							reset_r <= wdat[0];
							// Tsugaru (dmac.cpp:191-196 -> State::Reset, 151-170):
							// writing 0xA0 with bit0 resets EVERYTHING -- counts and
							// addresses of every channel (in dma1ch, on `reset`), the
							// mode registers, the device control, the requests, the
							// terminal counts, the mask back to 0x0F, BASE back to 1
							// and the selected channel back to 0.
							if(wdat[0]) begin
								msk   <= 4'hF;
								srq   <= 4'd0;
								rbase <= 1'b1;
								chsel <= 2'd0;
								akl <= 1'b0; rql <= 1'b0; exw <= 1'b0; rot <= 1'b0;
								cmp <= 1'b0; ddma <= 1'b0; ahld <= 1'b0; mtm <= 1'b0;
								wev <= 1'b0; bhld <= 1'b0;
								adir <= 4'd0; auti <= 4'd0; w_bn <= 4'd0;
								for(i=0;i<4;i=i+1) begin
									tmodes[i] <= 2'b00;
									tdirs[i]  <= 2'b00;
								end
							end
						end
						if(bsel[1]) begin
							chsel <= wdat[9:8];
							rbase <= wdat[10];
						end
						// the channel the count goes to is the one just selected
						cntsets[bsel[1] ? wdat[9:8] : chsel] <= bsel[3:2];
					end

					2'b01: begin
						addrsetval      <= wdat;
						addrsets[chsel] <= bsel;
					end

					2'b10: begin
						if(bsel[0]) begin
							// Device control low. Tsugaru keeps ONLY bit 3 and drops
							// the rest (dmac.cpp:291-295: data&=0x08), so the polarity
							// bits, the DMA disable bit and the rest do not change how
							// a transfer runs. Keeping them changed it: the boot ROM
							// writes 24h after every sector, that is DDMA=1, and the
							// channel would have stayed off.
							akl  <= 1'b0;
							rql  <= 1'b0;
							exw  <= 1'b0;
							rot  <= 1'b0;
							cmp  <= wdat[3];
							ddma <= 1'b0;
							ahld <= 1'b0;
							mtm  <= 1'b0;
						end
						if(bsel[1]) begin
							wev  <= wdat[9];
							bhld <= wdat[8];
						end
						if(bsel[2]) begin
							tmodes[chsel] <= wdat[23:22];
							adir[chsel]   <= wdat[21];
							auti[chsel]   <= wdat[20];
							tdirs[chsel]  <= wdat[19:18];
							w_bn[chsel]   <= wdat[16];
						end
					end

					2'b11: begin
						if(bsel[2]) srq <= wdat[19:16];
						if(bsel[3]) msk <= wdat[27:24];
					end
				endcase
			end
		end
	end

	//------------------------------------------------------------------------
// The four channels and the transfer engine
	//------------------------------------------------------------------------
	// The engine serves the channel that holds the bus: actch names it from
	// the grant to the edge after ST_NEXT2, which covers every cycle of the
	// transfer and of the pulses that go back to the channel.
	wire        eng_go     = (actch != 3'd4) && busreq[actch[1:0]];
	wire [31:0] eng_caddr  = caddrdat[actch[1:0]];
	wire [16:0] eng_ccount = ccounts[actch[1:0]];
	wire [15:0] eng_drdat  = drdat[actch[1:0]];
	wire  [1:0] eng_tdir   = tdirs[actch[1:0]];
	wire        eng_w_bn   = w_bn[actch[1:0]];
	wire        eng_adir   = adir[actch[1:0]];
	// The step of the channel that holds the bus, one adder for the four
	// channels (each had its own +1, +2, -1, -2 and -1 of the count): the
	// increment {adir x30, adir|w_bn, ~w_bn} is +1, +2, -1, -2 for {adir, w_bn}
	// 00, 01, 10, 11. Only that channel gets eng_nxt (mine), and its caddr and
	// ccount are eng_caddr and eng_ccount.
	wire [31:0] eng_caddr_nx  = eng_caddr + {{30{eng_adir}}, eng_adir | eng_w_bn, ~eng_w_bn};
	wire [16:0] eng_ccount_nx = eng_ccount - 17'd1;
	wire        eng_busreq_clr, eng_done, eng_dackx, eng_addrnxt, eng_tc;
	wire        eng_we_lo, eng_we_hi;
	wire [15:0] eng_dwdat;

	genvar g;
	generate
		for(g=0; g<4; g=g+1) begin : ch
			wire mine = (actch == 3'(g));
			dma1ch unit
			(
				.reset           (reset_r),
				.countwdat       (cntsetval),
				.countwr         (cntsets[g]),
				.bcountdat       (bcountdat[g]),
				.ccountdat       (ccountdat[g]),
				.ccount_o        (ccounts[g]),
				.ccdone          (ccdonedat[g]),
				.addrwdat        (addrsetval),
				.addrwr          (addrsets[g]),
				.baddrdat        (baddrdat[g]),
				.caddrdat        (caddrdat[g]),
				.rbase           (rbase),
				.rql             (rql),
				.tmode           (tmodes[g]),
				.adir            (adir[g]),
				.auti            (auti[g]),
				.w_bn            (w_bn[g]),
				.rq              (rq[g]),
				.srq             (srq[g]),
				.msk             (msk[g]),

				.drq             (drqs[g]),
				.dwdat           (dwdat[g]),
				.avail           (avails[g]),

				.busreq          (busreq[g]),
				.eng_nxt         (eng_addrnxt    & mine),
				.eng_busreq_clr  (eng_busreq_clr & mine),
				.eng_done        (eng_done       & mine),
				.eng_dwdat_we_lo (eng_we_lo      & mine),
				.eng_dwdat_we_hi (eng_we_hi      & mine),
				.eng_dwdat       (eng_dwdat),
				.caddr_nx        (eng_caddr_nx),
				.ccount_nx       (eng_ccount_nx),

				.clk             (clk),
				.rstn            (rstn)
			);
			// dack is active low when akl=0 (the top inverts it again for cdif)
			assign dacks[g] = ~((eng_dackx & mine) ^ akl);
			assign tci[g]   = eng_tc & mine;
		end
	endgenerate

	dma_engine engine
	(
		.reset       (reset_r),
		.go          (eng_go),
		.caddr       (eng_caddr),
		.ccount      (eng_ccount),
		.drdat       (eng_drdat),
		.tdir        (eng_tdir),
		.w_bn        (eng_w_bn),

		.busreq_clr  (eng_busreq_clr),
		.done        (eng_done),
		.dackx       (eng_dackx),
		.addrnxt     (eng_addrnxt),
		.tc          (eng_tc),
		.dwdat_nx    (eng_dwdat),
		.dwdat_we_lo (eng_we_lo),
		.dwdat_we_hi (eng_we_hi),

		.maddr       (maddr),
		.mbsel       (mbsel),
		.mrd         (mrd),
		.mwr         (mwr),
		.mrdat       (mrdat),
		.mwdat       (mwdat),
		.mrval       (mrval),
		.mwait       (mwait),

		.clk         (clk),
		.rstn        (rstn)
	);

	assign dack0 = dacks[0];
	assign dack1 = dacks[1];
	assign dack2 = dacks[2];
	assign dack3 = dacks[3];
	assign dwdat0 = dwdat[0];
	assign dwdat1 = dwdat[1];
	assign dwdat2 = dwdat[2];
	assign dwdat3 = dwdat[3];

	//------------------------------------------------------------------------
	// Bus arbiter. Priority to the channel of lowest index; the CD is channel
	// 3, that is the last served -- but the other three stay masked during
	// the read, so they do not take the bus from it.
	//------------------------------------------------------------------------
	reg [2:0] sel;
	always @(*) begin
		sel = 3'd4;
		for(int k=3; k>=0; k=k-1) if(busreq[k]) sel = k[2:0];
	end

	always @(posedge clk or negedge rstn) begin
		if(!rstn) begin
			actch   <= 3'd4;
			museout <= 1'b0;
			busact  <= 4'd0;
		end
		else begin
			if(actch == 3'd4) begin
				if(sel != 3'd4 && !mbusyin) begin
					museout     <= 1'b1;
					actch       <= sel;
					busact[sel[1:0]] <= 1'b1;
				end
			end
			else if(!busreq[actch[1:0]]) begin
				busact[actch[1:0]] <= 1'b0;
				museout <= 1'b0;
				actch   <= 3'd4;
			end
		end
	end

	//------------------------------------------------------------------------
// Terminal count. The clear on the read of 0xAB comes BEFORE the sets, so a
// tc that pulses in the same cycle as the read is not lost.
	//------------------------------------------------------------------------
	// Only a read of 0xAB clears the terminal counts (Tsugaru dmac.cpp:391-406).
	// The chip select was missing here, as in the original:
	// ANY I/O read with dword address bits 3:2 = 10 and byte 3 enabled -- every
	// port xxxBh, and word/dword reads covering it -- cleared them, so the end
	// of a CD or floppy transfer was lost whenever such a read fell between the
	// terminal count and the driver's read of 0xAB.
	wire tcread = cs & rd & (addr == 2'b10) & bsel[3];
	reg  ltcread;
	// The read of 0xAB returns the terminal counts of its FIRST cycle and, when it ends,
	// clears only those (Tsugaru dmac.cpp:391-406 reads and clears in one step). Before,
	// the end of the read cleared all four: a terminal count set while the read was on
	// the bus, after the CPU had taken its byte, was cleared without ever being read.
	// The SCSI BIOS of IO.SYS polls 0xAB in its DMA loop (file 4FB0-4FC9, CS 03A4
	// 1570-1589) and needs the terminal count of channel 1 to program the next 64 KB of a
	// READ that crosses a page: with it lost, the loop waited for ever with the disk in
	// the data phase. Seen in a simulation replay of the boot of Alltynex
	// (terminal count log): read of 0xAB from cycle 11559572, tci of channel 1 on 11559574 (the cycle
	// the CPU took the byte, still 0), set on 11559575, cleared on 11559576. The loop
	// polls 0xAB about every 92 cycles at 66 MHz and twice as far apart at 33 MHz.
	wire       tcrise = tcread & ~ltcread;
	reg  [3:0] tcrd;                       // the counts this read returns
	wire [3:0] tcview = tcrise ? tc : tcrd;
	// A count written with BASE=0 clears the terminal count of that channel
	// (dmac.cpp:212-239, "terminalCount=false; // Probably").
	wire [3:0] tcclr = (cs & wr & (addr == 2'b00) & (|bsel[3:2]) & ~rbase)
	                   ? (4'b0001 << chsel) : 4'd0;

	always @(posedge clk or negedge rstn) begin
		if(!rstn) begin
			ltcread <= 1'b0;
			tc      <= 4'd0;
			tcrd    <= 4'd0;
		end
		else begin
			ltcread <= tcread;
			if(tcrise) tcrd <= tc;
			if(!tcread && ltcread) tc <= tc & ~tcrd;
			if(reset_r) tc <= 4'd0;
			for(i=0;i<4;i=i+1) if(tcclr[i]) tc[i] <= 1'b0;
			for(i=0;i<4;i=i+1) if(tci[i]) tc[i] <= 1'b1;
			// end of sector from the CD = terminal count of channel 3 (Tsugaru
			// SetDMATransferEnd per sector, cdrom.cpp:1329)
			if(cdsecend) tc[3] <= 1'b1;
		end
	end

	assign tc0 = tci[0];
	assign tc1 = tci[1];
	assign tc2 = tci[2];
	assign tc3 = tci[3];

	assign cc3     = ccountdat[3];
	assign ccdone3 = ccdonedat[3];
	assign avail3  = avails[3];
	assign bdone3  = eng_addrnxt & (actch == 3'd3);

	//------------------------------------------------------------------------
// Register read
	//------------------------------------------------------------------------
	// Read values, one by one as Tsugaru IOReadByte (dmac.cpp:330-408):
	//   0xA0, 0xAC, 0xAD, 0xAE  FFh (they fall through to the final return)
	//   0xA1  (1<<SELCH) | BASE<<4
	//   0xA2/0xA3  base or current count, 0xA4..0xA7 the address
	//   0xA8  only bit 3 of the device control, 0xA9  its two low bits
	//   0xAA  mode control without bit 1
	//   0xAB  only the four terminal counts; the requests are commented out
	//         there, and the core used to put them in bits 4-7
	//   0xAF  the mask
	wire [15:0] countdat = rbase ? bcountdat[chsel] : ccountdat[chsel];
	wire [31:0] addrdat  = rbase ? baddrdat[chsel]  : caddrdat[chsel];
	wire  [3:0] bchsel   = (4'b0001 << chsel);

	assign rdat = (addr == 2'b00) ? {countdat, 3'b000, rbase, bchsel, 8'hFF} :
	              (addr == 2'b01) ? addrdat :
	              (addr == 2'b10) ? {4'b0000, tcview,
	                                 tmodes[chsel], adir[chsel], auti[chsel],
	                                 tdirs[chsel], 1'b0, w_bn[chsel],
	                                 6'b000000, wev, bhld,
	                                 4'b0000, cmp, 3'b000} :
	                                {4'b0000, msk, 24'hFFFFFF};

	assign doe = cs & rd;

endmodule
