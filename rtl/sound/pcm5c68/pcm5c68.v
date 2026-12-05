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
// pcm5c68 (Verilog-2005) -- 8-channel PCM generator (RF5C68), and pcmaddrcalc,
// the computation of the read address of the sample.
//
// From the original VHDL. The ports of `pcm5c68` are identical name by name
// and in the same order.
//
// The two modules are in the same file because `pcmaddrcalc` had a port of
// type `integer` (`area`) in the original: here it is a three-bit vector
// between the two.
//
// The file is VERILOG-2005 and not SystemVerilog because one port is named
// `int`, a reserved word in SV.
//
// One `pcmsft` cycle walks the eight channels: for each one it reads the
// sample from the PCM RAM, applies envelope and panning, adds it to the mix,
// and computes the address of the next sample. At the end it presents the
// output.
//
// Levels, loop-stop code and interrupt follow Tsugaru rf5c68.cpp (and MAME
// rf5c68.cpp where noted): see the comments at ST_MIX, ST_MEMREAD and
// pcmaddrcalc.
//============================================================================

//----------------------------------------------------------------------------
// pcmaddrcalc -- address of the next sample
//----------------------------------------------------------------------------
module pcmaddrcalc
(
	input      [26:0] curaddr,
	input       [7:0] ST,
	input      [15:0] FD,
	input      [15:0] LS,
	input             START,
	input             LOOPE,

	output     [26:0] nxtaddr,
	output     [15:0] realaddr,
	output      [2:0] area,
	output            int_o
);

// START: restart from the start address ST, aligned high.
// LOOPE: end of the sample, back to the loop point LS.
// otherwise advance by the frequency step FD.
wire [26:0] nxtaddrb = START ? {ST, 19'd0} :
                       LOOPE ? {LS, 11'd0} :
                               (curaddr + {11'd0, FD});

assign nxtaddr  = nxtaddrb;
assign realaddr = nxtaddrb[26:11];
assign area     = curaddr[26:24];
// Interrupt every time 4KB have been read (Databook I-5, "when the number of
// waveform memory bytes read reaches 4KB"; Tsugaru rf5c68.cpp:420-431 on every
// change of the 4KB bank; MAME rf5c68.cpp on the last byte of every bank):
// address bit 12 (curaddr[23]) changes in EITHER direction. Before, only its
// rising edge counted, so of the two interrupts of each 8KB region only the one
// in the middle fired and the one at the end of the region never did. The flag
// is the region of the bytes just played (Databook table I-5-16; Tsugaru
// prevBank>>1), so `area` comes from the CURRENT address, not from the next
// one. Nothing fires when the address is forced (START/LOOPE).
assign int_o    = (START || LOOPE) ? 1'b0 : (curaddr[23] ^ nxtaddrb[23]);

endmodule


//----------------------------------------------------------------------------
// pcm5c68 -- the eight channels
//----------------------------------------------------------------------------
module pcm5c68
(
	input             pcmon,
	output      [2:0] chsel,
	input             chon,
	input       [7:0] env,
	input       [3:0] panL,
	input       [3:0] panR,
	input      [15:0] FD,
	input      [15:0] LS,
	input       [7:0] ST,

	input       [7:0] intmsk,
	output      [7:0] intrq,
	input             intclr,
	output reg        int,

	output     [15:0] ramaddr,
	output reg        ramrd,
	input       [7:0] ramdata,
	input             ramrval,

	output reg [15:0] sndoutL,
	output reg [15:0] sndoutR,

	input       [7:0] stld,		// reload requests from sndreg, one bit per channel
	input             pcmsft,
	input             clk,
	input             rstn
);

localparam [2:0] ST_IDLE     = 3'd0,
                 ST_CHCH     = 3'd1,
                 ST_MEMREAD  = 3'd2,
                 ST_ENV      = 3'd3,
                 ST_PAN      = 3'd4,
                 ST_MIX      = 3'd5,
                 ST_ADDRCALC = 3'd6,
                 ST_SNDOUT   = 3'd7;

reg  [2:0] curch;
reg  [2:0] state;
reg        pending;      // a step arrived while the round was still running
reg  [7:0] intrqb;
// The eight addresses are a RAM, one write and one read, both at curch:
// they were 216 registers with an 8:1 mux of 27 bits because the reset loop
// cleared them. The cleared value was never seen: lchon restarts at 0 with
// the reset, so the first turn of a channel that is on goes through START
// and writes {ST, 0} before anything reads the entry (with START pcmaddrcalc
// gives ST and raises no interrupt). addr_q is the entry of curch read at
// the edge: every path into ST_CHCH waits a clock (mwait) after curch
// changes, and the rewind of ST_MEMREAD waits two after its write, so the
// entry is on addr_q before any state uses it.
(* ramstyle = "M10K, no_rw_check" *) reg [26:0] addr_array [0:7];
reg [26:0] addr_q;
reg  [7:0] lchon;
reg  [7:0] pending_ld;	// reload requested, served at the channel's next turn
reg        sign;
reg [14:0] s_env;
reg [18:0] s_panL, s_panR;
reg [18:0] s_mixL, s_mixR;
reg        START, LOOPE;
reg        rewound;   // this channel was rewound to LS in this step
reg  [1:0] mwait;

wire [26:0] nxtaddr;
wire  [2:0] area;
wire        cint;

// DEFECT FIXED: in the original `intrq` was NOT driven anywhere. `intrqb` was
// computed -- it rises on the channel that makes the interrupt, it clears on
// intclr -- but the assignment to the output did not exist in the whole file
// (Quartus said so: "object intrqb assigned a value but never read"). The
// result: the PCM interrupt status register the software reads through sndreg
// (`intpcmrq`) ALWAYS returned ZERO, so whoever tried to find out which
// channel had finished never did. It is the same defect as in pcmcreg, where
// the reset cleared the port instead of the register.
assign intrq   = intrqb;
assign chsel   = curch;
assign ramaddr = addr_q[26:11];

// Gain of the reference (rf5c68.cpp:37-48): c = a + b; if c leaves the 16-bit
// range the result is c/2 (division of C, truncated toward zero). `acc` is
// always within 16 bits, `v` is at most 15180, so c fits 19 bits.
function [18:0] gain19;
	input [18:0] acc;
	input        neg;
	input [13:0] v;
	reg signed [18:0] c;
	begin
		c = neg ? ($signed(acc) - $signed({5'd0, v})) : ($signed(acc) + $signed({5'd0, v}));
		if(c > 19'sd32767 || c < -19'sd32768)
			gain19 = (c + $signed({18'd0, c[18]})) >>> 1;
		else
			gain19 = c;
	end
endfunction

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		curch  <= 3'd0;
		state  <= ST_IDLE;
		pending <= 1'b0;
		intrqb <= 8'h00;
		lchon  <= 8'h00;
		pending_ld <= 8'h00;
		START  <= 1'b0;
		LOOPE  <= 1'b0;
		rewound <= 1'b0;
		ramrd  <= 1'b0;
		int    <= 1'b0;
		mwait  <= 2'd0;
		sign   <= 1'b0;
		s_env  <= 15'd0;
		s_panL <= 19'd0; s_panR <= 19'd0;
		s_mixL <= 19'd0; s_mixR <= 19'd0;
		sndoutL <= 16'd0; sndoutR <= 16'd0;
	end
	else begin
		pending_ld <= pending_ld | stld;
		if(intclr) begin
			intrqb <= 8'h00;
			int    <= 1'b0;
		end

		if(pcmsft) begin
			if(pcmon) begin
				// NO CHANNEL LOSES ITS TURN.
				// The round walks the eight channels in order, one memory read
				// each. When the reads are held up by the video and the CPU on
				// the same memory, the round can still be under way at the next
				// step; restarting from channel 0 regardless, as this did, left
				// the channels at the end of the queue unserved: their address
				// did not advance and their sound stood still, then came out
				// late and on top of the others. So a step that finds the round
				// still running does not cut it short: it is remembered, the
				// round is finished, and the next one starts from ST_SNDOUT.
				// The sample then comes out a little late instead of a channel
				// going quiet, which is the trade the hardware never has to make
				// because there nothing else reads that memory.
				if(state == ST_IDLE) begin
					curch   <= 3'd0;
					state   <= ST_CHCH;
					s_mixL  <= 19'd0;
					s_mixR  <= 19'd0;
					rewound <= 1'b0;
					mwait   <= 2'd1;
					pending <= 1'b0;
				end
				else pending <= 1'b1;
			end
			else begin
				// chip off (0x4F7 bit 7 clear): silence, as the reference adds no
				// wave when it is not playing (rf5c68.cpp IsPlaying, sound.cpp:388).
				// Before, the output kept the last sample as a DC level.
				sndoutL <= 16'd0;
				sndoutR <= 16'd0;
			end
		end
		else if(mwait != 0) mwait <= mwait - 2'd1;
		else begin
			case(state)
			ST_CHCH: begin
				// A channel starts from ST when it is switched on, or when the game
				// asked for a reload (pending_ld: ST written, or the channel left
				// off by a write of 0x4F8) -- the off-to-on edge alone is missed if
				// the channel goes off and on again between two of its turns.
				// A channel that is on but has FD = 0 does not move and is not
				// mixed, as in the reference; it used to be mixed as a constant
				// level taken from one byte, eating the headroom of the others.
				if(chon && (!lchon[curch] || pending_ld[curch])) begin
					START <= 1'b1;
					state <= ST_ADDRCALC;
					mwait <= 2'd1;
				end
				else if(chon && FD != 16'd0) begin
					ramrd <= 1'b1;
					state <= ST_MEMREAD;
					mwait <= 2'd1;
				end
				else begin
					// Channel off: its address does not move and it raises no
					// interrupt (MAME rf5c68.cpp: only chan.enable; Tsugaru
					// rf5c68.cpp:339-342: only the channels with the on/off bit
					// clear advance). Before, it went through ST_ADDRCALC, so a
					// switched-off channel kept walking the wave RAM at FD per
					// step and fired the interrupt of every region it crossed.
					START   <= 1'b0;
					LOOPE   <= 1'b0;
					rewound <= 1'b0;
					if(curch < 3'd7) begin
						curch <= curch + 3'd1;
						state <= ST_CHCH;
					end
					else state <= ST_SNDOUT;
					mwait <= 2'd1;
				end
				lchon[curch] <= chon;
				pending_ld   <= (pending_ld & ~(8'd1 << curch)) | stld;
			end

			ST_MEMREAD: if(ramrval) begin
				ramrd <= 1'b0;
				sign  <= ramdata[7];
				s_env <= ramdata[6:0] * env;
				if(ramdata == 8'hff) begin	// loop-stop code
					// The reference (rf5c68.cpp:384-394, and MAME rf5c68.cpp the
					// same) rewinds to LS and plays the sample AT LS in this very
					// step. Before, the step gave no output and the LS sample came
					// one step later: one silent sample per pass of the loop, a
					// click at the loop rate on every looped waveform. Now the
					// address goes to LS and the channel is read again; if LS holds
					// a loop-stop code too the channel is silent and stays at LS.
					// A loop-stop code on the last byte of a 4KB bank raises the
					// interrupt of its region (rf5c68.cpp:384-391, Strike Commander
					// waits for it).
					// A channel that already sits at LS (fraction zero) and reads
					// the code there is the dead channel of the reference (removed
					// from the playing list, rf5c68.cpp:462-468): no rewind, no
					// second read, no interrupt, it just stays. Reading it twice
					// per step doubled the SDRAM reads of every finished sound
					// (16 per step instead of 8) and, with LS on the last byte of
					// a bank, raised the interrupt at every step.
					if(!rewound && addr_q != {LS, 11'd0}) begin
						if(addr_q[22:11] == 12'hFFF && intmsk[addr_q[26:24]]) begin
							intrqb[addr_q[26:24]] <= 1'b1;
							int <= 1'b1;
						end
						// addr_array[curch] <= {LS, 11'd0}: see the RAM below
						rewound <= 1'b1;
						state   <= ST_CHCH;
						mwait   <= 2'd2;
					end
					else begin
						LOOPE <= 1'b1;	// at LS: stays there, no output
						state <= ST_ADDRCALC;
						mwait <= 2'd1;
					end
				end
				else begin
					LOOPE <= 1'b0;
					state <= ST_ENV;
				end
			end

			ST_ENV: begin
				s_panL <= s_env * panL;
				s_panR <= s_env * panR;
				state  <= ST_MIX;
			end

			ST_MIX: begin
				// One channel at full scale is 127*15*255 >> 5 = 15180, the same
				// as the reference (rf5c68.cpp:407-415: >>4 then *4096/8192) and
				// as MAME ((sample*lv)>>5). The channels are summed with the Gain
				// of the reference (rf5c68.cpp:37-48): when the running sum leaves
				// the 16-bit range it is halved. So the sum always fits 16 bits and
				// the output takes it as it is: the /4 that was here before made
				// every sample four times lower than in the reference.
				s_mixL <= gain19(s_mixL, sign, s_panL[18:5]);
				s_mixR <= gain19(s_mixR, sign, s_panR[18:5]);
				state <= ST_ADDRCALC;
			end

			ST_ADDRCALC: begin
				// addr_array[curch] <= nxtaddr: see the RAM below
				// DEFECT FIXED, and the most serious of this module. In the
				// original `START` was set to '1' when a channel went from off
				// to on, and cleared ONLY at reset: from the first channel that
				// turned on, it stayed high for ever. With START high
				// pcmaddrcalc always returns ST -- the start address -- so
				// EVERY channel repeated its first sample endlessly, and the
				// interrupt never fired because with START the output is forced
				// to zero.
				// `LOOPE` had a smaller problem of the same kind: it was
				// cleared only inside ST_MEMREAD, and a channel that is OFF
				// skips that state (ST_CHCH comes straight here), so the flag
				// of the previous channel was applied to the next one.
				// Here both are cleared AFTER the address has been computed:
				// nxtaddr still uses the old values, and the next channel
				// starts clean.
				START <= 1'b0;
				LOOPE <= 1'b0;
				rewound <= 1'b0;
				if(cint && intmsk[area]) begin
					intrqb[area] <= 1'b1;
					int          <= 1'b1;
				end
				if(curch < 3'd7) begin
					curch <= curch + 3'd1;
					state <= ST_CHCH;
					// DEFECT CORRECTED, inherited from the original VHDL.
					// The channel registers come from sndreg through a mux whose
					// select is REGISTERED (sndreg.sv:207, `ipcmch <= chin`), so
					// env/pan/FD/LS/ST/CHON follow curch one clock late. Every other
					// path into ST_CHCH waits one cycle (pcmsft, the off-channel
					// branch, the rewind), but this one did not: ST_CHCH ran on the
					// very next clock and read CHON of the PREVIOUS channel. Channel
					// k was served as on or off according to channel k-1: the sound
					// the game started on channel k came out of channel k+1 with the
					// stale registers of k+1 (its previous sound, its FD, its ENV and
					// PAN), and `lchon` stored the wrong bit as well. One wait cycle,
					// as on the other paths.
					mwait <= 2'd1;
				end
				else state <= ST_SNDOUT;
			end

			ST_SNDOUT: begin
				// within 16 bits by construction (gain19), no /4 and no saturation
				sndoutL <= s_mixL[15:0];
				sndoutR <= s_mixR[15:0];
				// a step that arrived while this round was running starts the
				// next one here, so the eight channels keep their turn
				if(pending) begin
					curch   <= 3'd0;
					state   <= ST_CHCH;
					s_mixL  <= 19'd0;
					s_mixR  <= 19'd0;
					rewound <= 1'b0;
					mwait   <= 2'd1;
					pending <= 1'b0;
				end
				else state <= ST_IDLE;
			end

			default: state <= ST_IDLE;
			endcase
		end
	end
end

// The writes of the machine above, at the edges it made them: the rewind of
// ST_MEMREAD and the step of ST_ADDRCALC, both at curch. The machine runs a
// state only with pcmsft low and mwait at zero, and no state in reset.
wire addr_we_rew = (state == ST_MEMREAD) && ramrval && (ramdata == 8'hff)
                   && !rewound && (addr_q != {LS, 11'd0});
wire addr_we_nxt = (state == ST_ADDRCALC);
wire addr_we     = !pcmsft && (mwait == 2'd0) && (addr_we_rew || addr_we_nxt);

always @(posedge clk) begin
	if(addr_we) addr_array[curch] <= addr_we_nxt ? nxtaddr : {LS, 11'd0};
	addr_q <= addr_array[curch];
end

pcmaddrcalc addrc (
	.curaddr(addr_q),
	.ST(ST), .FD(FD), .LS(LS),
	.START(START), .LOOPE(LOOPE),
	.nxtaddr(nxtaddr),
	.realaddr(),
	.area(area),
	.int_o(cint));

endmodule
