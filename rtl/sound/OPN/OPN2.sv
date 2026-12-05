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
// OPN2 -- the two FM blocks of the YM2612 of the FM Towns, with timers A/B,
// the status and the register initialisation sequence.
//
// From the original VHDL, ports identical name by name and in the same order.
//
// Two instances of `OPNFM` (three channels each, six in all) with their own
// keys, mixed by `average`.
//
// At power-up the module writes by itself all the registers from 0x30 to 0xFF
// (value 0x00, except 0xB4-0xB6 which go to 0xC0 = both channels open): while
// it lasts, BUSY is high and it is bit 7 of the status.
//============================================================================

module OPN2 #(
	parameter res = 16
)(
	input       [7:0] DIN,
	output      [7:0] DOUT,
	output            DOE,
	input             CSn,
	input       [1:0] ADR,
	input             RDn,
	input             WRn,
	output            INTn,

	output [res-1:0]  sndL,
	output [res-1:0]  sndR,

	input             clk,
	input             cpuclk,
	input             sft,
	input             rstn
);

localparam int FSLENGTH = 198;

reg  [7:0] CPU_RADR0, CPU_RADR1, CPU_WDAT;
reg        CPU_RWR0,  CPU_RWR1;
reg        BUSY;
reg  [1:0] FLAG;
reg        TARST, TBRST, TAEN, TBEN, TALD, TBLD;
reg  [9:0] TARDAT, TACOUNT;
reg  [7:0] TBRDAT, TBCOUNT;
reg  [1:0] C3M;
reg        intbgn, intend;
reg  [7:0] fscount;
reg        FMSTATE;	// 0 = idle, 1 = timer counting
reg        fmsft;
reg  [3:0] TBPS;
reg        TALD_d, TBLD_d;	// LOAD bits one clock ago, for the rising edge
reg  [3:0] Key1, Key2, Key3, Key4, Key5, Key6;
reg  [4:0] STATEMSK, IRQE;
reg        SCH;

localparam FS_IDLE = 1'b0, FS_TIMER = 1'b1;

wire [15:0] fmsndL0, fmsndR0, fmsndL1, fmsndR1;
wire [res-1:0] fmsndL, fmsndR;

//----------------------------------------------------------------------------
// RESET RELEASE, SYNCHRONISED PER DOMAIN.
// The module has logic on clk and on cpuclk but one reset port, which comes
// from yet another domain. The assertion stays asynchronous and immediate; the
// RELEASE is taken again by two flip-flops in the right domain, otherwise the
// registers of the two sides leave reset at unrelated moments.
//----------------------------------------------------------------------------
/* verilator lint_off SYNCASYNCNET */
reg [1:0] rstn_clk_sr, rstn_cpu_sr;
always @(posedge clk or negedge rstn) begin
	if(!rstn) rstn_clk_sr <= 2'b00;
	else      rstn_clk_sr <= {rstn_clk_sr[0], 1'b1};
end
always @(posedge cpuclk or negedge rstn) begin
	if(!rstn) rstn_cpu_sr <= 2'b00;
	else      rstn_cpu_sr <= {rstn_cpu_sr[0], 1'b1};
end
wire rstn_clk = rstn_clk_sr[1];
wire rstn_cpu = rstn_cpu_sr[1];
/* verilator lint_on SYNCASYNCNET */

//----------------------------------------------------------------------------
// Divider that makes the pulse of the FM synthesis
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn_clk) begin
	if(!rstn_clk) begin
		fmsft   <= 1'b0;
		fscount <= FSLENGTH[7:0] - 8'd1;
	end
	else if(sft) begin
		fmsft <= 1'b0;
		if(fscount > 0) fscount <= fscount - 8'd1;
		else begin fmsft <= 1'b1; fscount <= FSLENGTH[7:0] - 8'd1; end
	end
end

//----------------------------------------------------------------------------
// Registers, on the CPU side
//----------------------------------------------------------------------------
always @(posedge cpuclk or negedge rstn_cpu) begin
	if(!rstn_cpu) begin
		// the sweep increments before it writes: start one below 0x30, or 0x30
		// (DT/MULTI of operator 1 of channels 1 and 4) is never initialised
		CPU_RADR0 <= 8'h2f;
		CPU_RADR1 <= 8'h2f;
		BUSY      <= 1'b1;
		CPU_RWR0  <= 1'b0;
		CPU_RWR1  <= 1'b0;
		TARST     <= 1'b0;
		TBRST     <= 1'b0;
		TAEN      <= 1'b0;
		TBEN      <= 1'b0;
		TARDAT    <= 10'd0;
		TBRDAT    <= 8'h00;
		Key1      <= 4'h0;
		Key2      <= 4'h0;
		Key3      <= 4'h0;
		CPU_WDAT  <= 8'h00;
		SCH       <= 1'b0;
		IRQE      <= 5'b11111;
		STATEMSK  <= 5'b11100;
		// DEFECT FIXED: these six were not in the reset list of the original.
		//   Key4/5/6 are the keys of the SECOND FM block: at power-up its
		//   key-on state was undefined.
		//   TALD/TBLD decide whether the timer counts or reloads, and until the
		//   software writes register 0x27 the behaviour of the two timers was
		//   undefined.
		//   C3M goes straight to the first FM block.
		Key4      <= 4'h0;
		Key5      <= 4'h0;
		Key6      <= 4'h0;
		TALD      <= 1'b0;
		TBLD      <= 1'b0;
		C3M       <= 2'b00;
	end
	else begin
		CPU_RWR0 <= 1'b0;
		CPU_RWR1 <= 1'b0;
		TARST    <= 1'b0;
		TBRST    <= 1'b0;

		if(BUSY) begin
			// initialisation: the whole register map is walked
			if(CPU_RADR0 != 8'hff) begin
				CPU_RADR0 <= CPU_RADR0 + 8'h01;
				CPU_RADR1 <= CPU_RADR1 + 8'h01;
				case(CPU_RADR0 + 8'h01)
				8'hb4, 8'hb5, 8'hb6: CPU_WDAT <= 8'hc0;	// both channels open
				default:             CPU_WDAT <= 8'h00;
				endcase
				CPU_RWR0 <= 1'b1;
				CPU_RWR1 <= 1'b1;
			end
			else begin
				CPU_RADR0 <= 8'h00;
				CPU_RADR1 <= 8'h00;
				BUSY      <= 1'b0;
			end
		end
		else if(!CSn && !WRn) begin
			case(ADR)
			2'b00: CPU_RADR0 <= DIN;
			2'b10: CPU_RADR1 <= DIN;
			2'b01: begin
				CPU_RWR0 <= 1'b1;
				CPU_WDAT <= DIN;
				case(CPU_RADR0)
				8'h24: TARDAT[9:2] <= DIN;
				8'h25: TARDAT[1:0] <= DIN[1:0];
				8'h26: TBRDAT      <= DIN;
				8'h27: begin
					TALD  <= DIN[0];
					TBLD  <= DIN[1];
					TAEN  <= DIN[2];
					TBEN  <= DIN[3];
					TARST <= DIN[4];
					TBRST <= DIN[5];
					C3M   <= DIN[7:6];
				end
				8'h28: begin	// key on/off
					// THE CHANNEL OF A KEY ON/OFF IS FIXED, IT DOES NOT DEPEND
					// ON ANY OTHER REGISTER. The reference decodes it with a
					// table (ym2612.cpp:477-479): 0,1,2 are channels 1..3,
					// 4,5,6 are channels 4..6, and 3 and 7 are not channels at
					// all. Here 4,5,6 went to channels 4..6 only when SCH was
					// set, and SCH is bit 7 of register 0x29, which belongs to
					// the YM2608 and not to the YM2612: no FM Towns software
					// writes it, so it stayed at zero and every note meant for
					// channels 4, 5 and 6 landed on 1, 2 and 3 instead, on top
					// of the note already playing there. Six voices squeezed
					// into three, which is a piece of music coming apart.
					case(DIN[2:0])
					3'b000: Key1 <= DIN[7:4];
					3'b001: Key2 <= DIN[7:4];
					3'b010: Key3 <= DIN[7:4];
					3'b100: Key4 <= DIN[7:4];
					3'b101: Key5 <= DIN[7:4];
					3'b110: Key6 <= DIN[7:4];
					default: ;	// 3 and 7 are not channels
					endcase
				end
				8'h29: begin SCH <= DIN[7]; IRQE <= DIN[4:0]; end
				default: ;
				endcase
			end
			2'b11: begin CPU_RWR1 <= 1'b1; CPU_WDAT <= DIN; end
			default: ;
			endcase
		end
	end
end

//----------------------------------------------------------------------------
// Status read. 0x4D8 (ADR=00) and 0x4DC (ADR=10) BOTH return the status --
// in Tsugaru (sound.cpp:205-212) 0x4DC falls into the 0x4D8 case. Sim City
// 2000 waits for bit 7 of 0x4DC to drop: if that port returned 0xFF the game
// would loop forever.
//----------------------------------------------------------------------------
wire [7:0] STATUS = {BUSY, 5'b00000, FLAG};

assign DOUT = (ADR == 2'b00 || ADR == 2'b10) ? STATUS : 8'h00;
assign DOE  = (!CSn && !RDn && (ADR == 2'b00 || ADR == 2'b10));
assign INTn = ~(FLAG[1] | FLAG[0]);

// Bits 6..2 of the status stay ZERO, as in the real YM2612. Tsugaru returns
// 0b01111100 with those bits at ONE: its own choice, and on the hardware with
// those bits high the BIOS did not reach the CD screen. Bit 7 is BUSY, which
// here is only the initialisation flag -- high at reset, low once the default
// registers have been written -- so in normal running it is zero, which is
// what Sim City 2000 waits for.

//----------------------------------------------------------------------------
// The two FM blocks and the mixer
//----------------------------------------------------------------------------
OPNFM #(.res(res)) FM0 (
	.CPU_RADR(CPU_RADR0), .CPU_RWR(CPU_RWR0), .CPU_WDAT(CPU_WDAT),
	.CPU_RDAT(), .CPU_RWAIT(),
	.KEY1(Key1), .KEY2(Key2), .KEY3(Key3), .C3M(C3M),
	.fmsft(fmsft), .sndL(fmsndL0), .sndR(fmsndR0),
	.INITDONE(~BUSY), .clk(clk), .cpuclk(cpuclk), .sft(sft), .rstn(rstn));

OPNFM #(.res(res)) FM1 (
	.CPU_RADR(CPU_RADR1), .CPU_RWR(CPU_RWR1), .CPU_WDAT(CPU_WDAT),
	.CPU_RDAT(), .CPU_RWAIT(),
	.KEY1(Key4), .KEY2(Key5), .KEY3(Key6), .C3M(2'b00),
	.fmsft(fmsft), .sndL(fmsndL1), .sndR(fmsndR1),
	.INITDONE(~BUSY), .clk(clk), .cpuclk(cpuclk), .sft(sft), .rstn(rstn));

average #(.datwidth(res)) fmmixL (.INA(fmsndL0), .INB(fmsndL1), .OUTQ(fmsndL));
average #(.datwidth(res)) fmmixR (.INA(fmsndR0), .INB(fmsndR1), .OUTQ(fmsndR));

assign sndL = fmsndL;
assign sndR = fmsndR;

//----------------------------------------------------------------------------
// Sequence of the timer pulse
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn_clk) begin
	if(!rstn_clk) begin
		FMSTATE <= FS_IDLE;
		intbgn  <= 1'b0;
	end
	else if(!BUSY && sft) begin
		intbgn <= 1'b0;
		case(FMSTATE)
		FS_IDLE:  if(fmsft)  begin FMSTATE <= FS_TIMER; intbgn <= 1'b1; end
		FS_TIMER: if(intend)       FMSTATE <= FS_IDLE;
		endcase
	end
end

//----------------------------------------------------------------------------
// Timer A (10 bits, one step per FM pulse) and timer B (8 bits, one step every 16)
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn_clk) begin
	if(!rstn_clk) begin
		TBPS    <= 4'd0;
		TALD_d  <= 1'b0;
		TBLD_d  <= 1'b0;
		intend  <= 1'b0;
		TACOUNT <= 10'd0;
		TBCOUNT <= 8'h00;
		FLAG    <= 2'b00;
	end
	else begin
		// DEFECT CORRECTED. TARST/TBRST are one-clock pulses made by the
		// CPU write block (register 0x27 bits 4/5): they were looked at only in
		// the clocks where `sft` is high, 2 of every 5 at 25 MHz, so most flag
		// resets of the software were lost, the flag stayed set, INTn stayed low
		// and the sound interrupt (INT13) re-entered as soon as the handler
		// returned: every driver paced by the timer flag (music tempo, PCM
		// streaming, software envelopes) ran at a multiple of its speed. The
		// reference clears the flag at the write (ym2612.cpp:465-471). Now the
		// resets are applied at every clock; an overflow in the same clock wins.
		if(TARST)   FLAG[0] <= 1'b0;
		if(TBRST)   FLAG[1] <= 1'b0;
		if(!BUSY && sft) begin
		intend <= 1'b0;

		if(FMSTATE == FS_TIMER && intbgn) begin
			if(TALD) begin
				if(TACOUNT == 10'h3ff) begin
					if(TAEN) FLAG[0] <= 1'b1;
					TACOUNT <= TARDAT;
				end
				else TACOUNT <= TACOUNT + 10'd1;
			end

			if(TBPS != 0) TBPS <= TBPS - 4'd1;
			else begin
				TBPS <= 4'd15;
				if(TBLD) begin
					if(TBCOUNT == 8'hff) begin
						if(TBEN) FLAG[1] <= 1'b1;
						TBCOUNT <= TBRDAT;
					end
					else TBCOUNT <= TBCOUNT + 8'd1;
				end
			end
			intend <= 1'b1;
		end
		end
		// LOAD starts a timer from its reload value, at the write. The counter
		// used to be reloaded only while LOAD was low and only on a prescaler
		// step, so the first period of timer B after a LOAD could be off by up
		// to 16 samples -- at the start of Monkey Island 2's music, 81,92 ms
		// instead of 11,20 ms.
		TALD_d <= TALD;
		TBLD_d <= TBLD;
		if(TALD && !TALD_d) TACOUNT <= TARDAT;
		if(TBLD && !TBLD_d) begin
			TBCOUNT <= TBRDAT;
			TBPS    <= 4'd15;
		end
	end
end

endmodule
