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
// sndreg -- the audio registers of the FM Towns (0x4E0-0x4FB): volumes, PCM
// channels, interrupt masks and status. The CPU reaches them as I/O
// ports.
//
// From the original VHDL, ports identical name by name and in the same order.
//
// It sits between the CPU and `pcm5c68`: the parameters of the selected
// channel (`chin`) come out of here as env/panL/panR/FD/LS/ST/CHON, and the
// mask and the status of the PCM interrupts go back. `readdetect` is a
// library module: it detects the read of a port to make the pulse that
// empties the FIFO or clears the interrupt status.
//============================================================================

module sndreg
(
	input             cs,
	input       [2:0] addr,
	input             rd,
	input             wr,
	input       [3:0] byteen,
	output     [31:0] rddat,
	input      [31:0] wrdat,
	output            doe,

	output      [6:0] vol00,
	output      [6:0] vol01,
	output      [6:0] vol02,
	output      [6:0] vol03,
	output      [6:0] vol10,
	output      [6:0] vol11,
	output      [6:0] vol12,
	output      [6:0] vol13,
	// the CD channels of the second electric volume with their flags, for the
	// volume law of the reference: {EN, C0, C32, vol}
	output      [8:0] cdvolL,
	output      [8:0] cdvolR,

	input       [7:0] adsmplin,
	input             adsflag,
	output            fiford,
	output reg        fifoclr,

	input             intfm,
	input             intpcm,

	output      [7:0] intpcmmsk,
	input       [7:0] intpcmrq,
	output            intpcmclr,

	output            ledoff,
	output            mute,

	input       [2:0] chin,
	output      [7:0] env,
	output      [3:0] panL,
	output      [3:0] panR,
	output     [15:0] FD,
	output     [15:0] LS,
	output      [7:0] ST,
	output            CHON,

	output reg  [3:0] BNKSEL,
	output reg        PCMON,
	output reg  [7:0] stld,		// reload the read pointer of these channels from ST

	input             clk,
	input             rstn
);

reg  [7:0] ENVRAM  [0:7];
reg  [3:0] PANLRAM [0:7];
reg  [3:0] PANRRAM [0:7];
reg  [7:0] FDH [0:7], FDL [0:7], LSH [0:7], LSL [0:7], STb [0:7];
reg  [5:0] VOLRAM0 [0:3], VOLRAM1 [0:3];

reg  [3:0] volEN0,  volEN1;
reg  [3:0] volC320, volC321;
reg  [3:0] volC00,  volC01;

reg  [7:0] CHONOFFb;
reg  [1:0] volsel0, volsel1;
reg  [2:0] pcmsel;
reg  [7:0] pcmimask;
reg  [2:0] ipcmch;
// 0x4EC (TOWNSIO_SOUND_AUDIO) stored whole, as the reference
// (sound.cpp:112-114 and 238-240: audioFlag=data&0xff, read back the same).
reg  [7:0] audiob;

integer i;

//----------------------------------------------------------------------------
// Scritture
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		// reset of the electric volumes as the reference (towns.h:182-183:
		// EN=true, C32=false, C0=false, vol=31). Before, every channel came up
		// disabled with volume 0.
		for(i=0;i<4;i=i+1) begin VOLRAM0[i] <= 6'd31; VOLRAM1[i] <= 6'd31; end
		// All eight PCM channels start OFF. CHONOFFb is active low, so 0x00 left
		// them all enabled at reset: the first sound on a channel then began at
		// address 0 instead of its own start address, because no off-to-on edge
		// ever happened. The reference starts with every channel stopped.
		CHONOFFb <= 8'hFF;
		volsel0  <= 2'd0;  volsel1  <= 2'd0;
		volEN0   <= 4'hF;  volEN1   <= 4'hF;
		volC00   <= 4'd0;  volC01   <= 4'd0;
		volC320  <= 4'd0;  volC321  <= 4'd0;
		pcmsel   <= 3'd0;
		pcmimask <= 8'h00;
		audiob   <= 8'h00;
		BNKSEL   <= 4'd0;
		fifoclr  <= 1'b0;
		PCMON    <= 1'b0;
		stld     <= 8'h00;
	end
	else begin
		fifoclr <= 1'b0;
		stld    <= 8'h00;
		if(cs && wr) begin
			case(addr)
			3'b000: begin	// 0x4E0-0x4E3: volumes, two banks
				if(byteen[0]) VOLRAM0[volsel0] <= wrdat[5:0];
				if(byteen[1]) begin
					volC320[wrdat[9:8]] <= wrdat[12];
					volC00 [wrdat[9:8]] <= wrdat[11];
					volEN0 [wrdat[9:8]] <= wrdat[10];
					volsel0 <= wrdat[9:8];
				end
				if(byteen[2]) VOLRAM1[volsel1] <= wrdat[21:16];
				if(byteen[3]) begin
					volC321[wrdat[25:24]] <= wrdat[28];
					volC01 [wrdat[25:24]] <= wrdat[27];
					volEN1 [wrdat[25:24]] <= wrdat[26];
					volsel1 <= wrdat[25:24];
				end
			end
			3'b010: begin	// 0x4E8-0x4EB
				if(byteen[0]) fifoclr  <= 1'b1;
				if(byteen[2]) pcmimask <= wrdat[23:16];
			end
			3'b011: begin	// 0x4EC-0x4EF
				if(byteen[0]) audiob <= wrdat[7:0];
			end
			3'b100: begin	// 0x4F0-0x4F3: parameters of the selected channel
				if(byteen[0]) ENVRAM [pcmsel] <= wrdat[7:0];
				if(byteen[1]) begin
					PANRRAM[pcmsel] <= wrdat[15:12];
					PANLRAM[pcmsel] <= wrdat[11:8];
				end
				if(byteen[2]) FDL[pcmsel] <= wrdat[23:16];
				if(byteen[3]) FDH[pcmsel] <= wrdat[31:24];
			end
			3'b101: begin	// 0x4F4-0x4F7
				if(byteen[0]) LSL[pcmsel] <= wrdat[7:0];
				if(byteen[1]) LSH[pcmsel] <= wrdat[15:8];
				if(byteen[2]) begin
					STb[pcmsel] <= wrdat[23:16];
					// Writing ST reloads the read pointer of a channel that is off
					// (MAME rf5c68.cpp:251). The core used to load it only on the
					// off-to-on edge it happened to see, so a channel switched off and
					// on again between two of its turns went on with the old sound.
					stld <= (8'd1 << pcmsel) & CHONOFFb;
				end
				if(byteen[3]) begin
					if(wrdat[30]) pcmsel <= wrdat[26:24];
					else          BNKSEL <= wrdat[27:24];
					PCMON <= wrdat[31];
				end
			end
			3'b110: begin	// 0x4F8-0x4FB
				if(byteen[0]) begin
					CHONOFFb <= wrdat[7:0];
					// every channel this write leaves off reloads from ST
					// (MAME rf5c68.cpp:267-268)
					stld     <= wrdat[7:0];
				end
			end
			default: ;
			endcase
		end
	end
end

//----------------------------------------------------------------------------
// Riletture
//----------------------------------------------------------------------------
wire [7:0] vol0data = {2'b00, VOLRAM0[volsel0]};
wire [7:0] vol1data = {2'b00, VOLRAM1[volsel1]};

wire [7:0] vol0com = {3'b000, volC320[volsel0], volC00[volsel0], volEN0[volsel0], volsel0};
// DEFECT FIXED: the original read `volEN0` here, not `volEN1` -- a copy and
// paste from the line above. Whoever read back the command register of
// volume 1 got the enable bit of channel 0. That it is volEN1 is told by the
// other two items of the same line, volC321 and volC01, and by the write
// just above, which in the byteen[3] branch writes exactly volEN1.
wire [7:0] vol1com = {3'b000, volC321[volsel1], volC01[volsel1], volEN1[volsel1], volsel1};

wire [7:0] intreg = {4'b0000, intpcm, 2'b00, intfm};

// 0x4E8 = SOUND_SAMPLING_FLAGS, 0x4E9 = SOUND_INT_REASON (Tsugaru sound.cpp):
// bit0 = timer A/B of the FM, bit3 = PCM interrupt. The ISR is shared and
// uses these bits to tell the two sources apart.
assign rddat = (addr == 3'b000) ? {vol1com, vol1data, vol0com, vol0data}       :
               (addr == 3'b001) ? {adsmplin, 24'h000000}                        :
               (addr == 3'b010) ? {intpcmrq, pcmimask, intreg, 7'b0000000, adsflag} :
               (addr == 3'b011) ? {24'h000000, audiob}                          :
                                  32'hffffffff;

assign doe       = (cs && rd);
assign intpcmmsk = pcmimask;
// DEFECT FIXED (already in the original): 0x4EC was written with bit 6 ->
// loffb and bit 7 -> muteb, but READ BACK with loffb in bit 7 and muteb in
// bit 6. A read-modify-write swapped the two bits at every round. And bits
// 5:0 were lost, while the reference reads them back.
// Bit 6 is the one that matters: in Tsugaru FM, PCM and CD-DA come out only
// if (audioFlag & 64) (sound.cpp:375, 394, 420, 430). In the top `ledoff` is
// this enable.
assign ledoff    = audiob[6];
assign mute      = audiob[7];

//----------------------------------------------------------------------------
// Parameters of the channel the PCM generator is serving
//----------------------------------------------------------------------------
// The six parameter RAMs are read as `q <= RAM[chin]`, the channel taken at
// the edge and the data out in the clock after, together with the pan and
// CHON that still go through ipcmch (see PATRAM.sv: indexing the array with
// the registered channel made Quartus add a bypass to each RAM). A parameter
// written in the very clock the PCM reads that channel is seen one clock
// later.
reg [7:0] env_q, fdh_q, fdl_q, lsh_q, lsl_q, st_q;

always @(posedge clk) begin
	ipcmch <= chin;
	env_q  <= ENVRAM[chin];
	fdh_q  <= FDH[chin];
	fdl_q  <= FDL[chin];
	lsh_q  <= LSH[chin];
	lsl_q  <= LSL[chin];
	st_q   <= STb[chin];
end

assign env  = env_q;
assign panL = PANLRAM[ipcmch];
assign panR = PANRRAM[ipcmch];
assign FD   = {fdh_q, fdl_q};
assign LS   = {lsh_q, lsl_q};
assign ST   = st_q;
assign CHON = ~CHONOFFb[ipcmch];

//----------------------------------------------------------------------------
// Pulses made by the READ of a port: emptying of the FIFO and clearing of the
// PCM interrupt status.
//----------------------------------------------------------------------------
readdetect #(.addrwidth(3)) fiforddet (
	.cs(cs), .addr(addr), .addrsel(3'b001), .rd(rd),
	.bytesel(byteen), .bselmsk(4'b1000),
	.detect(fiford), .clk(clk), .rstn(rstn));

readdetect #(.addrwidth(3)) intredet (
	.cs(cs), .addr(addr), .addrsel(3'b010), .rd(rd),
	.bytesel(byteen), .bselmsk(4'b1000),
	.detect(intpcmclr), .clk(clk), .rstn(rstn));

//----------------------------------------------------------------------------
// Volumes to the mixer: off if not enabled, maximum if the "compression" bit
// is on, otherwise the programmed value.
//----------------------------------------------------------------------------
assign vol00 = !volEN0[0] ? 7'd0 : volC00[0] ? 7'h7f : {volC320[0], VOLRAM0[0]};
assign vol01 = !volEN0[1] ? 7'd0 : volC00[1] ? 7'h7f : {volC320[1], VOLRAM0[1]};
assign vol02 = !volEN0[2] ? 7'd0 : volC00[2] ? 7'h7f : {volC320[2], VOLRAM0[2]};
assign vol03 = !volEN0[3] ? 7'd0 : volC00[3] ? 7'h7f : {volC320[3], VOLRAM0[3]};
assign vol10 = !volEN1[0] ? 7'd0 : volC01[0] ? 7'h7f : {volC321[0], VOLRAM1[0]};
assign vol11 = !volEN1[1] ? 7'd0 : volC01[1] ? 7'h7f : {volC321[1], VOLRAM1[1]};
assign vol12 = !volEN1[2] ? 7'd0 : volC01[2] ? 7'h7f : {volC321[2], VOLRAM1[2]};
assign vol13 = !volEN1[3] ? 7'd0 : volC01[3] ? 7'h7f : {volC321[3], VOLRAM1[3]};
// CD left = channel 0 and right = channel 1 of the second volume
// (townsdef.h:749 TOWNS_ELEVOL_FOR_CD=1, :758-759 CD_LEFT=0, CD_RIGHT=1)
assign cdvolL = {volEN1[0], volC01[0], volC321[0], VOLRAM1[0]};
assign cdvolR = {volEN1[1], volC01[1], volC321[1], VOLRAM1[1]};

endmodule
