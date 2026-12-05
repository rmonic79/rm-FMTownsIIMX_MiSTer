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
// CRTCREG -- the CRTC registers (ports 0x440 address / 0x442-0x443 data).
//
// From the original VHDL, ports identical name by name and in the same order.
//
// Map of the bytes inside the 32-bit word addressed at 0x440:
//   bits  4:0  = address latch          -> port 0x440
//   bits 23:16 = LOW byte of register   -> port 0x442
//   bits 31:24 = HIGH byte of register  -> port 0x443
// and it is the same split the writes use (bsel[2] and bsel[3]).
//
// Downstream: all the outputs go to `tvideo` (timing and mixer) and to
// `videocont`. The reset values are NOT zeros: they are Tsugaru's defaults
// (crtc.cpp:207-211), a 640x400 raster at 24 kHz with two layers -- without
// them, at power-up the screen would stay black.
//
// Control registers 1 and 2 (0x1D, 0x1F) were not stored. They are kept and
// read back like the others (Tsugaru returns crtcReg[] for every address but
// the status), reset to Tsugaru's defCRTCReg: CR1 = 0003h, CR2 = 0150h.
//============================================================================

module CRTCREG
(
	input             cs,
	input       [3:0] bsel,
	input             rd,
	input             wr,
	output     [31:0] odat,
	input      [31:0] wdat,
	output            doe,

	output reg  [7:1] HSW1,
	output reg [10:1] HSW2,
	output reg [10:1] HST,
	output reg  [4:0] VST1,
	output reg  [4:0] VST2,
	output reg  [4:0] EET,
	output reg [10:0] VST,
	output reg [10:0] HDS0,
	output reg [10:0] HDE0,
	output reg [10:0] HDS1,
	output reg [10:0] HDE1,
	output reg [10:0] VDS0,
	output reg [10:0] VDE0,
	output reg [10:0] VDS1,
	output reg [10:0] VDE1,
	output reg [15:0] FA0,
	output reg [10:0] HAJ0,
	output reg [15:0] FO0,
	output reg [15:0] LO0,
	output reg [15:0] FA1,
	output reg [10:0] HAJ1,
	output reg [15:0] FO1,
	output reg [15:0] LO1,
	output reg [10:0] EHAJ,
	output reg [10:0] EVAJ,
	output reg  [3:0] ZV1,
	output reg  [3:0] ZH1,
	output reg  [3:0] ZV0,
	output reg  [3:0] ZH0,
	output reg  [1:0] CL0,
	output reg  [1:0] CL1,
	output reg        CEN0,
	output reg        CEN1,
	output reg        ESM0,
	output reg        ESM1,
	output reg        ESYN,
	output            START,
	// main clock of the CRTC, CR1 bits 1:0 (Databook I-4-32): 0 = 28.6363,
	// 1 = 24.5454, 2 = 25.175, 3 = 21.0525 MHz; the dot clock of tvideo
	output      [1:0] CLKSEL,

	input             DSPTV1,
	input             DSPTV0,
	input             DSPTH1,
	input             DSPTH0,
	input             FIELD,
	input             VSYNC,
	input             HSYNC,
	input             VIDIN,

	input             clk,
	input             rstn
);

reg [4:0] addr;
reg       STARTb;
reg [15:0] CR1, CR2;	// control registers 1 (0x1D) and 2 (0x1F)

assign START = STARTb;
assign CLKSEL = CR1[1:0];

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		// Defaults of Tsugaru defCRTCReg[32] (crtc.cpp:207-211): a valid raster
		// 640x400 at 24 kHz, two layers. Zeroing them would give a black screen.
		HSW1 <= 7'h20;          // 0x40 >> 1
		HSW2 <= 10'h190;        // 0x320 >> 1
		HST  <= 10'h1AF;        // 0x35F >> 1
		VST1 <= 5'h00;
		VST2 <= 5'h10;
		EET  <= 5'h00;
		VST  <= 11'h36F;
		HDS0 <= 11'h09C;
		HDE0 <= 11'h31C;
		HDS1 <= 11'h09C;
		HDE1 <= 11'h31C;
		VDS0 <= 11'h040;
		VDE0 <= 11'h360;
		VDS1 <= 11'h040;
		VDE1 <= 11'h360;
		FA0  <= 16'h0000;
		HAJ0 <= 11'h09C;
		FO0  <= 16'h0000;
		LO0  <= 16'h0050;
		FA1  <= 16'h0000;
		HAJ1 <= 11'h09C;
		FO1  <= 16'h0000;
		LO1  <= 16'h0050;
		EHAJ <= 11'h04A;
		EVAJ <= 11'h001;
		ZV1  <= 4'h0;
		ZH1  <= 4'h0;
		ZV0  <= 4'h0;
		ZH0  <= 4'h0;
		CL0  <= 2'b11;
		CL1  <= 2'b11;
		CEN0 <= 1'b0;
		CEN1 <= 1'b0;
		ESM0 <= 1'b0;
		ESM1 <= 1'b0;
		ESYN <= 1'b0;
		STARTb <= 1'b0;
		CR1  <= 16'h0003;
		CR2  <= 16'h0150;
		// DEFECT FIXED: `addr` was not in the reset. It is the latch that
		// chooses which register is written: with an undefined power-up value
		// the first write of the data byte, before the address one, went to a
		// random register -- and these registers are the raster timing.
		addr <= 5'd0;
	end
	else if(cs && wr) begin
		if(bsel[0]) addr <= wdat[4:0];

		if(bsel[2]) begin	// 0x442, low byte
			case(addr)
			5'b00000: HSW1        <= wdat[23:17];
			5'b00001: HSW2[7:1]   <= wdat[23:17];
			5'b00100: HST[7:1]    <= wdat[23:17];
			5'b00101: VST1        <= wdat[20:16];
			5'b00110: VST2        <= wdat[20:16];
			5'b00111: EET         <= wdat[20:16];
			5'b01000: VST[7:0]    <= wdat[23:16];
			5'b01001: HDS0[7:0]   <= wdat[23:16];
			5'b01010: HDE0[7:0]   <= wdat[23:16];
			5'b01011: HDS1[7:0]   <= wdat[23:16];
			5'b01100: HDE1[7:0]   <= wdat[23:16];
			5'b01101: VDS0[7:0]   <= wdat[23:16];
			5'b01110: VDE0[7:0]   <= wdat[23:16];
			5'b01111: VDS1[7:0]   <= wdat[23:16];
			5'b10000: VDE1[7:0]   <= wdat[23:16];
			5'b10001: FA0[7:0]    <= wdat[23:16];
			5'b10010: HAJ0[7:0]   <= wdat[23:16];
			5'b10011: FO0[7:0]    <= wdat[23:16];
			5'b10100: LO0[7:0]    <= wdat[23:16];
			5'b10101: FA1[7:0]    <= wdat[23:16];
			5'b10110: HAJ1[7:0]   <= wdat[23:16];
			5'b10111: FO1[7:0]    <= wdat[23:16];
			5'b11000: LO1[7:0]    <= wdat[23:16];
			5'b11001: EHAJ[7:0]   <= wdat[23:16];
			5'b11010: EVAJ[7:0]   <= wdat[23:16];
			5'b11011: begin ZH0 <= wdat[19:16]; ZV0 <= wdat[23:20]; end
			5'b11100: begin
				CL0  <= wdat[17:16];
				CL1  <= wdat[19:18];
				CEN0 <= wdat[20];
				CEN1 <= wdat[21];
				ESM0 <= wdat[22];
				ESM1 <= wdat[23];
			end
			5'b11101: CR1[7:0]    <= wdat[23:16];
			5'b11111: CR2[7:0]    <= wdat[23:16];
			default: ;
			endcase
		end

		if(bsel[3]) begin	// 0x443, high byte
			case(addr)
			// HSW2 bit 10: the original took only (9 downto 8) and bit 10 never
			// reached the register.
			5'b00001: HSW2[10:8]  <= wdat[26:24];
			5'b00100: HST[10:8]   <= wdat[26:24];
			5'b01000: VST[10:8]   <= wdat[26:24];
			5'b01001: HDS0[10:8]  <= wdat[26:24];
			5'b01010: HDE0[10:8]  <= wdat[26:24];
			5'b01011: HDS1[10:8]  <= wdat[26:24];
			5'b01100: HDE1[10:8]  <= wdat[26:24];
			5'b01101: VDS0[10:8]  <= wdat[26:24];
			5'b01110: VDE0[10:8]  <= wdat[26:24];
			5'b01111: VDS1[10:8]  <= wdat[26:24];
			5'b10000: VDE1[10:8]  <= wdat[26:24];
			5'b10001: FA0[15:8]   <= wdat[31:24];
			5'b10010: HAJ0[10:8]  <= wdat[26:24];
			5'b10011: FO0[15:8]   <= wdat[31:24];
			5'b10100: LO0[15:8]   <= wdat[31:24];
			5'b10101: FA1[15:8]   <= wdat[31:24];
			5'b10110: HAJ1[10:8]  <= wdat[26:24];
			5'b10111: FO1[15:8]   <= wdat[31:24];
			5'b11000: LO1[15:8]   <= wdat[31:24];
			5'b11001: EHAJ[10:8]  <= wdat[26:24];
			5'b11010: EVAJ[10:8]  <= wdat[26:24];
			5'b11011: begin ZH1 <= wdat[27:24]; ZV1 <= wdat[31:28]; end
			5'b11100: begin ESYN <= wdat[30]; STARTb <= wdat[31]; end
			5'b11101: CR1[15:8]   <= wdat[31:24];
			5'b11111: CR2[15:8]   <= wdat[31:24];
			default: ;
			endcase
		end
	end
end

//----------------------------------------------------------------------------
// READ BACK OF THE REGISTERS.
//
// The original returned ZERO for the data byte of every register: something
// came out only for address 11100 (the START bit alone) and for 11110 (the
// status). Whoever did read-modify-write on a CRTC register wrote zeros over
// it.
//
// Tsugaru (crtc.cpp, IOReadByte, TOWNSIO_CRTC_DATA_LOW) returns the real
// content -- `state.crtcReg[state.crtcAddrLatch]` -- with the comment: "It is
// supposed to be write-only, but 1 bit START and high-byte of FR can be read.
// Why not make all readable then."
//
// 11110 stays a case of its own: it is not a stored register but the STATUS
// (DSPTV/DSPTH/FIELD/VSYNC/HSYNC/VIDIN), and it stays where it was.
//----------------------------------------------------------------------------
reg [15:0] rdreg;
always @* begin
	case(addr)
	5'b00000: rdreg = {8'h00, HSW1, 1'b0};
	5'b00001: rdreg = {5'h00, HSW2, 1'b0};
	5'b00100: rdreg = {5'h00, HST,  1'b0};
	5'b00101: rdreg = {11'h000, VST1};
	5'b00110: rdreg = {11'h000, VST2};
	5'b00111: rdreg = {11'h000, EET};
	5'b01000: rdreg = {5'h00, VST};
	5'b01001: rdreg = {5'h00, HDS0};
	5'b01010: rdreg = {5'h00, HDE0};
	5'b01011: rdreg = {5'h00, HDS1};
	5'b01100: rdreg = {5'h00, HDE1};
	5'b01101: rdreg = {5'h00, VDS0};
	5'b01110: rdreg = {5'h00, VDE0};
	5'b01111: rdreg = {5'h00, VDS1};
	5'b10000: rdreg = {5'h00, VDE1};
	5'b10001: rdreg = FA0;
	5'b10010: rdreg = {5'h00, HAJ0};
	5'b10011: rdreg = FO0;
	5'b10100: rdreg = LO0;
	5'b10101: rdreg = FA1;
	5'b10110: rdreg = {5'h00, HAJ1};
	5'b10111: rdreg = FO1;
	5'b11000: rdreg = LO1;
	5'b11001: rdreg = {5'h00, EHAJ};
	5'b11010: rdreg = {5'h00, EVAJ};
	5'b11011: rdreg = {ZV1, ZH1, ZV0, ZH0};
	5'b11100: rdreg = {STARTb, ESYN, 6'b000000, ESM1, ESM0, CEN1, CEN0, CL1, CL0};
	5'b11101: rdreg = CR1;
	5'b11111: rdreg = CR2;
	default:  rdreg = 16'h0000;
	endcase
end

// status read at address 11110: not a register, the live signals
wire [7:0] state = {DSPTV1, DSPTV0, DSPTH1, DSPTH0, FIELD, VSYNC, HSYNC, VIDIN};

assign odat = (addr == 5'b11110) ? {state, 16'h0000, 3'b000, addr}
                                 : {rdreg, 8'h00, 3'b000, addr};
assign doe  = cs ? rd : 1'b0;

endmodule
