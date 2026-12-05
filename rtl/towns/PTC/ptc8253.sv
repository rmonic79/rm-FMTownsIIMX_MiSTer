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
// PTC8253 -- three-channel programmable timer, and PTC1ch, the single channel.
//
// From the original VHDL, ports identical name by name and in the same order;
// PTC1ch is internal.
//
// How the top uses them:
//   PTC0 (0x40-0x4F, CNTIN = sft_307k on the three channels, TRIG all high)
//        channels 0 and 1 -> timerint (tout0/tout1), that is the system
//        interrupts; channel 2 -> audio output (beep).
//   PTC1 (0x50-0x5F, CNTIN = sft_307k, sft_1229k, sft_307k, TRIG all high)
//        CNTOUT is read by nothing in the top.
//
// The gate: modes 0, 1 and 5 count only with TRIG high, and both timers have
// it high. Modes 2/6 and 3/7 here do NOT look at the gate. It is a divergence
// from the real chip -- on the 8253 a low gate also stops mode 2 and forces
// OUT high -- that does not show with TRIG always high.
//============================================================================

//----------------------------------------------------------------------------
// PTC1ch -- one channel
//----------------------------------------------------------------------------
module PTC1ch
(
	input            RD,
	input            WR,
	output     [7:0] RDAT,
	input      [7:0] WDAT,
	output           OE,

	input      [1:0] RWMODE,
	input            CNTLAT,
	input      [2:0] OPMODE,
	input            OPBCD,

	input            CNTIN,
	input            TRIG,
	output reg       CNTOUT,

	input            clk,
	input            rstn
);

reg [15:0] CURCOUNT;
reg [15:0] RETCOUNT;
reg [15:0] LATCOUNT;
reg        DATH_Ln;
reg  [1:0] LATHL;
reg        lRW3;
reg        CNTBGN;
reg        lTRIG;
reg        lRD, lWR;

//----------------------------------------------------------------------------
// Rising edge of the gate: restarts modes 1 and 5
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		CNTBGN <= 1'b0;
		lTRIG  <= 1'b0;
	end
	else begin
		CNTBGN <= (!lTRIG && TRIG);
		lTRIG  <= TRIG;
	end
end

//----------------------------------------------------------------------------
// Low/high access sequence and read latch
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		DATH_Ln <= 1'b0;
		lRD     <= 1'b0;
		lWR     <= 1'b0;
		lRW3    <= 1'b0;
		// DEFECT FIXED: LATHL was not in the reset of the original. It is the
		// flag that says "return the LATCHED value instead of the live
		// counter": with an undefined power-up value the first reads of the
		// counter could return the latch (zero) instead of the real count.
		LATHL   <= 2'b00;
	end
	else begin
		if(CNTLAT) LATHL <= 2'b11;

		case(RWMODE)
		2'b11: begin	// first the low byte, then the high
			if(!lRW3)                            DATH_Ln <= 1'b0;
			else if((lRD && !RD) || (lWR && !WR)) DATH_Ln <= ~DATH_Ln;
			if(lRD && !RD) begin
				if(!DATH_Ln) LATHL[0] <= 1'b0;
				else         LATHL[1] <= 1'b0;
			end
			lRW3 <= 1'b1;
		end
		2'b10: begin	// high byte only
			DATH_Ln <= 1'b1;
			if(lRD && !RD) LATHL[1] <= 1'b0;
			lRW3 <= 1'b0;
		end
		2'b01: begin	// low byte only
			DATH_Ln <= 1'b0;
			if(lRD && !RD) LATHL[0] <= 1'b0;
			lRW3 <= 1'b0;
		end
		default: lRW3 <= 1'b0;
		endcase

		lRD <= RD;
		lWR <= WR;
	end
end

always @(posedge clk or negedge rstn) begin
	if(!rstn)       LATCOUNT <= 16'd0;
	else if(CNTLAT) LATCOUNT <= CURCOUNT;
end

//----------------------------------------------------------------------------
// Decrement, binary or BCD
//----------------------------------------------------------------------------
reg [15:0] DECVAL;
always @* begin
	if(OPBCD) begin
		if(CURCOUNT[3:0] != 4'h0)
			DECVAL = CURCOUNT - 16'h0001;
		else if(CURCOUNT[7:4] != 4'h0)
			DECVAL = {CURCOUNT[15:8], (CURCOUNT[7:4] - 4'h1), 4'h9};
		else if(CURCOUNT[11:8] != 4'h0)
			DECVAL = {CURCOUNT[15:12], (CURCOUNT[11:8] - 4'h1), 8'h99};
		else
			DECVAL = {(CURCOUNT[15:12] - 4'h1), 12'h999};
	end
	else DECVAL = CURCOUNT - 16'h0001;
end

//----------------------------------------------------------------------------
// Half of the reload value: threshold of the square wave of mode 3
//----------------------------------------------------------------------------
reg [15:0] HALFVAL;
reg  [4:0] tmp100, tmp10, tmp1;
always @* begin
	if(OPBCD) begin
		HALFVAL[15:12] = {1'b0, RETCOUNT[15:13]};
		tmp100 = RETCOUNT[12] ? ({1'b0, RETCOUNT[11:8]} + 5'b01010)
		                      :  {1'b0, RETCOUNT[11:8]};
		HALFVAL[11:8]  = tmp100[4:1];
		tmp10  = tmp100[0] ? ({1'b0, RETCOUNT[7:4]} + 5'b01010)
		                   :  {1'b0, RETCOUNT[7:4]};
		HALFVAL[7:4]   = tmp10[4:1];
		tmp1   = tmp10[0]  ? ({1'b0, RETCOUNT[3:0]} + 5'b01010)
		                   :  {1'b0, RETCOUNT[3:0]};
		HALFVAL[3:0]   = tmp1[4:1];
	end
	else begin
		tmp100 = 5'd0; tmp10 = 5'd0; tmp1 = 5'd0;
		HALFVAL = {1'b0, RETCOUNT[15:1]};
	end
end

//----------------------------------------------------------------------------
// Counter and output, by operating mode
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		CURCOUNT <= 16'd0;
		RETCOUNT <= 16'd0;
		CNTOUT   <= 1'b0;
	end
	else begin
		case(OPMODE)
		//------------------------------------------------------------ mode 0
		3'b000: begin	// interrupt on terminal count
			if(WR) begin
				if(!DATH_Ln) begin CURCOUNT[7:0]  <= WDAT; RETCOUNT[7:0]  <= WDAT; end
				else         begin CURCOUNT[15:8] <= WDAT; RETCOUNT[15:8] <= WDAT; end
				CNTOUT <= 1'b0;
			end
			else if(CNTIN && TRIG) begin
				if(CURCOUNT == 16'h0001)      begin CNTOUT <= 1'b1; CURCOUNT <= 16'h0000; end
				else if(CURCOUNT == 16'h0000)       CURCOUNT <= 16'h0000;
				else                                CURCOUNT <= DECVAL;
			end
		end
		//------------------------------------------------------------ mode 4
		3'b100: begin	// single pulse by software
			if(WR) begin
				if(!DATH_Ln) begin CURCOUNT[7:0]  <= WDAT; RETCOUNT[7:0]  <= WDAT; end
				else         begin CURCOUNT[15:8] <= WDAT; RETCOUNT[15:8] <= WDAT; end
				CNTOUT <= 1'b1;
			end
			else if(CNTIN && TRIG) begin
				if(CURCOUNT == 16'h0001)      begin CNTOUT <= 1'b0; CURCOUNT <= 16'h0000; end
				else if(CURCOUNT == 16'h0000)       CNTOUT <= 1'b1;
				else                          begin CURCOUNT <= DECVAL; CNTOUT <= 1'b1; end
			end
		end
		//------------------------------------------------------------ mode 1
		3'b001: begin	// one-shot, retriggerable by the gate
			if(WR) begin
				if(!DATH_Ln) RETCOUNT[7:0]  <= WDAT;
				else         RETCOUNT[15:8] <= WDAT;
				CNTOUT <= 1'b1;
			end
			else if(CNTBGN) begin CURCOUNT <= RETCOUNT; CNTOUT <= 1'b0; end
			else if(CNTIN && TRIG) begin
				if(CURCOUNT == 16'h0001)      begin CNTOUT <= 1'b1; CURCOUNT <= 16'h0000; end
				else if(CURCOUNT == 16'h0000)       CURCOUNT <= 16'h0000;
				else                                CURCOUNT <= DECVAL;
			end
		end
		//------------------------------------------------------------ modes 2 and 6
		3'b010, 3'b110: begin	// rate generator
			if(WR) begin
				if(!DATH_Ln) begin CURCOUNT[7:0]  <= WDAT; RETCOUNT[7:0]  <= WDAT; end
				else         begin CURCOUNT[15:8] <= WDAT; RETCOUNT[15:8] <= WDAT; end
				CNTOUT <= 1'b1;
			end
			else if(CNTIN) begin	// the gate is NOT looked at: see the header
				if(CURCOUNT == 16'h0001) begin CNTOUT <= 1'b0; CURCOUNT <= RETCOUNT; end
				else                     begin CNTOUT <= 1'b1; CURCOUNT <= DECVAL;   end
			end
		end
		//------------------------------------------------------------ modes 3 and 7
		3'b011, 3'b111: begin	// square wave
			if(WR) begin
				if(!DATH_Ln) begin CURCOUNT[7:0]  <= WDAT; RETCOUNT[7:0]  <= WDAT; end
				else         begin CURCOUNT[15:8] <= WDAT; RETCOUNT[15:8] <= WDAT; end
			end
			else if(CNTIN) begin
				if(CURCOUNT == 16'h0001) CURCOUNT <= RETCOUNT;
				else                     CURCOUNT <= DECVAL;
			end
			// The output is a COMPARISON with half of the reload value, not a
			// toggle: the period is right, the phase is inverted with respect
			// to the 8253 (which starts high). Nobody here looks at the phase --
			// timerint takes the EDGE and the audio the frequency -- so it stays.
			CNTOUT <= (CURCOUNT < HALFVAL);
		end
		//------------------------------------------------------------ mode 5
		3'b101: begin	// pulse delayed from the gate
			if(WR) begin
				if(!DATH_Ln) RETCOUNT[7:0]  <= WDAT;
				else         RETCOUNT[15:8] <= WDAT;
				CNTOUT <= 1'b1;
			end
			else if(CNTBGN) begin CURCOUNT <= RETCOUNT; CNTOUT <= 1'b1; end
			else if(CNTIN && TRIG) begin
				if(CURCOUNT == 16'h0001)      begin CNTOUT <= 1'b0; CURCOUNT <= 16'h0000; end
				else if(CURCOUNT == 16'h0000)       CNTOUT <= 1'b1;
				else                                CURCOUNT <= DECVAL;
			end
		end
		default: ;
		endcase
	end
end

wire [7:0] READDATH = LATHL[1] ? LATCOUNT[15:8] : CURCOUNT[15:8];
wire [7:0] READDATL = LATHL[0] ? LATCOUNT[7:0]  : CURCOUNT[7:0];

assign RDAT = DATH_Ln ? READDATH : READDATL;
assign OE   = RD;

endmodule


//----------------------------------------------------------------------------
// PTC8253 -- the three channels, the control word and the decoding
//----------------------------------------------------------------------------
module PTC8253
(
	input            CS,
	input      [1:0] ADDR,
	input            RD,
	input            WR,
	output     [7:0] RDAT,
	input      [7:0] WDAT,
	output           DOE,

	input      [2:0] CNTIN,
	input      [2:0] TRIG,
	output     [2:0] CNTOUT,

	input            clk,
	input            rstn
);

reg [1:0] RWMODE0, RWMODE1, RWMODE2;
reg [2:0] CNTLAT;
reg [2:0] OPMODE0, OPMODE1, OPMODE2;
reg [2:0] OPBCD;

wire [7:0] CH0RDAT, CH1RDAT, CH2RDAT;
wire [2:0] CHDOE;

//----------------------------------------------------------------------------
// Control word (ADDR = 11). With bits 5:4 at zero it is the counter latch
// command, otherwise it programs access mode and operating mode.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		RWMODE0 <= 2'd0; RWMODE1 <= 2'd0; RWMODE2 <= 2'd0;
		CNTLAT  <= 3'd0;
		OPMODE0 <= 3'd0; OPMODE1 <= 3'd0; OPMODE2 <= 3'd0;
		OPBCD   <= 3'd0;
	end
	else begin
		CNTLAT <= 3'd0;
		if(CS && WR && ADDR == 2'b11) begin
			case(WDAT[7:6])
			2'b00: begin
				if(WDAT[5:4] == 2'b00) CNTLAT[0] <= 1'b1;
				else begin
					RWMODE0  <= WDAT[5:4];
					OPMODE0  <= WDAT[3:1];
					OPBCD[0] <= WDAT[0];
				end
			end
			2'b01: begin
				if(WDAT[5:4] == 2'b00) CNTLAT[1] <= 1'b1;
				else begin
					RWMODE1  <= WDAT[5:4];
					OPMODE1  <= WDAT[3:1];
					OPBCD[1] <= WDAT[0];
				end
			end
			2'b10: begin
				if(WDAT[5:4] == 2'b00) CNTLAT[2] <= 1'b1;
				else begin
					RWMODE2  <= WDAT[5:4];
					OPMODE2  <= WDAT[3:1];
					OPBCD[2] <= WDAT[0];
				end
			end
				default: ;	// 11 = read-back: it belongs to the 8254, the 8253 does not have it
			endcase
		end
	end
end

wire [2:0] CHRD = (!CS || !RD)     ? 3'b000 :
                  (ADDR == 2'b00)  ? 3'b001 :
                  (ADDR == 2'b01)  ? 3'b010 :
                  (ADDR == 2'b10)  ? 3'b100 : 3'b000;

wire [2:0] CHWR = (!CS || !WR)     ? 3'b000 :
                  (ADDR == 2'b00)  ? 3'b001 :
                  (ADDR == 2'b01)  ? 3'b010 :
                  (ADDR == 2'b10)  ? 3'b100 : 3'b000;

PTC1ch PTC0 (
	.RD(CHRD[0]), .WR(CHWR[0]), .RDAT(CH0RDAT), .WDAT(WDAT), .OE(CHDOE[0]),
	.RWMODE(RWMODE0), .CNTLAT(CNTLAT[0]), .OPMODE(OPMODE0), .OPBCD(OPBCD[0]),
	.CNTIN(CNTIN[0]), .TRIG(TRIG[0]), .CNTOUT(CNTOUT[0]),
	.clk(clk), .rstn(rstn));

PTC1ch PTC1 (
	.RD(CHRD[1]), .WR(CHWR[1]), .RDAT(CH1RDAT), .WDAT(WDAT), .OE(CHDOE[1]),
	.RWMODE(RWMODE1), .CNTLAT(CNTLAT[1]), .OPMODE(OPMODE1), .OPBCD(OPBCD[1]),
	.CNTIN(CNTIN[1]), .TRIG(TRIG[1]), .CNTOUT(CNTOUT[1]),
	.clk(clk), .rstn(rstn));

PTC1ch PTC2 (
	.RD(CHRD[2]), .WR(CHWR[2]), .RDAT(CH2RDAT), .WDAT(WDAT), .OE(CHDOE[2]),
	.RWMODE(RWMODE2), .CNTLAT(CNTLAT[2]), .OPMODE(OPMODE2), .OPBCD(OPBCD[2]),
	.CNTIN(CNTIN[2]), .TRIG(TRIG[2]), .CNTOUT(CNTOUT[2]),
	.clk(clk), .rstn(rstn));

assign RDAT = CHDOE[0] ? CH0RDAT :
              CHDOE[1] ? CH1RDAT :
              CHDOE[2] ? CH2RDAT : 8'h00;
assign DOE  = (CS && RD);

endmodule
