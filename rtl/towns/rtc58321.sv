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
//  RTC58321 seen from the bus: ports 0x70 (data) and 0x80 (command).
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  THE PROTOCOL, compared with the reference (Tsugaru rtc.cpp:60-90) -- it
//  matches bit by bit:
//
//      0x80 bit 7 = chip enable             -> csel
//      0x80 bit 0 = latch the address       -> rsel   (command 0x81)
//      0x80 bit 1 = write the data          -> rwrite (command 0x82)
//      0x80 bit 2 = read the data           -> rread  (command 0x84)
//
//  and the read of 0x70 returns the nibble in bits 3:0 with bit 7 "ready".
//
//  THE READY BIT. The reference holds it LOW for 674 us per second, and cites
//  the Technical Databook p.85 (430+244 us). Here it is `HZ`, low while
//  `subsec` is below `clkfreq/2000`, that is for 500 us per second. Same
//  shape, a duration 174 us different: noted, not changed -- the value here
//  comes from the clock and there is no proof the 674 are needed.
//
//  THE REGISTERS, addressed by `raddr`:
//      0  units of second        1  tens of second
//      2  units of minute        3  tens of minute
//      4  units of hour          5  tens of hour
//      6  day of the week
//      7  units of day           8  tens of day
//      9  month (units)          A  month (tens, one bit)
//      B  units of year          C  tens of year
//
//  The month on the RTC58321 is NOT BCD: it is 1..12, with 10/11/12 as
//  0xA/0xB/0xC. Towards the bus it is split into two registers (9 and A) and
//  put back together in `monwdat`.
//
//  ----------------------------------------------------------------------
//  FIXED (it was dormant): the sum of the year offset (`YEAROFF`) carried at
//  >10 instead of >=10.
//
//      tmpval = RTCIN(43:40) + YEAROFF(3:0);
//      if(tmpval > 5'b01010) begin carry=1; tmpval -= 10; end
//
//  In BCD the carry must happen when the sum reaches 10: with a sum of
//  EXACTLY 10 there was no carry and the digit stayed 0xA, which is not a
//  decimal digit. The same on the high digit. It was dormant because the top
//  instantiates with YEAROFF = 0x00 (`rtc58321 #(..., .YEAROFF(8'h00)) rtc`)
//  and the sum never overflowed, but with a non-zero offset an invalid date
//  would have come out. Now the comparison is ">=". With YEAROFF = 0 the
//  result does not change at all.
//  ----------------------------------------------------------------------
//
//  NOTE: `csel` is not in the reset branch, here as in the original: it is
//  zero at power-up because that is how Quartus initialises the registers,
//  not because something clears it.
//============================================================================

module rtc58321 #(
	parameter int  clkfreq = 20000,
	parameter [7:0] YEAROFF = 8'h00
)
(
	input            cs,
	input            addr,
	input            rd,
	input            wr,
	input      [7:0] wdat,
	output     [7:0] rdat,
	output           doe,

	input     [64:0] RTCIN,

	input            clk,
	input            rstn
);

localparam int HZTHRESH = clkfreq / 2000;

wire [3:0] YEH, YEL, MON, DAYL, HORL, MINL, SECL;
wire [1:0] DAYH, HORH;
wire [2:0] WDAY, MINH, SECH;
wire [31:0] subsec;

reg        HZ;
reg        SYSSET;
reg  [1:0] setstate;

reg  [3:0] raddr;
reg  [3:0] rdata;
reg        rread, rwrite, rsel, csel;
reg        MONHt;
reg  [3:0] MONLt;

// 12/24-hour flag and leap-year bits (Databook table I-3-31: D3 of register 5
// selects 24-hour time, D2 is PM; D3/D2 of register 8 select the leap year;
// "these three bits can be read and written"). hour24 is 1 at reset and
// follows bit 3 of a write to register 5, as Tsugaru (rtc.cpp:28-35, 78-84).
// The core returned register 5 as {00, tens}: the flag always read 0, i.e.
// 12-hour time, with hours up to 23 -- an invalid time from noon on.
reg        hour24;
reg  [1:0] leapsel;

//----------------------------------------------------------------------------
// Values that come from outside (system time), split into digits.
//----------------------------------------------------------------------------
wire [3:0] SECLID = RTCIN[3:0];
wire [2:0] SECHID = RTCIN[6:4];
wire [3:0] MINLID = RTCIN[11:8];
wire [2:0] MINHID = RTCIN[14:12];
wire [3:0] HORLID = RTCIN[19:16];
wire [1:0] HORHID = RTCIN[21:20];
wire [3:0] DAYLID = RTCIN[27:24];
wire [1:0] DAYHID = RTCIN[29:28];
wire [2:0] WDAYID = RTCIN[50:48];
// month: bit 36 is the tens, and 10/11/12 become 0xA/0xB/0xC
wire [3:0] MONID  = RTCIN[36] ? (RTCIN[35:32] + 4'ha) : RTCIN[35:32];

//----------------------------------------------------------------------------
// Year plus the offset, in BCD. See the note on the carry at the head.
//----------------------------------------------------------------------------
reg [3:0] YELID, YEHID;
always @* begin : yearadd
	reg       carry;
	reg [4:0] tmpval;
	// The BCD carry must happen when the sum REACHES 10, not when it goes past
	// it: with ">" a sum of exactly 10 stayed 0xA, which is not a decimal
	// digit.
	tmpval = {1'b0, RTCIN[43:40]} + {1'b0, YEAROFF[3:0]};
	if(tmpval >= 5'b01010) begin
		carry  = 1'b1;
		tmpval = tmpval - 5'b01010;
	end
	else carry = 1'b0;
	YELID = tmpval[3:0];

	tmpval = {1'b0, RTCIN[47:44]} + {1'b0, YEAROFF[7:4]};
	if(carry) tmpval = tmpval + 5'd1;
	if(tmpval >= 5'b01010) tmpval = tmpval - 5'b01010;
	YEHID = tmpval[3:0];
end

//----------------------------------------------------------------------------
// Source of the data to write into the clock: the system time when SYSSET
// arrives, otherwise what the machine has put in the register.
//----------------------------------------------------------------------------
wire [3:0] monwdat = MONHt ? (MONLt + 4'ha) : MONLt;

wire [3:0] YEHWD  = SYSSET ? YEHID  : rdata;
wire [3:0] YELWD  = SYSSET ? YELID  : rdata;
wire [3:0] MONWD  = SYSSET ? MONID  : monwdat;
wire [1:0] DAYHWD = SYSSET ? DAYHID : rdata[1:0];
wire [3:0] DAYLWD = SYSSET ? DAYLID : rdata;
wire [2:0] WDAYWD = SYSSET ? WDAYID : rdata[2:0];
wire [1:0] HORHWD = SYSSET ? HORHID : rdata[1:0];
wire [3:0] HORLWD = SYSSET ? HORLID : rdata;
wire [2:0] MINHWD = SYSSET ? MINHID : rdata[2:0];
wire [3:0] MINLWD = SYSSET ? MINLID : rdata;
wire [2:0] SECHWD = SYSSET ? SECHID : rdata[2:0];
wire [3:0] SECLWD = SYSSET ? SECLID : rdata;

// Write strobe: either the address selected with `rwrite`, or SYSSET that
// loads everything together.
wire YEHWR  = ((raddr == 4'hc) && rwrite) ? 1'b1 : SYSSET;
wire YELWR  = ((raddr == 4'hb) && rwrite) ? 1'b1 : SYSSET;
wire MONWR  = (((raddr == 4'h9) || (raddr == 4'ha)) && rwrite) ? 1'b1 : SYSSET;
wire DAYHWR = ((raddr == 4'h8) && rwrite) ? 1'b1 : SYSSET;
wire DAYLWR = ((raddr == 4'h7) && rwrite) ? 1'b1 : SYSSET;
wire WDAYWR = ((raddr == 4'h6) && rwrite) ? 1'b1 : SYSSET;
wire HORHWR = ((raddr == 4'h5) && rwrite) ? 1'b1 : SYSSET;
wire HORLWR = ((raddr == 4'h4) && rwrite) ? 1'b1 : SYSSET;
wire MINHWR = ((raddr == 4'h3) && rwrite) ? 1'b1 : SYSSET;
wire MINLWR = ((raddr == 4'h2) && rwrite) ? 1'b1 : SYSSET;
wire SECHWR = ((raddr == 4'h1) && rwrite) ? 1'b1 : SYSSET;
wire SECLWR = ((raddr == 4'h0) && rwrite) ? 1'b1 : SYSSET;
wire SECZWR = ((raddr == 4'h0) && rwrite) ? 1'b1 : SYSSET;

rtcbody #(.clkfreq(clkfreq)) body (
	.YERHIN(YEHWD),  .YERHWR(YEHWR),
	.YERLIN(YELWD),  .YERLWR(YELWR),
	.MONIN (MONWD),  .MONWR (MONWR),
	.DAYHIN(DAYHWD), .DAYHWR(DAYHWR),
	.DAYLIN(DAYLWD), .DAYLWR(DAYLWR),
	.WDAYIN(WDAYWD), .WDAYWR(WDAYWR),
	.HORHIN(HORHWD), .HORHWR(HORHWR),
	.HORLIN(HORLWD), .HORLWR(HORLWR),
	.MINHIN(MINHWD), .MINHWR(MINHWR),
	.MINLIN(MINLWD), .MINLWR(MINLWR),
	.SECHIN(SECHWD), .SECHWR(SECHWR),
	.SECLIN(SECLWD), .SECLWR(SECLWR),
	.SECZERO(SECZWR),

	.YERHOUT(YEH),  .YERLOUT(YEL), .MONOUT(MON),
	.DAYHOUT(DAYH), .DAYLOUT(DAYL), .WDAYOUT(WDAY),
	.HORHOUT(HORH), .HORLOUT(HORL),
	.MINHOUT(MINH), .MINLOUT(MINL),
	.SECHOUT(SECH), .SECLOUT(SECL),
	.OUT1Hz (),
	.SUBSEC (subsec),

	.fast(1'b0),
	.sclk(clk),
	.rstn(1'b1)
);

//----------------------------------------------------------------------------
// "Ready" bit: low in the first fraction of the second.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) HZ <= 1'b0;
	else      HZ <= (subsec >= HZTHRESH);
end

//----------------------------------------------------------------------------
// Load of the system time: a single pulse, at the first RTCIN(64) high.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		setstate <= 2'd0;
		SYSSET   <= 1'b0;
	end
	else begin
		SYSSET <= 1'b0;
		case(setstate)
			2'd2: ;
			2'd1: begin
				SYSSET   <= 1'b1;
				setstate <= 2'd2;
			end
			2'd0: if(RTCIN[64]) setstate <= 2'd1;
			default: setstate <= 2'd2;
		endcase
	end
end

//----------------------------------------------------------------------------
// The month written by the machine arrives in two pieces (registers 9 and A).
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		hour24  <= 1'b1;
		leapsel <= 2'b00;
	end
	else if(rwrite) begin
		if(raddr == 4'h5) hour24  <= rdata[3];
		if(raddr == 4'h8) leapsel <= rdata[3:2];
	end
end

// Hours as Tsugaru reads them (rtc.cpp:124-150): in 12-hour time 13..23
// become 1..11 with PM set, 12 stays 12 with PM set, 0 stays 0.
wire [4:0] hourbin = {3'b000, HORH} * 5'd10 + {1'b0, HORL};
wire [4:0] hourrd  = (!hour24 && hourbin > 5'd12) ? (hourbin - 5'd12) : hourbin;
wire       hourpm  = !hour24 && (hourbin >= 5'd12);
wire [1:0] hourten = (hourrd >= 5'd20) ? 2'd2 : (hourrd >= 5'd10) ? 2'd1 : 2'd0;
wire [4:0] hourone = hourrd - {hourten, 3'b000} - {2'b00, hourten, 1'b0};

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		MONHt <= 1'b0;
		MONLt <= 4'h0;
	end
	else begin
		if(rwrite) begin
			case(raddr)
				4'h9: MONLt <= rdata;
				4'ha: MONHt <= rdata[0];
				default: ;
			endcase
		end
	end
end

//----------------------------------------------------------------------------
// Bus interface.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		rwrite <= 1'b0;
		rread  <= 1'b0;
		rdata  <= 4'h0;
		rsel   <= 1'b0;
		raddr  <= 4'h0;
		csel   <= 1'b0;
	end
	else begin
		if(cs && wr) begin
			if(!addr) begin
				// 0x70: the data nibble, only if the chip is enabled
				if(csel) rdata <= wdat[3:0];
			end
			else begin
				// 0x80: command
				rsel   <= wdat[0];
				rwrite <= wdat[1];
				rread  <= wdat[2];
				csel   <= wdat[7];
			end
		end

		if(rsel && csel) raddr <= rdata;

		if(rread && csel) begin
			case(raddr)
				4'h0: rdata <= SECL;
				4'h1: rdata <= {1'b0, SECH};
				4'h2: rdata <= MINL;
				4'h3: rdata <= {1'b0, MINH};
				4'h4: rdata <= hourone[3:0];
				4'h5: rdata <= {hour24, hourpm, hourten};
				4'h6: rdata <= {1'b0, WDAY};
				4'h7: rdata <= DAYL;
				4'h8: rdata <= {leapsel, DAYH};
				4'h9: rdata <= (MON < 4'ha) ? MON : (MON - 4'ha);
				4'ha: rdata <= (MON < 4'ha) ? 4'h0 : 4'h1;
				4'hb: rdata <= YEL;
				4'hc: rdata <= YEH;
				default: rdata <= 4'h0;
			endcase
		end
	end
end

assign rdat = {HZ, 3'b000, rdata};
assign doe  = (cs && !addr && rd) ? 1'b1 : 1'b0;

endmodule
