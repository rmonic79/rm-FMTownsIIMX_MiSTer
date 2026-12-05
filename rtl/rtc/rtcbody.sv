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
//  System clock: chain of BCD counters from seconds to years, with calendar
//  rollover and leap years.
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  STRUCTURE. Every digit is a counter with its own advance pulse: SFT1s beats
//  the second, SFTSECL passes to SFTSECH when the units reach 9, and so on up
//  to the year. Every digit can also be WRITTEN from outside (ports *WR), and
//  the write takes precedence over the advance.
//
//  ----------------------------------------------------------------------
//  FIXED: IN FEBRUARY THE DAYS 10 AND 20 WERE SKIPPED.
//
//  It was written like this:
//      if(DAYL == 4'h9) begin
//          if(MON == 4'h2) DAYL <= 4'h1;    <-- for ANY DAYL=9
//          else            DAYL <= 4'h0;
//      end
//
//  The MON=2 branch is for the 29th of February, where DAYH is 2 and the carry
//  goes to March. But the condition did not look at DAYH, so it also fired on
//  the 09 and the 19: the next day became 11 and 21 instead of 10 and 20, two
//  days lost every February. Now the branch also requires DAYH == 2.
//  The 29th of February still goes through there and is still right; the 28th
//  of a non-leap year goes through the next branch, which already looked at
//  DAYH.
//  ----------------------------------------------------------------------
//
//  THINGS THAT ARE RIGHT, verified:
//
//  - THE LEAP YEAR. "YERH(0)=0 and YERL(1:0)=00, or YERH(0)=1 and
//    YERL(1:0)=10" really is "year divisible by 4" on two BCD digits:
//    10*YERH mod 4 is 0 if YERH is even and 2 if it is odd, so with YERH even
//    YERL must be in {0,4,8} and with YERH odd in {2,6}. These are exactly the
//    two cases written.
//  - THE END OF THE MONTH. 30 days for April, June, September and November
//    (MON = 4,6,9,B); 31 for the others; 28 or 29 for February by LEAP.
//  - THE HOURS. HORL clears at 9 or when HORH=2 and HORL=3, that is at
//    23:59:59 -> 00:00:00.
//
//  NOTE ON THE RESET. rtc58321 instantiates this module with rstn tied to 1,
//  so the reset branch NEVER runs: the start values of DAYL and MON (1 and 1)
//  do not apply and at power-up they are zero. It does not show, because the
//  real time is loaded at once from outside with SYSSET.
//============================================================================

module rtcbody #(parameter int clkfreq = 21477270)
(
	input      [3:0] YERHIN,
	input            YERHWR,
	input      [3:0] YERLIN,
	input            YERLWR,
	input      [3:0] MONIN,
	input            MONWR,
	input      [1:0] DAYHIN,
	input            DAYHWR,
	input      [3:0] DAYLIN,
	input            DAYLWR,
	input      [2:0] WDAYIN,
	input            WDAYWR,
	input      [1:0] HORHIN,
	input            HORHWR,
	input      [3:0] HORLIN,
	input            HORLWR,
	input      [2:0] MINHIN,
	input            MINHWR,
	input      [3:0] MINLIN,
	input            MINLWR,
	input      [2:0] SECHIN,
	input            SECHWR,
	input      [3:0] SECLIN,
	input            SECLWR,
	input            SECZERO,

	output     [3:0] YERHOUT,
	output     [3:0] YERLOUT,
	output     [3:0] MONOUT,
	output     [1:0] DAYHOUT,
	output     [3:0] DAYLOUT,
	output     [2:0] WDAYOUT,
	output     [1:0] HORHOUT,
	output     [3:0] HORLOUT,
	output     [2:0] MINHOUT,
	output     [3:0] MINLOUT,
	output     [2:0] SECHOUT,
	output     [3:0] SECLOUT,
	output reg       OUT1Hz,
	output    [31:0] SUBSEC,
	input            fast,
	input            sclk,
	input            rstn
);

reg  [3:0] YERH, YERL, MON, DAYL, HORL, MINL, SECL;
reg  [1:0] DAYH, HORH;
reg  [2:0] WDAY, MINH, SECH;
// sized to clkfreq-1 (66,666,666 at 66.67 MHz, 26 bits), the only value it
// is loaded with; SUBSEC stays the 32-bit port it was
localparam int SCW = $clog2(clkfreq);
reg [SCW-1:0] seccount;
reg        SFT1s;

wire SFTSECL, SFTSECH, SFTMINL, SFTMINH, SFTHORL, SFTHORH;
wire SFTDAYL, SFTDAYH, SFTMON, SFTYERL, SFTYERH;
wire LEAP;

//----------------------------------------------------------------------------
// One-second tick.
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) begin
		seccount <= SCW'(clkfreq - 1);
		SFT1s    <= 1'b0;
		OUT1Hz   <= 1'b0;
	end
	else begin
		SFT1s <= 1'b0;
		if(SECZERO)            seccount <= SCW'(clkfreq - 1);
		else if(seccount != '0) seccount <= seccount - SCW'(1);
		else begin
			seccount <= SCW'(clkfreq - 1);
			SFT1s    <= 1'b1;
		end
		OUT1Hz <= (seccount > SCW'(clkfreq/2));
	end
end

assign SUBSEC = 32'(seccount);

// `fast` forces the advance at every cycle: it makes the clock run fast.
assign SFTSECL = fast ? 1'b1 : SFT1s;

//----------------------------------------------------------------------------
// Seconds.
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) SECL <= 4'h0;
	else begin
		if(SECLWR)        SECL <= SECLIN;
		else if(SFTSECL)  SECL <= (SECL < 4'h9) ? SECL + 4'h1 : 4'h0;
	end
end
assign SECLOUT = SECL;
assign SFTSECH = (SECL == 4'h9) ? SFTSECL : 1'b0;

always @(posedge sclk or negedge rstn) begin
	if(!rstn) SECH <= 3'd0;
	else begin
		if(SECHWR)        SECH <= SECHIN;
		else if(SFTSECH)  SECH <= (SECH < 3'b101) ? SECH + 3'b001 : 3'd0;
	end
end
assign SECHOUT = SECH;
assign SFTMINL = (SECH == 3'b101) ? SFTSECH : 1'b0;

//----------------------------------------------------------------------------
// Minutes.
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) MINL <= 4'h0;
	else begin
		if(MINLWR)        MINL <= MINLIN;
		else if(SFTMINL)  MINL <= (MINL < 4'h9) ? MINL + 4'h1 : 4'h0;
	end
end
assign MINLOUT = MINL;
assign SFTMINH = (MINL == 4'h9) ? SFTMINL : 1'b0;

always @(posedge sclk or negedge rstn) begin
	if(!rstn) MINH <= 3'd0;
	else begin
		if(MINHWR)        MINH <= MINHIN;
		else if(SFTMINH)  MINH <= (MINH < 3'b101) ? MINH + 3'b001 : 3'd0;
	end
end
assign MINHOUT = MINH;
assign SFTHORL = (MINH == 3'b101) ? SFTMINH : 1'b0;

//----------------------------------------------------------------------------
// Hours: reset at 9 and also at 23 (HORH=2, HORL=3).
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) HORL <= 4'h0;
	else begin
		if(HORLWR) HORL <= HORLIN;
		else if(SFTHORL) begin
			if(HORL == 4'h9)                           HORL <= 4'h0;
			else if((HORH == 2'b10) && (HORL == 4'h3)) HORL <= 4'h0;
			else                                       HORL <= HORL + 4'h1;
		end
	end
end
assign HORLOUT = HORL;
assign SFTHORH = ((HORL == 4'h9) || ((HORH == 2'b10) && (HORL == 4'h3))) ? SFTHORL : 1'b0;

always @(posedge sclk or negedge rstn) begin
	if(!rstn) HORH <= 2'd0;
	else begin
		if(HORHWR)        HORH <= HORHIN;
		else if(SFTHORH)  HORH <= (HORH < 2'b10) ? HORH + 2'b01 : 2'd0;
	end
end
assign HORHOUT = HORH;
assign SFTDAYL = (HORH == 2'b10) ? SFTHORH : 1'b0;

//----------------------------------------------------------------------------
// Day of the week: runs from 0 to 6.
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) WDAY <= 3'd0;
	else begin
		if(WDAYWR)        WDAY <= WDAYIN;
		else if(SFTDAYL)  WDAY <= (WDAY < 3'b110) ? WDAY + 3'b001 : 3'd0;
	end
end
assign WDAYOUT = WDAY;

//----------------------------------------------------------------------------
// Day of the month. DAYH has two bits; in the original it was compared with
// THREE-bit literals ("010", "011"): the zero extension made them 2 and 3, so
// the comparison was right. Here it is written with the real width.
//
// The February defect (see the head of the file) was in the first branch.
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) DAYL <= 4'h1;
	else begin
		if(DAYLWR) DAYL <= DAYLIN;
		else if(SFTDAYL) begin
			if(DAYL == 4'h9) begin
				// The 29th-of-February branch holds ONLY with DAYH=2. Without
				// that check it fired on any DAYL=9 and in February the 09th
				// became the 11th and the 19th became the 21st.
				DAYL <= ((MON == 4'h2) && (DAYH == 2'd2)) ? 4'h1 : 4'h0;
			end
			else if((MON == 4'h2) && (DAYH == 2'd2) && (DAYL == 4'h8) && !LEAP) begin
				DAYL <= 4'h1;	// 28th of February, non-leap year -> 1st of March
			end
			else if(((MON == 4'h4) || (MON == 4'h6) || (MON == 4'h9) || (MON == 4'hb))
			        && (DAYH == 2'd3) && (DAYL == 4'h0)) begin
				DAYL <= 4'h1;	// 30-day months
			end
			else if(((MON == 4'h1) || (MON == 4'h3) || (MON == 4'h5) || (MON == 4'h7) ||
			         (MON == 4'h8) || (MON == 4'ha) || (MON == 4'hc))
			        && (DAYH == 2'd3) && (DAYL == 4'h1)) begin
				DAYL <= 4'h1;	// 31-day months
			end
			else DAYL <= DAYL + 4'h1;
		end
	end
end
assign DAYLOUT = DAYL;

assign SFTDAYH = ((DAYL == 4'h9) ||
                  ((MON == 4'h2) && (DAYH == 2'd2) && (DAYL == 4'h8) && !LEAP) ||
                  (((MON == 4'h4) || (MON == 4'h6) || (MON == 4'h9) || (MON == 4'hb))
                   && (DAYH == 2'd3) && (DAYL == 4'h0)) ||
                  (((MON == 4'h1) || (MON == 4'h3) || (MON == 4'h5) || (MON == 4'h7) ||
                    (MON == 4'h8) || (MON == 4'ha) || (MON == 4'hc))
                   && (DAYH == 2'd3) && (DAYL == 4'h1))) ? SFTDAYL : 1'b0;

always @(posedge sclk or negedge rstn) begin
	if(!rstn) DAYH <= 2'd0;
	else begin
		if(DAYHWR) DAYH <= DAYHIN;
		else if(SFTDAYH) begin
			if((DAYH == 2'd0) || (DAYH == 2'd1))       DAYH <= DAYH + 2'd1;
			else if((MON != 4'h2) && (DAYH == 2'd2))   DAYH <= DAYH + 2'd1;
			else if((MON == 4'h2) && (DAYH == 2'd2))   DAYH <= 2'd0;
			else if(DAYH == 2'd3)                      DAYH <= 2'd0;
			else                                       DAYH <= DAYH + 2'd1;
		end
	end
end
assign DAYHOUT = DAYH;
assign SFTMON = (((MON == 4'h2) && (DAYH == 2'd2)) || (DAYH == 2'd3)) ? SFTDAYH : 1'b0;

//----------------------------------------------------------------------------
// Month: 1..12, not BCD (10, 11 and 12 are 0xA, 0xB, 0xC).
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) MON <= 4'h1;
	else begin
		if(MONWR)       MON <= MONIN;
		else if(SFTMON) MON <= (MON < 4'hc) ? MON + 4'h1 : 4'h1;
	end
end
assign MONOUT  = MON;
assign SFTYERL = (MON == 4'hc) ? SFTMON : 1'b0;

//----------------------------------------------------------------------------
// Year, two BCD digits.
//----------------------------------------------------------------------------
always @(posedge sclk or negedge rstn) begin
	if(!rstn) YERL <= 4'h0;
	else begin
		if(YERLWR)        YERL <= YERLIN;
		else if(SFTYERL)  YERL <= (YERL < 4'h9) ? YERL + 4'h1 : 4'h0;
	end
end
assign YERLOUT = YERL;
assign SFTYERH = (YERL == 4'h9) ? SFTYERL : 1'b0;

always @(posedge sclk or negedge rstn) begin
	if(!rstn) YERH <= 4'h0;
	else begin
		if(YERHWR)        YERH <= YERHIN;
		else if(SFTYERH)  YERH <= (YERH < 4'h9) ? YERH + 4'h1 : 4'h0;
	end
end
assign YERHOUT = YERH;

// Year divisible by 4 on two BCD digits: see the note at the head of the file.
assign LEAP = ((!YERH[0]) && (YERL[1:0] == 2'b00)) ? 1'b1 :
              (( YERH[0]) && (YERL[1:0] == 2'b10)) ? 1'b1 : 1'b0;

endmodule
