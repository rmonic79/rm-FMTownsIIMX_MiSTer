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
//  Periodic pulse generator: a one-cycle pulse every `len` cycles.
//
//  From the original VHDL. Same ports, with ONE difference of type.
//
//  THE PORT `len` IS A VECTOR. In the original it was
//  `integer range 0 to maxlen`: an integer port between modules of different
//  languages is not a type Quartus 17 guarantees (the same reason MiST8877.v
//  had already inlined this module). Here `len` is a 16-bit vector, and the
//  callers in TOWNSMiSTer.sv give 16-bit values. The largest one in use is
//  div_pcm, about 3200 at 66.67 MHz: 16 bits are plenty.
//
//  The behaviour is the same: with `len` = N the pulse comes every N cycles
//  (the counter restarts from N and counts down to 1). `len` can change on the
//  fly and takes effect from the next period.
//============================================================================

module sftgen #(parameter int maxlen = 100)
(
	input      [15:0] len,
	output reg        sft,

	input             clk,
	input             rstn
);

// The counter is as wide as maxlen needs (8 bits for 133, 12 for 3200), not
// 16: the high bits of `len` are constant zero in every instance and the
// synthesis cannot see that a counter reloaded from them never rises there.
localparam int CW = $clog2(maxlen + 1);

reg [CW-1:0] count;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		count <= '0;
		sft   <= 1'b0;
	end
	else if(count > CW'(1)) begin
		count <= count - 1'd1;
		sft   <= 1'b0;
	end
	else begin
		sft   <= 1'b1;
		count <= len[CW-1:0];
	end
end

endmodule

//============================================================================
//  fracdiv: an exact fractional divider. Gives FOUT pulses every CLK_NUM/CLK_DEN
//  clocks on average, with the clock written as a fraction so that the ratio
//  reduces: 600 MHz / 9 against 1 MHz is 200/3, so 3 pulses every 200 clocks
//  (periods of 67, 67, 66), against 11 MHz it is 200/33, against 1,2288 MHz
//  it is 15625/288. A down counter makes the period (Q or Q+1 clocks) and a
//  signed phase accumulator, Bresenham style, chooses the long one R times
//  out of D with one adder. The counter is $clog2(Q+2) bits and the phase
//  $clog2(D)+2: 7+4, 3+8 and 6+11 bits for the three above, against the
//  24-bit accumulator per tick used before, which was also 1 to 41 ppm off.
//  The pulse lasts one clock and two pulses are never adjacent when Q >= 2.
//  It lives in this file so that no file is added to the project.
//============================================================================

module fracdiv #(
	parameter int CLK_NUM = 600_000_000,   // clock = CLK_NUM / CLK_DEN Hz
	parameter int CLK_DEN = 9,
	parameter int FOUT    = 1_000_000      // pulses per second
)
(
	output reg sft,

	input      clk,
	input      rstn
);

function automatic int gcd(input int a, input int b);
	int t;
	while(b != 0) begin
		t = b;
		b = a % b;
		a = t;
	end
	return a;
endfunction

localparam int G  = gcd(CLK_NUM, CLK_DEN * FOUT);
localparam int N  = CLK_NUM / G;             // clocks ...
localparam int D  = (CLK_DEN * FOUT) / G;    // ... per D pulses, exactly
localparam int Q  = N / D;                   // short period
localparam int R  = N % D;                   // long periods (Q+1) out of D
localparam int CW = $clog2(Q + 2);
localparam int PW = $clog2(D) + 2;           // signed phase, |ph| <= D + R

// The phase is signed and kept in [-D, R): at every pulse it gains R, and
// when it was found non-negative the period is the long one and D is taken
// back with the same addition. ONE adder with a constant operand (R or R-D)
// and the sign bit: no comparator and no second subtractor. Over D pulses
// the phase gains D*R and loses D exactly R times: R long periods out of D.
reg  [CW-1:0] cnt;
reg  [PW-1:0] ph;                              // two's complement
wire          ph_pos  = ~ph[PW-1];
wire [PW-1:0] ph_next = ph + (ph_pos ? PW'(R - D) : PW'(R));

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		cnt <= CW'(Q);
		ph  <= PW'(-D);
		sft <= 1'b0;
	end
	else if(cnt > CW'(1)) begin
		cnt <= cnt - 1'd1;
		sft <= 1'b0;
	end
	else begin
		sft <= 1'b1;
		ph  <= ph_next;
		cnt <= ph_pos ? CW'(Q + 1) : CW'(Q);
	end
end

endmodule
