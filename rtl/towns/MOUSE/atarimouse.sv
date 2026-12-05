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
//  Atari-style mouse on the pad port: delivers X and Y in nibbles, paced by
//  the STROBE that comes from the machine.
//
//  From the original VHDL, same ports name by name.
//
//  HOW IT DELIVERS. At STROBE X and Y are frozen in Xlat/Ylat, `clear` rises
//  to restart the accumulation of the PS/2 receiver from zero, and then four
//  bits at a time go out following the edges of STROBE:
//      T1 X high -> T1/T2 X low -> T2/T3 Y high -> T3/T4 Y low -> T4/T5 zero
//  States T2 and T4 have a timeout: if STROBE does not come back they return
//  to idle instead of hanging. T5 and T4 make a loop that only that timeout
//  closes.
//
//  SATURATION. The moves come from MOUSERECV as signed 10-bit positions and
//  here they are reduced to one byte: the top three bits Xdat(9 downto 7) are
//  looked at, and the value is clamped to 0x7F or 0x80 when out of range,
//  otherwise the NEGATED low byte is taken (the pad port wants the opposite
//  direction).
//
//  PADOUT(5 downto 4) are the two buttons, NEGATED: on the pad port the low
//  level means pressed.
//============================================================================

module atarimouse #(
	parameter int CLKFREQ = 20000,   // kHz
	parameter int TOUTLEN = 150      // usec
)
(
	output      [5:0] PADOUT,
	input             STROBE,

	input       [9:0] Xdat,
	input       [9:0] Ydat,
	input       [1:0] SWdat,
	output reg        clear,

	input             clk,
	input             rstn
);

localparam int TOLEN = TOUTLEN * CLKFREQ / 1000;

localparam [2:0] ST_IDLE = 3'd0,
                 ST_T1   = 3'd1,
                 ST_T2   = 3'd2,
                 ST_T3   = 3'd3,
                 ST_T4   = 3'd4,
                 ST_T5   = 3'd5;

reg  [2:0] state;
reg  [7:0] Xlat, Ylat;
// sized to TOLEN-1 (9999 at 66.67 MHz, 14 bits), the only value it is loaded with
localparam int TCW = $clog2(TOLEN);
reg [TCW-1:0] TOcount;
reg        sSTROBE;
reg  [3:0] padlo;

// The two buttons are always on the high bits, negated.
assign PADOUT = {~SWdat, padlo};

always @(posedge clk) begin
	sSTROBE <= STROBE;
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		state   <= ST_IDLE;
		Xlat    <= 8'h00;
		Ylat    <= 8'h00;
		TOcount <= '0;
		clear   <= 1'b0;
		padlo   <= 4'h0;
	end
	else begin
		clear <= 1'b0;
		case(state)
			ST_IDLE: begin
				if(sSTROBE) begin
					case(Xdat[9:7])
						3'b000: begin
							if(Xdat == 10'b0000000000)      Xlat <= 8'h00;
							else if(Xdat == 10'b0001111111) Xlat <= 8'h81;
							else                            Xlat <= 8'h00 - Xdat[7:0];
						end
						3'b001, 3'b010, 3'b011: Xlat <= 8'h80;
						3'b111: begin
							if(Xdat == 10'b1110000001)      Xlat <= 8'h7f;
							else if(Xdat == 10'b1110000000) Xlat <= 8'h7f;
							else                            Xlat <= 8'h00 - Xdat[7:0];
						end
						3'b110, 3'b101, 3'b100: Xlat <= 8'h7f;
						default: Xlat <= 8'h00;
					endcase

					case(Ydat[9:7])
						3'b000: begin
							if(Ydat == 10'b0000000000)      Ylat <= 8'h00;
							else if(Ydat == 10'b0001111111) Ylat <= 8'h81;
							else                            Ylat <= 8'h00 - Ydat[7:0];
						end
						// The original had a defect here, already fixed in
						// it: Xlat was assigned inside the case of Ydat, so Y
						// was no longer updated and X went to full scale --
						// the cursor moved by itself diagonally.
						3'b001, 3'b010, 3'b011: Ylat <= 8'h80;
						3'b111: begin
							if(Ydat == 10'b1110000001)      Ylat <= 8'h7f;
							else if(Ydat == 10'b1110000000) Ylat <= 8'h7f;
							else                            Ylat <= 8'h00 - Ydat[7:0];
						end
						3'b110, 3'b101, 3'b100: Ylat <= 8'h7f;
						default: Ylat <= 8'h00;
					endcase

					clear <= 1'b1;
					state <= ST_T1;
				end
			end

			ST_T1: begin
				padlo <= Xlat[7:4];
				if(!sSTROBE) begin
					padlo   <= Xlat[3:0];
					state   <= ST_T2;
					TOcount <= TCW'(TOLEN - 1);
				end
			end

			ST_T2: begin
				if(TOcount == '0) state <= ST_IDLE;
				else begin
					TOcount <= TOcount - TCW'(1);
					if(sSTROBE) begin
						padlo <= Ylat[7:4];
						state <= ST_T3;
					end
				end
			end

			ST_T3: begin
				if(!sSTROBE) begin
					padlo   <= Ylat[3:0];
					TOcount <= TCW'(TOLEN - 1);
					state   <= ST_T4;
				end
			end

			ST_T4: begin
				if(TOcount == '0) state <= ST_IDLE;
				else begin
					TOcount <= TOcount - TCW'(1);
					if(sSTROBE) begin
						padlo <= 4'h0;
						state <= ST_T5;
					end
				end
			end

			ST_T5: begin
				if(!sSTROBE) begin
					TOcount <= TCW'(TOLEN - 1);
					state   <= ST_T4;
				end
			end

			default: state <= ST_IDLE;
		endcase
	end
end

endmodule
