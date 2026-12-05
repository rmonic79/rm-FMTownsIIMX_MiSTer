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
//  Buzzer and ANK CG select: 0xCFF98/0xCFF99 in memory, 0xFF98/0xFF99 in I/O.
//
//  From the original VHDL, same ports.
//
//  Compared with Tsugaru (memaccess.cpp:220 and 401-406) and with MAME
//  (fmtowns_v.cpp, towns_video_cff80_r/_w).
//
//  0xCFF98 (TOWNSMEMIO_BUZZER_CONTROL): a READ turns the buzzer on, a WRITE
//  turns it off. Tsugaru: ControlBuzzerByMemoryIO(true) on read, (false) on
//  write. It matches. The I/O port 0xFF98 does the same: MAME maps
//  0xFF80-0xFFFF onto the same registers as 0xCFF80.
//
//  0xCFF99 (TOWNSMEMIO_KVRAM_OR_ANKFONT) on WRITE: ANKFont = bit 0.
//  Tsugaru memaccess.cpp:404 and physmem.cpp:159. It matches (in memory byte
//  1 of the word is in mwdat[15:8], so the bit is mwdat[8]).
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: 0xCFF99 and 0xFF99 on READ return the ANKCG state.
//
//  The original always returned zero. MAME implements it explicitly
//  (towns_video_cff80_r, case 0x19):
//      if(m_towns_ankcg_enable != 0) return 0x01; else return 0x00;
//  Tsugaru has no case for the read of 0xCFF99 (it falls to the final 0xFF of
//  FetchByte) and for 0xFF99 has an empty `case` that returns a variable never
//  assigned: neither is an implementation. The explicit one is followed.
//  0xCFF98 and 0xFF98 on read stay 0x00, as MAME.
//  ----------------------------------------------------------------------
//============================================================================

module rextreg
(
	input             mcs,
	input       [3:0] mbsel,
	input             mrd,
	input             mwr,
	output     [31:0] mrdat,
	input      [31:0] mwdat,
	output reg        mrval,

	input             iocs,
	input             ioaddr,
	input             iord,
	input             iowr,
	output      [7:0] iordat,
	input       [7:0] iowdat,
	output            iodoe,

	output reg        ANKCG,
	output reg        BEEPEN,

	input             clk,
	input             rstn
);

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		ANKCG  <= 1'b0;
		BEEPEN <= 1'b0;
		mrval  <= 1'b0;
	end
	else begin
		mrval <= 1'b0;

		if(mcs && mwr) begin
			if(mbsel[0]) BEEPEN <= 1'b0;
			if(mbsel[1]) ANKCG  <= mwdat[8];
		end
		else if(mcs && mrd) begin
			if(mbsel[0]) BEEPEN <= 1'b1;
			mrval <= 1'b1;
		end

		if(iocs && iowr) begin
			if(!ioaddr) BEEPEN <= 1'b0;
			else        ANKCG  <= iowdat[0];
		end
		else if(iocs && iord) begin
			if(!ioaddr) BEEPEN <= 1'b1;
		end
	end
end

// byte 1 of the word = 0xCFF99: ANKCG state (MAME, case 0x19)
assign mrdat  = {16'h0000, 7'b0000000, ANKCG, 8'h00};
assign iordat = ioaddr ? {7'b0000000, ANKCG} : 8'h00;
assign iodoe  = iocs & iord;

endmodule
