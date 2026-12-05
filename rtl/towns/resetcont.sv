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
//  Reset and power register: ports 0x0020 (reset reason) and 0x0022 (power
//  control).
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  Compared with the reference, Tsugaru townsio.cpp.
//
//  0x0020, READ: bit 0 = software reset (RESET_REASON_SOFTWARE = 1,
//  towns.h:86), bit 1 = CPU reset (RESET_REASON_CPU = 2). The read CLEARS both
//  (townsio.cpp:211-213, "resetReason &= ~3"). Here: `soft` and `sdown`,
//  cleared on the falling edge of the read. It matches.
//
//  0x0020, WRITE: bit 0 = software reset, bit 6 = power off
//  (townsio.cpp:38-48). It matches. Bit 7 here is `wrprot`, which the
//  reference does not look at: it stays as it was.
//
//  ----------------------------------------------------------------------
//  TWO DEFECTS FIXED ON 0x0022, and they had to be fixed TOGETHER.
//
//  1) WRITE: bit 0 was ignored. In the reference it makes a software reset
//     like the one of 0x0020 (townsio.cpp:30-34):
//         if(0!=(data&1)) { state.resetReason=RESET_REASON_SOFTWARE; Reset(); }
//     Now it raises `soft` and gives the `rst` pulse, as on 0x0020.
//
//  2) READ: nobody drove the bus, because `doe` held only for 0x0020. In the
//     reference it returns 0x00, with this reason (townsio.cpp:204-208):
//         "Windows 95 reads from 0x0022 and OR with 0x80 to turn off monitor.
//          Therefore, I assume bit 0 to 6 should return 0 when read."
//     Now 0x0022 reads 0x00.
//
//  WHY TOGETHER. A program that does read-modify-write on 0x0022 -- as
//  Windows 95 does to turn the monitor off -- with the bus not driven would
//  read 0xFF and write back 0xFF, that is bit 0 (reset) and bit 6 (power off)
//  on. Fixing the first defect without the second would have reset the
//  machine at every attempt to turn the screen off.
//
//  IN THE ORIGINAL TOP IT WAS UNCONNECTED. The `rst` output of this module
//  (rstc_rst) went nowhere: the CPU reset was made by a second register on
//  0x0020, which looked only at 0x0020. So point 1 alone would have reset
//  nothing. Now the CPU reset in TOWNSMiSTer.sv starts from the edge of
//  `rst`, and the second register is gone. On read 0x0022 returns 0x00 from
//  the top as well (io22), which comes before this module in the mux and puts
//  the byte in the right lane.
//
//  NOTE ON THE TOP: `shutdown` is tied to 0 there, so bit 1 (CPU reset) never
//  rises. It is IDENTICAL to the reference: RESET_REASON_CPU is declared in
//  towns.h:87 but never assigned anywhere in Tsugaru's source. Verified with
//  a search over all of src/.
//  ----------------------------------------------------------------------
//============================================================================

module resetcont
(
	input            cs,
	input            addr,
	input            rd,
	input            wr,
	output     [7:0] rdat,
	input      [7:0] wdat,
	output           doe,

	input            shutdown,
	output reg       wrprot,
	output reg       poff0,
	output reg       poff2,
	output reg       rst,

	input            clk,
	input            rstn
);

reg softrst;   // was `soft` in the original: a reserved word in SystemVerilog
reg sdown;
reg lrd;

// Only the read of 0x0020 clears the reset reasons.
wire vrd = cs & rd & ~addr;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		softrst   <= 1'b0;
		sdown  <= 1'b0;
		wrprot <= 1'b0;
		poff0  <= 1'b0;
		poff2  <= 1'b0;
		rst    <= 1'b0;
		lrd    <= 1'b0;
	end
	else begin
		poff0 <= 1'b0;
		poff2 <= 1'b0;
		rst   <= 1'b0;

		if(shutdown) sdown <= 1'b1;

		if(cs && wr) begin
			if(!addr) begin			// 0x0020
				if(wdat[0]) softrst <= 1'b1;
				rst    <= wdat[0];
				poff0  <= wdat[6];
				wrprot <= wdat[7];
			end
			else begin				// 0x0022
				// bit 0: reset software, come la reference (townsio.cpp:30-34)
				if(wdat[0]) softrst <= 1'b1;
				rst   <= wdat[0];
				poff2 <= wdat[6];
			end
		end

		// end of the read of 0x0020: the reset reasons clear
		if(lrd && !vrd) begin
			softrst  <= 1'b0;
			sdown <= 1'b0;
		end
		lrd <= vrd;
	end
end

// 0x0020 returns the reasons of the reset, 0x0022 returns zero (townsio.cpp:208).
assign rdat = (!addr) ? {6'b000000, sdown, softrst} : 8'h00;
assign doe  = cs & rd;

endmodule
