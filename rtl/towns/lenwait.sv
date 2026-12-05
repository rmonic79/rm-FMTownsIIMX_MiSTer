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
//  1 us wait of port 0x006C (TOWNSIO_TIMER_1US_WAIT, "since Towns 20F" in
//  townsdef.h:299).
//
//  From the original VHDL.
//
//  HOW IT WORKS. When an access to the port ends (falling edge of cs & access)
//  `wreq` rises and stays high for `len`+1 cycles. In the top `wreq` goes into
//  io_wait, so it is the NEXT I/O access that waits. The top gives
//  len = SCFREQ/1000, the cycles of 1 us at the clock of the core.
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: the wait now fires on READ too.
//
//  The original looked only at `cs and wr`. The reference waits on read too,
//  and says why (townsio.cpp:280-283):
//      case TOWNSIO_TIMER_1US_WAIT:
//          // Supposed to be 1us wait when written.  But, mouse BIOS is often
//          // reading from this register.
//          state.townsTime+=1000;
//  Fujitsu's own software uses the read as a delay: Towns System Software v2.1
//  (offset 0x86774-0x867A5) puts two `in al,6Ch` between one PIC access and
//  the next. `rd` is one more port, connected to io_rd in the top.
//
//  The VALUE read stays 0x00: it is MAME's (towns_sys6c_r, "return 0x00") and
//  it is what Towns System Software v1.1 expects to tell that the register
//  exists (offset 0xC0D4: `in al,6Ch / test al,80h`, bit 7 at zero = register
//  present). Tsugaru returns nothing explicit there and falls to the final
//  0xFF. The value is in the top (udly_odat), not here.
//  ----------------------------------------------------------------------
//============================================================================

module lenwait #(parameter int len = 100)
(
	input      cs,
	input      rd,
	input      wr,

	output reg wreq,

	input      clk,
	input      rstn
);

reg [$clog2(len+1)-1:0] count;
reg                     lacc;

wire acc = cs & (rd | wr);

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		count <= '0;
		wreq  <= 1'b0;
		lacc  <= 1'b0;
	end
	else begin
		if(!acc && lacc) begin
			// access just finished: the wait starts
			wreq  <= 1'b1;
			count <= ($clog2(len+1))'(len);
		end
		else if(count != '0)
			count <= count - 1'd1;
		else
			wreq  <= 1'b0;
		lacc <= acc;
	end
end

endmodule
