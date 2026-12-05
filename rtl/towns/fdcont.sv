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
//  Floppy drive control: ports 0x0208-0x020F.
//
//  From the original VHDL, same ports.
//
//  Compared with Tsugaru (fdc.cpp:592-619 write, 665-700 read;
//  diskdrive.cpp:767-779 reset) and with MAME (towns_floppy_r/_w).
//
//  WRITE 0x208: bit 0 IRQMSK, bit 1 DDEN, bit 2 side, bit 4 motor (for all
//  drives), bit 5 CLKSEL. WRITE 0x20C: bits 3:0 selected drive, bit 4 INUSE,
//  bit 6 HISPD. They match.
//
//  ----------------------------------------------------------------------
//  DEFECTS FIXED, all on values the software really reads: Towns OS and the
//  game disks do `in al,208h` and then `and al,1Ch / shr al,2` (drive type),
//  `test al,40h`, `test al,80h`, and `in al,20Dh / test al,80h`,
//  `in al,20Eh / test al,80h`.
//
//  1) READ OF 0x208. The original gave 1100 01 R D, Tsugaru gives
//     1000 11 R D:
//         data|=0b01100; // 3-mode drive.      [2] pp.809
//         data|=0x80;    // 2 internal drives. [2] pp.773
//     that is drive type (bits 4:2) = 3 instead of 1, and bit 6 at zero
//     instead of one. MAME agrees on bits 3:2 on and bit 6 off. The
//     controller of this core also reads 1440K images (MiST8877, table of the
//     sectors per track), so "3 modes" is also true.
//     READY (bit 1) and DSKCHG (bit 0) do not change: READY holds only with
//     the motor on, as Tsugaru observed on a real II MX.
//
//  2) READ OF 0x20D (FDDV EXT). The original gave 0x00; Tsugaru 0x7F
//     ("FDDV EXT=1: FDDV2-0").
//
//  3) READ OF 0x20E. The original read back the last bit written; Tsugaru
//     returns 1 until the drive switch is swapped, and ignores the write
//     ("Let's disable it."). There is no switch here: it reads 0x01. The port
//     drvchg still gives the bit written, but it is unconnected in the top.
//
//  4) READ OF 0x20C, 0x209, 0x20A, 0x20B, 0x20F. The original gave 0x00 for
//     the whole range. Tsugaru has an empty case for 0x20C that returns its
//     start value 0xFF, and the other ports exist neither there nor in MAME:
//     they read 0xFF.
//
//  5) RESET VALUES (diskdrive.cpp:767-779):
//         driveSelectBit=1;      // Looks like A drive is selected by default.
//         IRQMSK=true;
//     The original started with no drive selected and the floppy interrupt
//     MASKED: a command sent before writing 0x208 would never have raised
//     IRQ6 (in the top picm_int6 = (fdc_int & fdc_irqmsk) | fint[6]). Now
//     drive A is selected and the interrupt enabled.
//
//  6) `hdsel` was not in the reset: at power-up the side was undefined. Now
//     it starts at 0, as `side=0` in the reference.
//
//  And, as in the reference: HISPD (port speed, which drives hispd of
//  MiST8877) latches only when going from no drive to a selected drive
//  (fdc.cpp:607-612), not at every write.
//  ----------------------------------------------------------------------
//============================================================================

module fdcont
(
	input            cs,
	input      [2:0] addr,
	input            rd,
	input            wr,
	output     [7:0] rdat,
	input      [7:0] wdat,
	output           doe,

	input            ready,
	output reg       irqmsk,
	output reg       dden,
	output reg       hdsel,
	output reg       motor,
	output reg       clksel,
	output reg [3:0] dsel,
	output reg       inuse,
	output reg       speed,
	output reg       modeb,
	output           drvchg,
	input            dskchg,

	input            clk,
	input            rstn
);

reg rdrvchg;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		irqmsk  <= 1'b1;
		dden    <= 1'b0;
		hdsel   <= 1'b0;
		motor   <= 1'b0;
		clksel  <= 1'b0;
		dsel    <= 4'b0001;
		inuse   <= 1'b0;
		speed   <= 1'b0;
		modeb   <= 1'b0;
		rdrvchg <= 1'b0;
	end
	else if(cs && wr) begin
		case(addr)
			3'd0: begin				// 0x208
				clksel <= wdat[5];
				motor  <= wdat[4];
				hdsel  <= wdat[2];
				dden   <= wdat[1];
				irqmsk <= wdat[0];
			end
			3'd4: begin				// 0x20C
				// MODE-B and HISPD are latched together, and only when the
				// selection goes from no drive to a drive (fdc.cpp:605-612).
				if(dsel == 4'b0000 && wdat[3:0] != 4'b0000) begin
					speed <= wdat[6];
					modeb <= wdat[7];
				end
				inuse <= wdat[4];
				dsel  <= wdat[3:0];
			end
			3'd6: rdrvchg <= wdat[0];	// 0x20E
			default: ;
		endcase
	end
end

assign rdat = (addr == 3'd0) ? {6'b100011, ready, dskchg} :	// 0x208
              (addr == 3'd5) ? 8'h7F :						// 0x20D
              (addr == 3'd6) ? 8'h01 :						// 0x20E
                               8'hFF;
assign doe    = cs & rd;
assign drvchg = rdrvchg;

endmodule
