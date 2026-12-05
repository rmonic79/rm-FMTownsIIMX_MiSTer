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
//  Bridge between the I/O bus of the CPU (Avalon side) and the peripherals.
//
//  From the original VHDL, same ports.
//
//  HOW IT WORKS. A read or write request is registered (address, byte enable,
//  data) and held on the bus for the peripherals. On read it waits one more
//  cycle (the peripherals with a registered output need one cycle to present
//  the data) and then for io_wait to be low; then `rdval` tells the CPU the
//  data is valid. On write it is enough that io_wait is low. `waitreq` is
//  io_wait passed to the CPU.
//
//  Out of this module come four views of the same address:
//    dwaddr  address of the 32-bit word (bits 1:0 at zero);
//    baddr   address of the first byte involved;
//    swaddr  address of the 16-bit word involved: for a single byte it is the
//            even address that contains it, for an access of more bytes the
//            address of the first;
//  and two views of the data: ioswdat (16 bits at swaddr) and iobwdat (8 bits
//  at baddr).
//
//  ----------------------------------------------------------------------
//  THREE DEFECTS FIXED ON THE BYTE ENABLE COMBINATIONS
//
//  The byte enable combinations to handle:
//      8 bits:  0001 0010 0100 1000
//      16 bits: 0011 0110 1100, and for address xx3 two passes 1000+0001
//      32 bits: 1111, and for xx1/xx2/xx3 two passes 1110+0001, 1100+0011,
//               1000+0111
//  The data is in the lane of its address.
//  The original did not expect 0110, 1110 and 0111:
//
//  1) baddr of 0110 and 1110 (16 or 32 bits starting at xx1) was xx3,
//     because they fell into the final "11" case. The first byte is xx1.
//  2) swaddr of 0111 (second pass of a 32-bit at xx3) was xx1 for the same
//     reason. The first byte is xx0.
//  3) ioswdat of 0110 and 1110 took bits 15:0, that is {byte 1, byte 0}: byte
//     0 is not part of the access. The word at xx1 is in bits 23:8.
//
//  Now the three views follow ONE rule, the one the original already applied
//  to all the other combinations: baddr = first enabled byte; swaddr = first
//  byte, made even if there is only one byte; the data is that of the
//  matching lane. For every combination the original handled the result is
//  IDENTICAL (checked case by case).
//
//  AND A FOURTH, ON THE 8-BIT DATA. iobwdat for an access of more bytes was
//  zero: a byte peripheral receiving a 16-bit write wrote zero over itself.
//  In the reference a 16-bit write to a byte register is a write of the low
//  byte to the port and of the high byte to port+1 (Device::IOWriteWord). The
//  bus of this core does not deliver the second byte to port+1 (a limit of
//  the top), but the first one is now right: iobwdat = the byte of baddr. For
//  single-byte accesses nothing changes.
//
//  The output `iobusy` of the original is gone: its top did not connect it.
//
//  THE WAIT IS SIMPLER. In the original it was an integer variable 0..2 set
//  to 1 at the start of the read and also checked on write; but the read is
//  left only when it is back to zero, so on write it was always zero (except
//  for a reset arriving in the middle of a read, because the variable was not
//  in the reset). Here it is one bit, cleared by the reset, used only on read.
//  ----------------------------------------------------------------------
//============================================================================

module iocont
(
	input      [15:2] cpuaddr,
	input             cpurd,
	input             cpuwr,
	input       [3:0] cpubyteen,
	input      [31:0] cpuwdat,

	output     [15:0] dwaddr,
	output     [15:0] swaddr,
	output     [15:0] baddr,
	output      [3:0] iobyteen,

	output reg        iord,
	output reg        iowr,
	output     [31:0] iowdat,
	output     [15:0] ioswdat,
	output      [7:0] iobwdat,
	input             iowait,

	output reg        rdval,
	output            waitreq,

	input             clk,
	input             rstn
);

typedef enum logic [1:0] {
	ST_IDLE,
	ST_READ,
	ST_WRITE,
	ST_DONE
} state_t;
state_t state;

reg [15:2] addr;
reg  [3:0] iobyteenb;
reg [31:0] iowdatb;
reg        rwait;      // the extra cycle of the read

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		state     <= ST_IDLE;
		rdval     <= 1'b0;
		iord      <= 1'b0;
		iowr      <= 1'b0;
		iobyteenb <= 4'h0;
		iowdatb   <= 32'h00000000;
		addr      <= 14'h0000;
		rwait     <= 1'b0;
	end
	else begin
		rdval <= 1'b0;
		case(state)
			ST_IDLE: begin
				if(cpurd) begin
					state     <= ST_READ;
					addr      <= cpuaddr;
					iobyteenb <= cpubyteen;
					iord      <= 1'b1;
					rwait     <= 1'b1;
				end
				else if(cpuwr) begin
					state     <= ST_WRITE;
					addr      <= cpuaddr;
					iobyteenb <= cpubyteen;
					iowdatb   <= cpuwdat;
					iowr      <= 1'b1;
				end
			end

			ST_READ: begin
				if(rwait)
					rwait <= 1'b0;
				else if(!iowait) begin
					rdval <= 1'b1;
					state <= ST_DONE;
				end
			end

			ST_WRITE: begin
				if(!iowait) begin
					iowr  <= 1'b0;
					state <= ST_IDLE;
				end
			end

			ST_DONE: begin
				iord  <= 1'b0;
				iowr  <= 1'b0;
				state <= ST_IDLE;
			end

			default: state <= ST_IDLE;
		endcase
	end
end

// first enabled byte, and whether more than one byte is enabled
wire [1:0] first = iobyteenb[0] ? 2'd0 :
                   iobyteenb[1] ? 2'd1 :
                   iobyteenb[2] ? 2'd2 : 2'd3;
wire       multi = (iobyteenb != 4'b0001) && (iobyteenb != 4'b0010) &&
                   (iobyteenb != 4'b0100) && (iobyteenb != 4'b1000);

wire [1:0] wfirst = {first[1], first[0] & multi};

assign iobyteen = iobyteenb;
assign iowdat   = iowdatb;

assign dwaddr = {addr, 2'b00};
assign baddr  = {addr, first};
assign swaddr = {addr, wfirst};

assign ioswdat = (wfirst == 2'd0) ? iowdatb[15:0]  :
                 (wfirst == 2'd1) ? iowdatb[23:8]  :
                                    iowdatb[31:16];
assign iobwdat = (first == 2'd0) ? iowdatb[7:0]   :
                 (first == 2'd1) ? iowdatb[15:8]  :
                 (first == 2'd2) ? iowdatb[23:16] :
                                   iowdatb[31:24];

assign waitreq = iowait;

endmodule
