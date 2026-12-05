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
//  Printer interface: ports 0x0800 (status 1 / data), 0x0802 (status 2 /
//  control), 0x0804 (interrupt masks).
//
//  From the original VHDL, same ports. Verilog-2001 because it has a port
//  named `int`, a reserved word in SystemVerilog (as vsint.v and scsiif.v).
//
//  NEITHER TSUGARU NOR MAME IMPLEMENTS THESE PORTS: townsdef.h only names them
//  (TOWNSIO_PRINTER_STATUS1_DATA, _STATUS2_CONTROL, _INT_CONTROL, databook
//  p.20), and MAME does not map them. There is no behaviour to copy: the
//  module stays as it was. In the top every printer input is tied to zero, so
//  0x800 reads 0x01 (only "ready") and 0x802 reads 0x00; and that is what the
//  software sees (Towns System Software v2.1 reads 0x800 and tests bit 6,
//  offset 0x867A8).
//
//  HOW IT WORKS. A write to 0x800 puts the data on the connector, waits
//  `stbdelay` cycles, holds the strobe for `stblen` cycles and lowers READY
//  until ACK. ACK and FAULT stay stored until the end of a read of 0x802.
//  Interrupt and DMA are not implemented (int and drq fixed at zero).
//
//  ----------------------------------------------------------------------
//  DEFECT FIXED: ACK and FAULT were cleared at EVERY cycle after the first
//  read of 0x802. In the original `st2read` was a variable that rose during
//  the read, and the branch that cleared the flags at the end of the read did
//  NOT lower it again (only the `else` branch did, where it was already zero).
//  From then on ackd and faultd were cleared at every cycle and only followed
//  the level of the inputs. Now they clear once, at the end of the read, as
//  their purpose says. In the top ack and fault are tied to zero: it did not
//  show.
//  ----------------------------------------------------------------------
//
//  `rinf` was (1 to 3), ascending, in the original; here rinf(1) -> rinf[2],
//  rinf(2) -> rinf[1], rinf(3) -> rinf[0]. Status 2 of the original is
//  slct & rinf(3) & rinf(2) & rinf(1), that is {slct, rinf[0], rinf[1],
//  rinf[2]} here.
//============================================================================

module printerif #(
	parameter stbdelay = 2,
	parameter stblen   = 5
)(
	input            cs,
	input      [1:0] addr,
	input            rd,
	input            wr,
	input      [7:0] wrdat,
	output     [7:0] rddat,
	output           doe,
	output           drq,
	input            dack,
	input            tc,
	output           int,

	output reg       pstb,
	output reg [7:0] pd,
	input            ack,
	input            busy,
	input            pe,
	input            slct,
	input      [2:0] rinf,
	input            pow,
	output reg       inprm,
	output reg       exprm,
	input            fault,
	input            fuse,
	input            thsn,

	input            clk,
	input            rstn
);

localparam [1:0] WS_IDLE = 2'd0;
localparam [1:0] WS_DOUT = 2'd1;
localparam [1:0] WS_STB  = 2'd2;

reg  [1:0] wrstate;
reg  [7:0] stbcount;
reg        fltmsk, ackmsk;
reg        ackd, faultd;
reg        ready;
reg        st2read;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		wrstate  <= WS_IDLE;
		stbcount <= 8'd0;
		pstb     <= 1'b0;
		ready    <= 1'b1;
		pd       <= 8'h00;
	end
	else if(cs && wr && addr == 2'b00) begin
		pd       <= wrdat;
		wrstate  <= WS_DOUT;
		stbcount <= stbdelay - 1;
		ready    <= 1'b0;
	end
	else begin
		if(ack) ready <= 1'b1;
		case(wrstate)
			WS_DOUT:
				if(stbcount != 8'd0)
					stbcount <= stbcount - 8'd1;
				else begin
					pstb     <= 1'b1;
					wrstate  <= WS_STB;
					stbcount <= stblen - 1;
				end
			WS_STB:
				if(stbcount != 8'd0)
					stbcount <= stbcount - 8'd1;
				else begin
					pstb    <= 1'b0;
					wrstate <= WS_IDLE;
				end
			default:
				wrstate <= WS_IDLE;
		endcase
	end
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		inprm  <= 1'b0;
		exprm  <= 1'b0;
		fltmsk <= 1'b0;
		ackmsk <= 1'b0;
	end
	else if(cs && wr) begin
		case(addr)
			2'b01: begin
				inprm <= wrdat[1];
				exprm <= wrdat[2];
			end
			2'b10: begin
				fltmsk <= wrdat[0];
				ackmsk <= wrdat[1];
			end
			default: ;
		endcase
	end
end

// ACK and FAULT stay until the end of a read of 0x802
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		st2read <= 1'b0;
		ackd    <= 1'b0;
		faultd  <= 1'b0;
	end
	else begin
		if(cs && rd && addr == 2'b01)
			st2read <= 1'b1;
		else if(st2read) begin
			ackd    <= 1'b0;
			faultd  <= 1'b0;
			st2read <= 1'b0;		// defect closed: see the header
		end
		if(ack)   ackd   <= 1'b1;
		if(fault) faultd <= 1'b1;
	end
end

wire [7:0] streg1 = {busy, pe, fuse, thsn, pow, ackd, faultd, ready};
wire [7:0] streg2 = {4'b0000, slct, rinf[0], rinf[1], rinf[2]};

assign rddat = (addr == 2'b00) ? streg1 :
               (addr == 2'b01) ? streg2 : 8'h00;
assign doe   = cs & rd;

assign int = 1'b0;
assign drq = 1'b0;

endmodule
