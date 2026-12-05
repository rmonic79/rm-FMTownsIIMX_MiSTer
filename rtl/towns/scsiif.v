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
//  SCSI interface to the bus: registers 0x0C30 (data) and 0x0C32 (status /
//  control), plus the machine that carries the REQ/ACK handshake.
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  VERILOG-2001, NOT SystemVerilog: there is a port named `int`, a reserved
//  word in SystemVerilog. The same reason timers.v is Verilog.
//
//  COMPARISON WITH THE REFERENCE (Tsugaru scsi.cpp).
//
//  STATUS register, read of 0x0C32 (scsi.cpp:562-573):
//      0x80 REQ   0x40 I_O   0x20 MSG   0x10 C_D   0x08 BUSY
//      0x02 INT   0x01 PERR
//  it matches bit by bit. PERR here is fixed at zero: the parity error is not
//  modelled, here or in the reference, which never raises it.
//
//  CONTROL register, write of 0x0C32 (scsi.cpp:479-511):
//      0x01 RST   0x02 DMAE   0x04 SEL   0x10 ATN   0x40 IMSK   0x80 WEN
//  they match. Bits 0x08 and 0x20 are WB and RMSK here, and in the reference
//  they are EMPTY branches declared on purpose ("if(0!=(data&0x08)){}"): they
//  concern the WORD transfer, which it does not perform but declares
//  available by answering 0x7F to 0x0C34 (scsi.cpp:575-578). Here the word
//  transfer really exists and WB commands it, with the high byte held in
//  `udat` between the two handshakes.
//
//  DIVERGENCE NOTED, not fixed: in the reference EVERY access to 0x0C30
//  clears INT at once (scsi.cpp:474-475 on write, 558-559 on read). Here
//  `ireq` drops inside the states of the machine (st_write on the data
//  written, st_read on the data read), so an access to the data register made
//  OUTSIDE those states does not lower the interrupt. On the paths the driver
//  uses the two behaviours coincide, because the access always arrives in the
//  state that waits for it; changing it blindly would be a guess, so it stays
//  written here.
//============================================================================

module scsiif
(
	input             cs,
	input             addr,
	input             rd,
	input             wr,
	output      [7:0] rdat,
	input       [7:0] wdat,
	output            doe,
	output            int,
	output            drq,
	input             dack,
	output reg [15:0] drdat,
	input      [15:0] dwdat,

	output reg        SEL,
	output reg        RST,
	output reg        ATN,
	output reg        ACK,

	input             REQ,
	input             IO,
	input             MSG,
	input             CD,
	input             BUSY,

	output reg  [7:0] DATOUT,
	input       [7:0] DATIN,
	output            DOUTEN,

	input             clk,
	input             rstn
);

//----------------------------------------------------------------------------
// Handshake states.
//   st_write  : the target asks for a byte (I_O=0), wait for who gives it
//   st_read   : the target offers a byte (I_O=1), wait for who takes it
//   st_ackww  : outgoing word, first byte delivered, wait for REQ low
//   st_write2 : outgoing word, deliver the high byte
//   st_read2  : incoming word, first byte taken, wait for REQ low
//   st_ackrw  : incoming word, take the high byte
//   st_ack    : ACK high, wait for the target to lower REQ
//----------------------------------------------------------------------------
localparam [2:0] ST_IDLE   = 3'd0,
                 ST_READ2  = 3'd1,
                 ST_READ   = 3'd2,
                 ST_WRITE  = 3'd3,
                 ST_WRITE2 = 3'd4,
                 ST_ACKRW  = 3'd5,
                 ST_ACKWW  = 3'd6,
                 ST_ACK    = 3'd7;

reg [2:0] state;

reg       DMAE;      // DMA transfer enabled
reg       IMSK;      // mask of the status interrupt
reg       WEN;       // enable of the data bus drivers
reg       RMSK;      // mask of the DRQ interrupt
reg       WB;        // WORD transfer instead of byte
reg [7:0] txdat;     // byte to deliver to the target
reg       sreq;      // REQ sampled
reg [7:0] sdatin;    // DATIN sampled
reg       indat;     // a byte written by the CPU not yet delivered
reg       datrded;   // end-of-read pulse of the data register
reg       lrd;       // previous state of the access to the data register
reg [7:0] udat;      // HIGH byte of the outgoing word
reg       drqb;
reg       ireq;

wire [7:0] status;
wire       INTb;
wire       dirq;
wire       datrd;

// Sampling of the asynchronous inputs of the SCSI bus.
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		sreq   <= 1'b0;
		sdatin <= 8'h00;
	end
	else begin
		sreq   <= REQ;
		sdatin <= DATIN;
	end
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		SEL    <= 1'b0;
		RST    <= 1'b0;
		ATN    <= 1'b0;
		ACK    <= 1'b0;
		DMAE   <= 1'b0;
		IMSK   <= 1'b0;
		WEN    <= 1'b0;
		RMSK   <= 1'b0;
		WB     <= 1'b0;
		txdat  <= 8'h00;
		DATOUT <= 8'h00;
		state  <= ST_IDLE;
		drqb   <= 1'b0;
		ireq   <= 1'b0;
		indat  <= 1'b0;
		udat   <= 8'h00;
		drdat  <= 16'h0000;
	end
	else begin
		// CPU WRITES.
		// They come BEFORE the state machine, as in the original: if in the
		// same cycle the machine assigns the same signals, it wins. Swapping
		// the order would change the behaviour.
		if(cs && wr) begin
			if(!addr) begin
				txdat <= wdat;
				indat <= 1'b1;
			end
			else begin
				RST  <= wdat[0];
				DMAE <= wdat[1];
				SEL  <= wdat[2];
				WB   <= wdat[3];
				ATN  <= wdat[4];
				RMSK <= wdat[5];
				IMSK <= wdat[6];
				WEN  <= wdat[7];
				// Raising SEL puts on the bus the byte already written in the
				// data register: it is the ID of the target of the selection.
				if(wdat[2]) begin
					DATOUT <= txdat;
					indat  <= 1'b0;
				end
			end
		end

		case(state)
			ST_IDLE: begin
				if(sreq) begin
					if(!IO) begin
						// the target wants a byte FROM us
						if(DMAE && !CD) drqb <= 1'b1;
						else            ireq <= 1'b1;
						state <= ST_WRITE;
					end
					else begin
						// the target offers a byte TO us
						if(DMAE && !CD) begin
							drdat[7:0] <= DATIN;
							if(WB) begin
								// word: the first byte is taken at once and the
								// second is fetched
								ACK   <= 1'b1;
								state <= ST_READ2;
							end
							else begin
								state <= ST_READ;
								drqb  <= 1'b1;
							end
						end
						else begin
							txdat <= DATIN;
							state <= ST_READ;
							ireq  <= 1'b1;
						end
					end
				end
			end

			ST_WRITE: begin
				if(indat) begin
					DATOUT <= txdat;
					indat  <= 1'b0;
					ACK    <= 1'b1;
					state  <= ST_ACK;
					ireq   <= 1'b0;
					drqb   <= 1'b0;
				end
				else if(dack) begin
					DATOUT <= dwdat[7:0];
					if(WB) begin
						udat  <= dwdat[15:8];
						state <= ST_ACKWW;
					end
					else begin
						state <= ST_ACK;
					end
					ACK  <= 1'b1;
					ireq <= 1'b0;
					drqb <= 1'b0;
				end
			end

			ST_ACKWW: begin
				if(!sreq) begin
					ACK   <= 1'b0;
					ireq  <= 1'b0;
					drqb  <= 1'b0;
					state <= ST_WRITE2;
				end
			end

			ST_WRITE2: begin
				if(sreq) begin
					DATOUT <= udat;
					ACK    <= 1'b1;
					state  <= ST_ACK;
				end
			end

			ST_READ2: begin
				if(!sreq) begin
					ACK   <= 1'b0;
					state <= ST_ACKRW;
				end
			end

			ST_ACKRW: begin
				if(sreq) begin
					drdat[15:8] <= DATIN;
					drqb        <= 1'b1;
					state       <= ST_READ;
				end
			end

			ST_READ: begin
				if(datrded || dack) begin
					ACK   <= 1'b1;
					ireq  <= 1'b0;
					drqb  <= 1'b0;
					state <= ST_ACK;
				end
			end

			ST_ACK: begin
				if(!sreq) begin
					DATOUT <= 8'h00;
					ACK    <= 1'b0;
					ireq   <= 1'b0;
					drqb   <= 1'b0;
					state  <= ST_IDLE;
				end
			end

			default: state <= ST_IDLE;
		endcase
	end
end

// End of read of the data register: pulse on the FALLING EDGE of the access,
// so the byte has already been sampled by the CPU when the machine advances.
assign datrd = cs & rd & ~addr;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		datrded <= 1'b0;
		lrd     <= 1'b0;
	end
	else begin
		datrded <= (~datrd & lrd);
		lrd     <= datrd;
	end
end

assign drq    = drqb;
assign dirq   = drqb & RMSK;
assign status = {REQ, IO, MSG, CD, BUSY, 1'b0, INTb, 1'b0};
assign DOUTEN = WEN;
assign rdat   = (~addr) ? sdatin : status;
assign doe    = cs & rd;
assign INTb   = ireq & IMSK;
assign int    = INTb | dirq;

endmodule
