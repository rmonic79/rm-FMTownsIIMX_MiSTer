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
//  PS/2 mouse receiver: initialises the device, then accumulates the moves of
//  the three-byte packets.
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  START-UP SEQUENCE, the standard PS/2 one:
//    0xFF Reset      -> waits for 0xAA (BAT completed) and then the ID
//    0xF6 Set default
//    0xF4 Enable data reporting
//  and from then on three-byte packets arrive: status, dX, dY.
//
//  FIRST BYTE: bit0 left button, bit1 right, bit4 sign of X, bit5 sign of Y,
//  bit6 X overflow, bit7 Y overflow. On overflow the position goes straight
//  to full scale, in the direction given by the sign.
//
//  ACCUMULATION: valX and valY are 10-bit positions with saturation. The delta
//  comes as 8 bits and is extended with its sign; if the result leaves bits
//  9:8 "00"/"11" it is clamped to 0x100 (positive) or 0x2FF (negative). Y is
//  SUBTRACTED, because on PS/2 Y grows upwards.
//
//  ----------------------------------------------------------------------
//  DEAD CODE FOUND, left where it is:
//  - `WAITCNT` is cleared at reset and NEVER set anywhere else, so the
//    "WAITCNT>0" branch is never true; with it the constants waitcont and
//    waitccount are inert.
//  - `M_RESET` is fixed at zero: the reset line of PS2IF is never used, the
//    mouse is reset with the 0xFF command.
//  - M_COL, M_PERR, MWAIT, RXDONE, RXRDY were declared and never used: here
//    only those really needed to connect PS2IF remain.
//  ----------------------------------------------------------------------
//============================================================================

module MOUSERECV #(
	parameter int CLKCYC = 20000,
	parameter int SFTCYC = 400
)
(
	input             MCLKIN,
	output            MCLKOUT,
	input             MDATIN,
	output            MDATOUT,

	output      [9:0] Xdat,
	output      [9:0] Ydat,
	output      [1:0] swdat,

	output reg        recv,
	input             clr,

	input             clk,
	input             rstn
);

localparam [3:0] P2ST_IDLE        = 4'd0,
                 P2ST_INIT        = 4'd1,
                 P2ST_RESET       = 4'd2,
                 P2ST_RESET_BAT   = 4'd3,
                 P2ST_IDRD        = 4'd4,
                 P2ST_SETDEF      = 4'd5,
                 P2ST_SETDEF_ACK  = 4'd6,
                 P2ST_DATAREP     = 4'd7,
                 P2ST_DATAREP_ACK = 4'd8,
                 P2ST_RECVDAT2    = 4'd9,
                 P2ST_RECVDAT3    = 4'd10;

localparam int WAITSEP    = 20;
localparam int WAITSCOUNT = WAITSEP * SFTCYC;

reg  [3:0] PS2STATE;
reg  [7:0] M_TXDAT;
reg        M_WRn;
// sized to WAITSCOUNT (8000, 13 bits), the only value it is loaded with
localparam int WSW = $clog2(WAITSCOUNT + 1);
reg [WSW-1:0] WAITSFT;

reg  [9:0] valX, valY;
reg        msbX, msbY;
reg        sw0, sw1;

wire [7:0] M_RXDAT;
wire       M_BUSY;
wire       M_RXED;
wire       SFT;

SFTCLK #(.SYS_CLK(CLKCYC), .OUT_CLK(SFTCYC), .selWIDTH(1)) MSFT (
	.sel(1'b1), .SFT(SFT), .clk(clk), .rstn(rstn)
);

PS2IF MOUSE (
	.DATIN   (M_TXDAT),
	.DATOUT  (M_RXDAT),
	.WRn     (M_WRn),
	.BUSY    (M_BUSY),
	.RXED    (M_RXED),
	.RESET   (1'b0),
	.COL     (),
	.PERR    (),
	.TWAIT   (1'b0),

	.KBCLKIN (MCLKIN),
	.KBCLKOUT(MCLKOUT),
	.KBDATIN (MDATIN),
	.KBDATOUT(MDATOUT),

	.SFT     (SFT),
	.clk     (clk),
	.rstn    (rstn)
);

always @(posedge clk or negedge rstn) begin : main
	reg [9:0] tmp;
	if(!rstn) begin
		PS2STATE <= P2ST_INIT;
		M_WRn    <= 1'b1;
		WAITSFT  <= '0;
		M_TXDAT  <= 8'h00;
		recv     <= 1'b0;
		valX     <= 10'd0;
		valY     <= 10'd0;
		msbX     <= 1'b0;
		msbY     <= 1'b0;
		sw0      <= 1'b0;
		sw1      <= 1'b0;
	end
	else begin
		M_WRn <= 1'b1;   // the write lasts a single pulse

		if(WAITSFT != '0) begin
			if(SFT) WAITSFT <= WAITSFT - WSW'(1);
		end
		else begin
			case(PS2STATE)
				P2ST_INIT: begin
					if(!M_BUSY) begin
						WAITSFT  <= WSW'(WAITSCOUNT);
						PS2STATE <= P2ST_RESET;
					end
				end

				P2ST_RESET: begin
					if(!M_BUSY) begin
						M_TXDAT  <= 8'hff;	// Reset
						M_WRn    <= 1'b0;
						PS2STATE <= P2ST_RESET_BAT;
					end
				end

				P2ST_RESET_BAT: begin
					// 0xAA = BAT completed
					if(M_RXED && (M_RXDAT == 8'haa)) PS2STATE <= P2ST_IDRD;
				end

				P2ST_IDRD: begin
		// any byte: it is the ID of the mouse
					if(M_RXED) begin
						WAITSFT  <= WSW'(WAITSCOUNT);
						PS2STATE <= P2ST_SETDEF;
					end
				end

				P2ST_SETDEF: begin
					if(!M_BUSY) begin
						M_TXDAT  <= 8'hf6;	// Set default
						M_WRn    <= 1'b0;
						PS2STATE <= P2ST_SETDEF_ACK;
					end
				end

				P2ST_SETDEF_ACK: begin
					if(M_RXED && (M_RXDAT == 8'hfa)) begin
						WAITSFT  <= WSW'(WAITSCOUNT);
						PS2STATE <= P2ST_DATAREP;
					end
				end

				P2ST_DATAREP: begin
					if(!M_BUSY) begin
						M_TXDAT  <= 8'hf4;	// Enable data reporting
						M_WRn    <= 1'b0;
						PS2STATE <= P2ST_DATAREP_ACK;
					end
				end

				P2ST_DATAREP_ACK: begin
					if(M_RXED && (M_RXDAT == 8'hfa)) PS2STATE <= P2ST_IDLE;
				end

				P2ST_IDLE: begin
					// first byte of the packet: buttons, signs, overflows
					if(M_RXED) begin
						if(M_RXDAT[7]) begin	// Y overflow
							valY <= M_RXDAT[5] ? 10'b0100000000 : 10'b1011111111;
						end
						if(M_RXDAT[6]) begin	// X overflow
							valX <= M_RXDAT[4] ? 10'b1011111111 : 10'b0100000000;
						end
						sw1      <= M_RXDAT[1];
						sw0      <= M_RXDAT[0];
						msbY     <= M_RXDAT[5];
						msbX     <= M_RXDAT[4];
						PS2STATE <= P2ST_RECVDAT2;
					end
				end

				P2ST_RECVDAT2: begin	// delta X
					if(M_RXED) begin
						tmp = valX + {msbX, msbX, M_RXDAT};
						case(tmp[9:8])
							2'b01:   valX <= 10'b0100000000;
							2'b10:   valX <= 10'b1011111111;
							default: valX <= tmp;
						endcase
						PS2STATE <= P2ST_RECVDAT3;
					end
				end

				P2ST_RECVDAT3: begin	// delta Y, which is SUBTRACTED
					if(M_RXED) begin
						tmp = valY - {msbY, msbY, M_RXDAT};
						case(tmp[9:8])
							2'b01:   valY <= 10'b0100000000;
							2'b10:   valY <= 10'b1011111111;
							default: valY <= tmp;
						endcase
						recv     <= 1'b1;
						PS2STATE <= P2ST_IDLE;
					end
				end

				default: PS2STATE <= P2ST_IDLE;
			endcase
		end

		// OUTSIDE the chain of waits: the host clears it once it has read.
		if(clr) begin
			valX <= 10'd0;
			valY <= 10'd0;
			recv <= 1'b0;
		end
	end
end

assign Xdat  = valX;
assign Ydat  = valY;
assign swdat = {sw1, sw0};

endmodule
