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
//  8251 USART of the RS-232C port: 0x0A00 data, 0x0A02 status/command.
//
//  From the original VHDL, same ports. Uses rxframe, txframe, sftdiv, PARITYG
//  and g_srff.
//
//  Compared with Tsugaru (src/i8251/i8251.cpp) and with MAME
//  (devices/machine/i8251.cpp):
//  - after reset the first byte to 0x0A02 is the MODE: bits 1:0 baud factor
//    (00 = synchronous), 3:2 length, 4 parity enabled, 5 even parity, 7:6
//    stop. Then the bytes are COMMANDS: bit 0 TxEN, 1 DTR, 2 RxEN, 3 break,
//    4 clear the errors, 5 RTS, 6 back to mode. It matches;
//  - status: bit 0 TxRDY, 1 RxRDY, 2 TxEMPTY, 3 PE, 4 OE, 5 FE, 6 SYNDET,
//    7 DSR. It matches.
//
//  NOTE: ON THE MiSTer THIS PORT IS NOT CONNECTED. In TOWNSMiSTer.sv TxCn and
//  RxCn are tied to 1 (no baud clock: nothing sends or receives), RxD to 1,
//  TXD unconnected. Registers and interrupt exist and can be read.
//
//  ----------------------------------------------------------------------
//  TWO DEFECTS FIXED
//
//  1) THE MODE AND COMMAND REGISTERS WERE NOT IN THE RESET. BAUD, CLEN, PEN,
//     PEV, STOP, the sync characters, TxEN, DTR, RxEN, SBRK, RTS and EH were
//     undefined at power-up, until the first programming. TxEN in particular
//     could start on. Now they start from the values of i8251::Reset
//     (i8251.cpp:11-38): transmitter and receiver off, DTR and RTS low, 8
//     bits, parity disabled and even, 1 stop bit, factor 64.
//
//  2) THE x64 FACTOR COUNTED 256 PULSES PER BIT. For BAUD = 11 the original
//     turned on the /4 prescaler (presval = "11") AND set the bit width to
//     "000000", that is 64: 4 x 64 = 256. The half bit of wait after the
//     start, with width 0, also became a whole bit (rxframe). Now the width
//     for x64 is 16 with the /4 prescaler: exactly 64, and the half bit is 8
//     again. x1 and x16 do not change.
//
//  And, of form: the original wrote `prescen<='0'` inside a when, which is a
//  COMPARISON (less than or equal), not an assignment; for a std_logic it gave
//  the same result. Here it is written for what it means.
//  ----------------------------------------------------------------------
//
//  LEFT AS IT WAS, where the references disagree or say nothing:
//  - in synchronous mode two sync characters are expected; Tsugaru expects
//    none, MAME one or two according to bit 7 of the mode;
//  - TxRDY and TxEMPTY are already one before the first mode; Tsugaru raises
//    them at the write of the mode ("TBIOS expects TxE=1 and TxRDY=1
//    immediately after reset");
//  - the interrupt: here it is an edge of receive or end of transmission, in
//    Tsugaru it is the level of TxRDY/RxRDY/SYNDET with the enables of
//    0x0A08 (serialport.cpp:341-350), and 0x0A06 (interrupt reason) does not
//    exist in the core.
//============================================================================

module e8251
(
	input        WRn,
	input        RDn,
	input        C_Dn,
	input        CSn,
	input  [7:0] DATIN,
	output [7:0] DATOUT,
	output       DATOE,
	output       INTn,

	output       TXD,
	input        RxD,

	input        DSRn,
	output       DTRn,
	output       RTSn,
	input        CTSn,

	output       TxRDY,
	output       TxEMP,
	output       RxRDY,

	input        TxCn,
	input        RxCn,

	input        clk,
	input        rstn
);

// ---------------------------------------------------------------- registers
reg  [1:0] BAUD;
reg  [1:0] CLEN;
reg        PEN;
reg        PEV;
reg  [1:0] STOP;
reg  [7:0] SYNCCH1;
reg  [7:0] SYNCCH2;
reg        EH;
reg        RTS;
reg        SBRK;
reg        RxEN;
reg        DTR;
reg        TxEN;

localparam [1:0] CN_MODE  = 2'd0;
localparam [1:0] CN_SYNC1 = 2'd1;
localparam [1:0] CN_SYNC2 = 2'd2;
localparam [1:0] CN_CMD   = 2'd3;
reg  [1:0] cmdnum;

// ---------------------------------------------------------------- frame parameters
wire [3:0] datlen = !PEN ? (4'd5 + {2'b00, CLEN}) : (4'd6 + {2'b00, CLEN});
wire [2:0] stoplen = 3'd1 + {1'b0, STOP};
// x1 and synchronous: 1; x16: 16; x64: 16 after the /4 prescaler (defect 2)
wire [5:0] bitwidth = (BAUD == 2'b10 || BAUD == 2'b11) ? 6'd16 : 6'd1;
wire       prescen  = (BAUD == 2'b11);
wire [1:0] presval  = prescen ? 2'b11 : 2'b00;

// ---------------------------------------------------------------- baud clock
reg  [1:0] lrxcn, ltxcn;
reg        rxce, txce;
wire       sftrxb, sfttxb;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		lrxcn <= 2'b11;
		ltxcn <= 2'b11;
		rxce  <= 1'b0;
		txce  <= 1'b0;
	end
	else begin
		rxce  <= (lrxcn == 2'b01);
		txce  <= (ltxcn == 2'b01);
		lrxcn <= {lrxcn[0], RxCn};
		ltxcn <= {ltxcn[0], TxCn};
	end
end

sftdiv #(.width(2)) rps (.sel(presval), .sftin(rxce), .sftout(sftrxb), .clk(clk), .rstn(rstn));
sftdiv #(.width(2)) tps (.sel(presval), .sftin(txce), .sftout(sfttxb), .clk(clk), .rstn(rstn));

wire sftrx = sftrxb & RxEN;
wire sfttx = sfttxb & TxEN;

// ---------------------------------------------------------------- trame
wire [8:0] rxdat;
wire [8:0] txdat;
wire       rxed;
wire       feset;
wire       txbusy;
wire       txbemp;
wire       txwr;

rxframe #(.maxlen(9), .maxwid(6)) rxf (
	.SD(RxD), .SFT(sftrx), .WIDTH(bitwidth), .LEN(datlen),
	.DATA(rxdat), .DONE(rxed), .BUSY(), .STOPERR(feset), .SFTRST(1'b0),
	.clk(clk), .rstn(rstn)
);

txframe #(.maxlen(9), .maxwid(6)) txf (
	.SD(TXD), .DRCNT(txbusy), .SFT(sfttx), .WIDTH(bitwidth), .LEN(datlen),
	.STPLEN(stoplen), .DATA(txdat), .WRITE(txwr), .BUFEMP(txbemp),
	.clk(clk), .rstn(rstn)
);

// ---------------------------------------------------------------- accesses from the bus
wire IORD_DAT = !CSn && !RDn && !C_Dn;
wire IORD_STA = !CSn && !RDn &&  C_Dn;
wire IOWR_DAT = !CSn && !WRn && !C_Dn;
wire IOWR_CMD = !CSn && !WRn &&  C_Dn;

reg  [1:0] lRD_DAT, lRD_STA, lWR_DAT, lWR_CMD;
reg        RD_DAT, RD_STA, WR_DAT, WR_CMD;
reg  [7:0] lWDAT;
reg  [7:0] IOWDAT;

// the events take effect at the END of the access, as in the original
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		lRD_DAT <= 2'b00;
		lRD_STA <= 2'b00;
		lWR_DAT <= 2'b00;
		lWR_CMD <= 2'b00;
		RD_DAT  <= 1'b0;
		RD_STA  <= 1'b0;
		WR_DAT  <= 1'b0;
		WR_CMD  <= 1'b0;
		lWDAT   <= 8'h00;
		IOWDAT  <= 8'h00;
	end
	else begin
		RD_DAT <= (lRD_DAT == 2'b10);
		RD_STA <= (lRD_STA == 2'b10);
		WR_DAT <= (lWR_DAT == 2'b10);
		WR_CMD <= (lWR_CMD == 2'b10);
		if(lWR_DAT[0] || lWR_CMD[0])
			IOWDAT <= lWDAT;
		lRD_DAT <= {lRD_DAT[0], IORD_DAT};
		lRD_STA <= {lRD_STA[0], IORD_STA};
		lWR_DAT <= {lWR_DAT[0], IOWR_DAT};
		lWR_CMD <= {lWR_CMD[0], IOWR_CMD};
		lWDAT   <= DATIN;
	end
end

// ---------------------------------------------------------------- parity
wire [7:0] tparin = (CLEN == 2'b11) ? IOWDAT :
                    (CLEN == 2'b10) ? {1'b0,   IOWDAT[6:0]} :
                    (CLEN == 2'b01) ? {2'b00,  IOWDAT[5:0]} :
                                      {3'b000, IOWDAT[4:0]};
wire [8:0] rparin = (CLEN == 2'b11) ? rxdat :
                    (CLEN == 2'b10) ? {1'b0,   rxdat[7:0]} :
                    (CLEN == 2'b01) ? {2'b00,  rxdat[6:0]} :
                                      {3'b000, rxdat[5:0]};
wire tparity, rparity;

PARITYG #(.WIDTH(8)) tpar (.DAT(tparin), .O_En(~PEV), .PAR(tparity));
PARITYG #(.WIDTH(9)) rpar (.DAT(rparin), .O_En(~PEV), .PAR(rparity));

// ---------------------------------------------------------------- mode and command
reg pereset, oereset, fereset;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		cmdnum  <= CN_MODE;
		pereset <= 1'b0;
		oereset <= 1'b0;
		fereset <= 1'b0;
// values of i8251::Reset (defect 1)
		BAUD    <= 2'b11;		// preScale=64
		CLEN    <= 2'b11;		// dataLength=8
		PEN     <= 1'b0;		// parityEnabled=false
		PEV     <= 1'b1;		// evenParity=true
		STOP    <= 2'b01;		// stopBits=1
		SYNCCH1 <= 8'h00;
		SYNCCH2 <= 8'h00;
		TxEN    <= 1'b0;
		DTR     <= 1'b0;
		RxEN    <= 1'b0;
		SBRK    <= 1'b0;
		RTS     <= 1'b0;
		EH      <= 1'b0;
	end
	else begin
		pereset <= 1'b0;
		oereset <= 1'b0;
		fereset <= 1'b0;
		if(WR_CMD) begin
			case(cmdnum)
				CN_MODE: begin
					BAUD <= IOWDAT[1:0];
					CLEN <= IOWDAT[3:2];
					PEN  <= IOWDAT[4];
					PEV  <= IOWDAT[5];
					STOP <= IOWDAT[7:6];
					cmdnum <= (IOWDAT[1:0] == 2'b00) ? CN_SYNC1 : CN_CMD;
				end
				CN_SYNC1: begin
					SYNCCH1 <= IOWDAT;
					cmdnum  <= CN_SYNC2;
				end
				CN_SYNC2: begin
					SYNCCH2 <= IOWDAT;
					cmdnum  <= CN_CMD;
				end
				CN_CMD: begin
					TxEN    <= IOWDAT[0];
					DTR     <= IOWDAT[1];
					RxEN    <= IOWDAT[2];
					SBRK    <= IOWDAT[3];
					pereset <= IOWDAT[4];
					oereset <= IOWDAT[4];
					fereset <= IOWDAT[4];
					RTS     <= IOWDAT[5];
					if(IOWDAT[6]) cmdnum <= CN_MODE;
					EH      <= IOWDAT[7];
				end
			endcase
		end
	end
end

assign txdat = (CLEN == 2'b11) ? {tparity, IOWDAT} :
               (CLEN == 2'b10) ? {1'b0,   tparity, IOWDAT[6:0]} :
               (CLEN == 2'b01) ? {2'b00,  tparity, IOWDAT[5:0]} :
                                 {3'b000, tparity, IOWDAT[4:0]};

assign txwr = WR_DAT & TxEN;

// ---------------------------------------------------------------- reception and interrupt
reg  RxRDYb;
reg  oeset, peset;
reg  RXINT, TXINT;
reg  ltxemp;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		RxRDYb <= 1'b0;
		oeset  <= 1'b0;
		peset  <= 1'b0;
		RXINT  <= 1'b0;
	end
	else begin
		oeset <= 1'b0;
		peset <= 1'b0;
		if(rxed) begin
			RXINT <= 1'b1;
			if(RxRDYb)            oeset <= 1'b1;
			if(PEN && rparity)    peset <= 1'b1;
			RxRDYb <= 1'b1;
		end
		else if(RD_DAT) begin
			RxRDYb <= 1'b0;
			RXINT  <= 1'b0;
		end
		else if(RD_STA || WR_CMD)
			RXINT <= 1'b0;
	end
end

// ltxemp was a variable without reset in the original: here it starts at 1, as
// txbemp after reset, so the first cycle does not show a false edge
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		TXINT  <= 1'b0;
		ltxemp <= 1'b1;
	end
	else begin
		if(!ltxemp && txbemp)
			TXINT <= 1'b1;
		else if(WR_DAT || RD_STA || WR_CMD)
			TXINT <= 1'b0;
		ltxemp <= txbemp;
	end
end

assign INTn = ~(RXINT | TXINT);

// ---------------------------------------------------------------- status and outputs
wire PE, OE, FE;
g_srff PEF (.set(peset), .reset(pereset), .q(PE), .clk(clk), .rstn(rstn));
g_srff OEF (.set(oeset), .reset(oereset), .q(OE), .clk(clk), .rstn(rstn));
g_srff FEF (.set(feset), .reset(fereset), .q(FE), .clk(clk), .rstn(rstn));

wire TxRDYb = txbemp;
wire TxEMPb = TxRDYb & ~txbusy;

wire [7:0] STATUS  = {~DSRn, 1'b0, FE, OE, PE, TxEMPb, RxRDYb, TxRDYb};
wire [7:0] RECVDAT = (CLEN == 2'b11) ? rxdat[7:0] :
                     (CLEN == 2'b10) ? {1'b0,   rxdat[6:0]} :
                     (CLEN == 2'b01) ? {2'b00,  rxdat[5:0]} :
                                       {3'b000, rxdat[4:0]};

assign RxRDY  = RxRDYb;
assign TxEMP  = TxEMPb;
assign TxRDY  = (!CTSn && TxEN) ? TxRDYb : 1'b0;
assign RTSn   = ~RTS;
assign DTRn   = ~DTR;
assign DATOUT = C_Dn ? STATUS : RECVDAT;
assign DATOE  = IORD_DAT | IORD_STA;

endmodule
