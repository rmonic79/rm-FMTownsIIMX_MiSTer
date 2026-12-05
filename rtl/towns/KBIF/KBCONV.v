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
//  Keyboard and mouse converter: takes the PS/2 codes, translates them into
//  those of the FM Towns keyboard and queues them in a FIFO the machine reads.
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  VERILOG-2001, NOT SystemVerilog: there is a port named `int`, a reserved
//  word in SystemVerilog. The same reason as scsiif.v and timers.v.
//
//  ----------------------------------------------------------------------
//  THE TWO REGISTERS
//    0x600 (addr=0): byte 0 = data from the FIFO, byte 1 = status (IBF, OBF)
//                    on write, byte 0 = 0xA1/0xA2 -> reset; byte 2 with
//                    bits 23:21 = "101" -> 5-bit command
//    0x604 (addr=1): bit 0 = interrupt mask
//
//  THE TRANSLATION of the codes goes through `kbtbl`, a 256-byte table made
//  by the wizard (kbtbl.v, kbtbl.mif). The 0xE0 prefix turns on the high bit
//  of the address, the 0xF0 prefix marks the release of the key.
//
//  THE PACKET that goes into the FIFO has two bytes:
//      first:  "101" + break + ctrl + shift + "00"   (or "1111"+... if repeated)
//      second: '0' + 7-bit code
//  and for the mouse three bytes, with the header "111001" plus the two signs.
//
//  ----------------------------------------------------------------------
//  FIXED EARLIER AND KEPT HERE
//
//  The interrupt is `intreq`, a latch armed on NEW DATA and cleared when the
//  machine reads 0x600 -- NOT `fifoex` (FIFO not empty), which is a LEVEL.
//  With the PIC in level trigger, `fifoex` fired IRQ1 again as long as bytes
//  stayed in the queue: the handler came back on the same keyboard reset
//  bytes (B0 7F E8 25) and the menu looped.
//  The reference does the same: keyboard.cpp:489, every read of 0x600 calls
//  SetInterruptRequestBit(false).
//
//  ----------------------------------------------------------------------
//  FIXED: WRITING A1/A2 TO THE DATA REGISTER NO LONGER RESETS THE KEYBOARD
//
//  The reference says it in its own words (keyboard.cpp:421-429), with the
//  reset call left commented out on purpose:
//
//      // Looks like Writing A1 or A2 to keyboard data will return
//      // B0 7F E8 25, but not reset the keyboard controller.
//      // If it resets, F-29 Retaliator won't start (probably because
//      // keyboard INT is disabled in state.Reset()).
//      // state.Reset();
//      nFifoFilled=0;
//      PushFifo(0xB0,0x7F); PushFifo(0xE8,0x25);
//
//  Here the same write went to KS_RESET, that is it redid the WHOLE start-up
//  of the PS/2 -- command 0xFF, wait for the BAT, read of the ID, LEDs,
//  repeat -- and for about a hundred milliseconds the keyboard vanished. Now
//  `cmdnorst` tells the two paths apart: from the DATA register B0 7F E8 25
//  is answered and it goes back to idle, from the COMMAND register (0x602) the
//  reset stays, which is what the reference does too (keyboard.cpp:447-471,
//  verified case by case: A0 -> B0 7F E8 25, A1 -> B0 7F).
//
//  ----------------------------------------------------------------------
//  DEAD CODE FOUND, left where it is
//  - `KB_RESET` is fixed at zero: the reset line of PS2IF is not used, the
//    keyboard is reset with the 0xFF command.
//  - `KB_COL` and `KB_PERR` are looked at by nobody.
//  - `waitrcount` is declared and never used.
//
//  ALSO FIXED: the repeat rate. `ps2tmat` was computed and sent to nobody,
//  and on top of that tst300 fell on 750 ms. See the table above its
//  declaration.
//  - `intmsk` is no longer cleared by the reset commands: the two lines that
//    did it are commented out in the original. Kept as it is.
//============================================================================

module KBCONV #(
	parameter CLKCYC = 20000,
	parameter SFTCYC = 400,
	parameter RPSET  = 1,
	parameter KWAIT  = 960
)
(
	input             cs,
	input             addr,
	input       [3:0] bsel,
	input             rd,
	input             wr,
	output     [31:0] rdat,
	input      [31:0] wdat,
	output            doe,
	output            int,

	input             KBCLKIN,
	output            KBCLKOUT,
	input             KBDATIN,
	output            KBDATOUT,

	input             mous_recv,
	output reg        mous_clr,
	input       [9:0] mous_Xdat,
	input       [9:0] mous_Ydat,
	input       [1:0] mous_swdat,

	input             emuen,
	output reg        emurx,
	output reg  [7:0] emurxdat,
	input             clk,
	input             rstn
);

//----------------------------------------------------------------------------
// 5-bit commands the machine sends in byte 2 of 0x600.
//----------------------------------------------------------------------------
localparam [4:0] CMD_RESET   = 5'b00001,
                 CMD_RESET3  = 5'b00000,
                 CMD_SIMON   = 5'b00100,
                 CMD_SIMOFF  = 5'b00101,
                 CMD_TST400  = 5'b01001,
                 CMD_TST500  = 5'b01010,
                 CMD_TST300  = 5'b01011,
                 CMD_TRP50   = 5'b01100,
                 CMD_TRP30   = 5'b01101,
                 CMD_TRP20   = 5'b01110,
                 CMD_SLANON  = 5'b10000,
                 CMD_SLANOFF = 5'b10001,
                 CMD_NMIACK  = 5'b10010;

localparam [4:0] KS_IDLE       = 5'd0,
                 KS_RESET      = 5'd1,
                 KS_RESET_BAT  = 5'd2,
                 KS_IDRD       = 5'd3,
                 KS_IDRD_ACK   = 5'd4,
                 KS_IDRD_LB    = 5'd5,
                 KS_IDRD_HB    = 5'd6,
                 KS_LEDS       = 5'd7,
                 KS_LEDW       = 5'd8,
                 KS_LEDB       = 5'd9,
                 KS_LEDS_ACK   = 5'd10,
                 KS_SETREPS    = 5'd11,
                 KS_SETREPW    = 5'd12,
                 KS_SETREPB    = 5'd13,
                 KS_SETREP_ACK = 5'd14,
                 KS_RDTBL      = 5'd15,
                 KS_WDAT1      = 5'd16,
                 KS_WDAT2      = 5'd17,
                 KS_RESET_W1   = 5'd18,
                 KS_RESET_W2   = 5'd19,
                 KS_RESET_W3   = 5'd20,
                 KS_RESET_W4   = 5'd21,
                 KS_RESET_W5   = 5'd22,
                 KS_RESET_W6   = 5'd23,
                 KS_MOUS0      = 5'd24,
                 KS_MOUS1      = 5'd25,
                 KS_MOUS2      = 5'd26;

localparam WAITLEN    = CLKCYC * 1000 / KWAIT;
localparam WAITCONT   = 1;    // ms
localparam WAITSEP    = 20;   // ms
localparam WAITCCOUNT = SFTCYC * WAITCONT;
localparam WAITSCOUNT = SFTCYC * WAITSEP;

reg  [4:0] KBSTATE;
reg        E0en, F0en;
reg        semuen;
reg        shiften, ctrlen;
reg        keyrecv;
reg        brk;
reg        rep;
reg  [7:0] lastkey;
reg  [7:0] TBLADR;
reg        cmdrecv;
reg  [4:0] cmddat;
reg  [1:0] curtstart, curtrep;
reg        intmsk;
reg        simen, slaen;
reg        intreq;
reg        IBF;
reg  [7:0] fifowdat;
reg        fifowr;
reg        fiford;
reg  [7:0] KB_TXDAT;
reg        KB_WRn;
// The wait counters, sized to the largest value they are loaded with:
// WAITLEN-1 (69443 at 66.67 MHz, 17 bits) and WAITSCOUNT (8000, 13 bits).
// They were 32 bits wide, with the decrement, the compare and the load mux
// of bits that could never be set.
localparam WCW = $clog2(WAITLEN);
localparam WSW = $clog2(WAITSCOUNT + 1);
localparam [31:0] WAITLEN_1_32  = WAITLEN - 1;
localparam [31:0] WAITCCOUNT_32 = WAITCCOUNT;
localparam [31:0] WAITSCOUNT_32 = WAITSCOUNT;
localparam [WCW-1:0] WC_0 = 0, WC_1 = 1, WC_2 = 2, WC_LEN1 = WAITLEN_1_32[WCW-1:0];
localparam [WSW-1:0] WS_0 = 0, WS_1 = 1, WS_CC = WAITCCOUNT_32[WSW-1:0], WS_SC = WAITSCOUNT_32[WSW-1:0];
reg [WCW-1:0] WAITCNT;
reg [WSW-1:0] WAITSFT;
reg  [7:0] MOUS_TX0, MOUS_TX1, MOUS_TX2;
reg        lrd;
reg        cmdnorst;   // the request comes from the DATA register: no reset

wire [7:0] TBLDAT;
wire [7:0] TBLADRx;
wire [7:0] KB_RXDAT;
wire       KB_BUSY;
wire       KB_RXED;
wire       SFT;
wire [7:0] fifordat;
wire       fifoex;
wire [7:0] kbstatus;
wire [7:0] kbintsrc;
wire       intb;
wire       OBF;
wire       vrd;

always @(posedge clk) semuen <= emuen;

SFTCLK #(.SYS_CLK(CLKCYC), .OUT_CLK(SFTCYC), .selWIDTH(1)) KBSFT (
	.sel(1'b1), .SFT(SFT), .clk(clk), .rstn(rstn)
);

PS2IF #(.SFTCYC(400), .STCLK(150), .TOUT(150)) KB (
	.DATIN   (KB_TXDAT),
	.DATOUT  (KB_RXDAT),
	.WRn     (KB_WRn),
	.BUSY    (KB_BUSY),
	.RXED    (KB_RXED),
	.RESET   (1'b0),
	.COL     (),
	.PERR    (),
	.TWAIT   (1'b0),

	.KBCLKIN (KBCLKIN),
	.KBCLKOUT(KBCLKOUT),
	.KBDATIN (KBDATIN),
	.KBDATOUT(KBDATOUT),

	.SFT     (SFT),
	.clk     (clk),
	.rstn    (rstn)
);

//----------------------------------------------------------------------------
// Repeat byte for the PS/2 keyboard (argument of command 0xF3).
//
// PS/2 does not have the values of the FM Towns, so for each one the NEAREST
// of those that exist is taken. The two formulas are of the AT standard:
//   delay  (bits 6:5) = (D + 1) * 250 ms           -> 250, 500, 750, 1000
//   period (bits 4:0) = (8 + A) * 2^B * 4.17 ms    with A = bits 2:0, B = bits 4:3
//
//   command  wanted   byte    PS/2
//   tst500   500 ms   01      500 ms    exact
//   tst400   400 ms   01      500 ms    the nearest
//   tst300   300 ms   00      250 ms    the nearest
//   trp50     50 ms   00100    50.0 ms  exact
//   trp30     30 ms   00000    33.3 ms  the fastest there is
//   trp20     20 ms   00000    33.3 ms  the fastest there is
//
// FIXED tst300: it was "10" = 750 ms, that is the FARTHEST after 1000, while
// the other five cases already followed the nearest-value rule.
//----------------------------------------------------------------------------
wire [7:0] ps2tmat;
assign ps2tmat[7]   = 1'b0;
assign ps2tmat[6:5] = (curtstart == 2'b01) ? 2'b01 :   // 400 ms -> 500
                      (curtstart == 2'b10) ? 2'b01 :   // 500 ms -> 500
                      (curtstart == 2'b11) ? 2'b00 :   // 300 ms -> 250
                                             2'b01;
assign ps2tmat[4:0] = (curtrep == 2'b00) ? 5'b00100 :
                      (curtrep == 2'b01) ? 5'b00000 :
                      (curtrep == 2'b10) ? 5'b00000 : 5'b00000;

//----------------------------------------------------------------------------
// Registers written by the machine.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		curtstart <= 2'b01;
		curtrep   <= 2'b01;
		cmdrecv   <= 1'b0;
		cmddat    <= 5'b00000;
		cmdnorst  <= 1'b0;
		intmsk    <= 1'b0;
		simen     <= 1'b0;
		slaen     <= 1'b0;
	end
	else begin
		cmdrecv <= 1'b0;
		if(cs && wr) begin
			if(!addr) begin
				if(bsel[0]) begin
					// 0xA1 / 0xA2: keyboard reset
					if((wdat[7:0] == 8'ha1) || (wdat[7:0] == 8'ha2)) begin
						// WRITE TO THE DATA REGISTER: answer and nothing more,
						// NO reset. See the note at the head of the file.
						cmdnorst  <= 1'b1;
						curtstart <= 2'b01;
						curtrep   <= 2'b01;
						// intmsk is NOT touched: in the original the line is
						// commented out, kept as it is
						simen   <= 1'b0;
						slaen   <= 1'b0;
						cmddat  <= 5'b00000;
						cmdrecv <= 1'b1;
					end
				end
				if(bsel[2]) begin
					if(wdat[23:21] == 3'b101) begin
						// COMMAND register: here the reset really happens
						cmdnorst <= 1'b0;
						cmddat   <= wdat[20:16];
						cmdrecv  <= 1'b1;
						case(wdat[20:16])
							CMD_RESET: begin
								curtstart <= 2'b01;
								curtrep   <= 2'b01;
								simen     <= 1'b0;
								slaen     <= 1'b0;
							end
							CMD_SIMON:   simen     <= 1'b1;
							CMD_SIMOFF:  simen     <= 1'b0;
							CMD_TST400:  curtstart <= 2'b01;
							CMD_TST500:  curtstart <= 2'b10;
							CMD_TST300:  curtstart <= 2'b11;
							CMD_TRP50:   curtrep   <= 2'b00;
							CMD_TRP30:   curtrep   <= 2'b01;
							CMD_TRP20:   curtrep   <= 2'b10;
							CMD_SLANON:  slaen     <= 1'b1;
							CMD_SLANOFF: slaen     <= 1'b0;
							default: ;
						endcase
					end
				end
			end
			else begin
				if(bsel[0]) intmsk <= wdat[0];
			end
		end
	end
end

//----------------------------------------------------------------------------
// Main machine: start-up of the PS/2 keyboard, translation, mouse.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		KBSTATE  <= KS_RESET;
		E0en     <= 1'b0;
		F0en     <= 1'b0;
		KB_WRn   <= 1'b1;
		WAITCNT  <= WC_0;
		WAITSFT  <= WS_0;
		shiften  <= 1'b0;
		ctrlen   <= 1'b0;
		KB_TXDAT <= 8'h00;
		keyrecv  <= 1'b0;
		brk      <= 1'b0;
		IBF      <= 1'b0;
		lastkey  <= 8'h00;
		emurxdat <= 8'h00;
		fifowdat <= 8'h00;
		fifowr   <= 1'b0;
		MOUS_TX0 <= 8'h00;
		MOUS_TX1 <= 8'h00;
		MOUS_TX2 <= 8'h00;
		mous_clr <= 1'b0;
		emurx    <= 1'b0;
		rep      <= 1'b0;
		TBLADR   <= 8'h00;
	end
	else begin
		KB_WRn   <= 1'b1;
		keyrecv  <= 1'b0;
		emurx    <= 1'b0;
		fifowr   <= 1'b0;
		mous_clr <= 1'b0;

		if(WAITCNT != WC_0) begin
			WAITCNT <= WAITCNT - WC_1;
		end
		else if(WAITSFT != WS_0) begin
			if(SFT) WAITSFT <= WAITSFT - WS_1;
		end
		else begin
			case(KBSTATE)
				// ---- start-up of the PS/2 device ----
				KS_RESET: begin
					if(!KB_BUSY) begin
						KB_TXDAT <= 8'hff;	// Reset
						KB_WRn   <= 1'b0;
						KBSTATE  <= KS_RESET_BAT;
					end
				end

				KS_RESET_BAT: begin
					if(KB_RXED && (KB_RXDAT == 8'haa)) begin
						WAITSFT <= WS_SC;
						KBSTATE <= KS_IDRD;
					end
				end

				KS_IDRD: begin
					if(!KB_BUSY) begin
						KB_TXDAT <= 8'hf2;	// Read ID
						KB_WRn   <= 1'b0;
						KBSTATE  <= KS_IDRD_ACK;
					end
				end

				KS_IDRD_ACK: if(KB_RXED && (KB_RXDAT == 8'hfa)) KBSTATE <= KS_IDRD_LB;
				KS_IDRD_LB:  if(KB_RXED) KBSTATE <= KS_IDRD_HB;
				KS_IDRD_HB:  if(KB_RXED) begin
					WAITSFT <= WS_SC;
					KBSTATE <= KS_LEDS;
				end

				// ---- LEDs off (0xED + mask) ----
				KS_LEDS: begin
					if(!KB_BUSY) begin
						KB_TXDAT <= 8'hed;
						KB_WRn   <= 1'b0;
						KBSTATE  <= KS_LEDW;
						WAITSFT  <= WS_1;
					end
				end

				KS_LEDW: begin
					if(!KB_BUSY) begin
						WAITSFT <= WS_CC;
						KBSTATE <= KS_LEDB;
					end
				end

				KS_LEDB: begin
					if(!KB_BUSY) begin
						KB_TXDAT <= 8'h00;
						KB_WRn   <= 1'b0;
						KBSTATE  <= KS_LEDS_ACK;
					end
				end

				KS_LEDS_ACK: begin
					if(KB_RXED) begin
						if(KB_RXDAT == 8'hfa) begin
							WAITSFT <= WS_SC;
							KBSTATE <= (RPSET == 0) ? KS_IDLE : KS_SETREPS;
						end
						else if(KB_RXDAT == 8'hfe) begin	// resend
							WAITSFT <= WS_SC;
							KBSTATE <= KS_LEDS;
						end
					end
				end

				// ---- repeat rate (0xF3 + value) ----
				KS_SETREPS: begin
					if(!KB_BUSY) begin
						KB_TXDAT <= 8'hf3;
						KB_WRn   <= 1'b0;
						KBSTATE  <= KS_SETREPW;
					end
				end

				KS_SETREPW: begin
					if(!KB_BUSY) begin
						WAITSFT <= WS_CC;
						KBSTATE <= KS_SETREPB;
					end
				end

				KS_SETREPB: begin
					if(!KB_BUSY) begin
						// The repeat the machine asked for is sent. Before
						// there was a fixed value (0x27 = 500 ms, 62.5 ms)
						// and the tst*/trp* commands never reached the keyboard.
						KB_TXDAT <= ps2tmat;
						KB_WRn   <= 1'b0;
						KBSTATE  <= KS_SETREP_ACK;
					end
				end

				KS_SETREP_ACK: begin
					if(KB_RXED) begin
						WAITSFT <= WS_SC;
						KBSTATE <= (KB_RXDAT == 8'hfa) ? KS_IDLE : KS_SETREPS;
					end
				end

				// ---- regime ----
				KS_IDLE: begin
					IBF <= 1'b0;
					if(cmdrecv) begin
						case(cmddat)
							CMD_RESET:  begin KBSTATE <= KS_RESET_W1; IBF <= 1'b1; end
							CMD_RESET3: begin KBSTATE <= KS_RESET_W3; IBF <= 1'b1; end
							CMD_TST400, CMD_TST500, CMD_TST300,
							CMD_TRP50,  CMD_TRP30,  CMD_TRP20: begin
								KBSTATE <= KS_SETREPS;
								IBF     <= 1'b1;
							end
							default: ;
						endcase
					end

					if(semuen) begin
						// emulation mode: the PS/2 code goes out raw
						if(KB_RXED) begin
							emurx    <= 1'b1;
							emurxdat <= KB_RXDAT;
						end
					end
					else if(KB_RXED && !semuen) begin
						if(KB_RXDAT == 8'he0)      E0en <= 1'b1;
						else if(KB_RXDAT == 8'hf0) F0en <= 1'b1;
						else begin
							KBSTATE <= KS_RDTBL;
							TBLADR  <= KB_RXDAT;
						WAITCNT <= WC_2;	// two pulses: the table is registered
						end
					end
					else if(mous_recv) begin
						// mouse packet: header, then X, Y and buttons
						fifowdat[7:2] <= 6'b111001;
						case(mous_Xdat[9:7])
							3'b000: begin
								fifowdat[0] <= 1'b0;
								MOUS_TX0    <= {1'b0, mous_Xdat[6:0]};
							end
							3'b001, 3'b010, 3'b011: begin
								fifowdat[0] <= 1'b0;
								MOUS_TX0    <= 8'h3f;
							end
							3'b111: begin
								fifowdat[0] <= 1'b1;
								MOUS_TX0    <= {1'b0, mous_Xdat[6:0]};
							end
							3'b110, 3'b101, 3'b100: begin
								fifowdat[0] <= 1'b1;
								MOUS_TX0    <= 8'h40;
							end
							default: begin
								fifowdat[0] <= 1'b0;
								MOUS_TX0    <= 8'h00;
							end
						endcase
						case(mous_Ydat[9:7])
							3'b000: begin
								fifowdat[1] <= 1'b0;
								MOUS_TX1    <= {1'b0, mous_Ydat[6:0]};
							end
							3'b001, 3'b010, 3'b011: begin
								fifowdat[1] <= 1'b0;
								MOUS_TX1    <= 8'h3f;
							end
							3'b111: begin
								fifowdat[1] <= 1'b1;
								MOUS_TX1    <= {1'b0, mous_Ydat[6:0]};
							end
							3'b110, 3'b101, 3'b100: begin
								fifowdat[1] <= 1'b1;
								MOUS_TX1    <= 8'h40;
							end
							default: begin
								fifowdat[1] <= 1'b0;
								MOUS_TX1    <= 8'h00;
							end
						endcase
						MOUS_TX2 <= {5'b00000, mous_swdat, 1'b0};
						fifowr   <= 1'b1;
						mous_clr <= 1'b1;
						KBSTATE  <= KS_MOUS0;
						WAITCNT  <= WC_LEN1;
					end
				end

				// ---- reset sequences the machine expects in the FIFO ----
				KS_RESET_W1: begin
					fifowdat <= 8'hb0; fifowr <= 1'b1;
					KBSTATE  <= KS_RESET_W2; WAITCNT <= WC_LEN1;
				end
				KS_RESET_W2: begin
					fifowdat <= 8'h7f; fifowr <= 1'b1;
					KBSTATE  <= KS_RESET;   WAITCNT <= WC_LEN1;
				end
				KS_RESET_W3: begin
					fifowdat <= 8'hb0; fifowr <= 1'b1;
					KBSTATE  <= KS_RESET_W4; WAITCNT <= WC_LEN1;
				end
				KS_RESET_W4: begin
					fifowdat <= 8'h7f; fifowr <= 1'b1;
					KBSTATE  <= KS_RESET_W5; WAITCNT <= WC_LEN1;
				end
				KS_RESET_W5: begin
					fifowdat <= 8'he8; fifowr <= 1'b1;
					KBSTATE  <= KS_RESET_W6; WAITCNT <= WC_LEN1;
				end
				KS_RESET_W6: begin
					fifowdat <= 8'h25; fifowr <= 1'b1;
					// If the sequence came from the DATA register it goes
					// back to idle: the keyboard is NOT initialised again.
					KBSTATE  <= cmdnorst ? KS_IDLE : KS_RESET;
					WAITCNT  <= WC_LEN1;
				end

				// ---- translation of the code read from the table ----
				KS_RDTBL: begin
					if(TBLDAT == 8'h00) begin
						// key that does not exist on the FM Towns: dropped
						E0en    <= 1'b0;
						F0en    <= 1'b0;
						KBSTATE <= KS_IDLE;
						WAITCNT <= WC_1;
					end
					else begin
						if(F0en) begin
							F0en    <= 1'b0;
							brk     <= 1'b1;
							rep     <= 1'b0;
							lastkey <= 8'h00;
							case(TBLDAT)
								8'h53: shiften <= 1'b0;
								8'h52: ctrlen  <= 1'b0;
								default: ;
							endcase
						end
						else begin
						// same key as before = repeat
							rep     <= (lastkey == TBLDAT);
							brk     <= 1'b0;
							lastkey <= TBLDAT;
							case(TBLDAT)
								8'h53: shiften <= 1'b1;
								8'h52: ctrlen  <= 1'b1;
								default: ;
							endcase
						end
						KBSTATE <= KS_WDAT1;
						WAITCNT <= WC_1;
					end
				end

				KS_WDAT1: begin
					if(!rep) fifowdat <= {3'b101, brk, ctrlen, shiften, 2'b00};
					else     fifowdat <= {4'b1111,     ctrlen, shiften, 2'b00};
					brk      <= 1'b0;
					fifowr   <= 1'b1;
					KBSTATE  <= KS_WDAT2;
					WAITCNT  <= WC_LEN1;
				end

				KS_WDAT2: begin
					fifowdat <= {1'b0, TBLDAT[6:0]};
					fifowr   <= 1'b1;
					keyrecv  <= 1'b1;
					E0en     <= 1'b0;
					KBSTATE  <= KS_IDLE;
					WAITCNT  <= WC_LEN1;
				end

				// ---- the three bytes of the mouse ----
				KS_MOUS0: begin
					fifowdat <= MOUS_TX0; fifowr <= 1'b1;
					KBSTATE  <= KS_MOUS1; WAITCNT <= WC_LEN1;
				end
				KS_MOUS1: begin
					fifowdat <= MOUS_TX1; fifowr <= 1'b1;
					KBSTATE  <= KS_MOUS2; WAITCNT <= WC_LEN1;
				end
				KS_MOUS2: begin
					fifowdat <= MOUS_TX2; fifowr <= 1'b1;
					keyrecv  <= 1'b1;
					KBSTATE  <= KS_IDLE;  WAITCNT <= WC_LEN1;
				end

				default: KBSTATE <= KS_IDLE;
			endcase
		end
	end
end

// The 0xE0 prefix turns on the high bit of the address in the table.
assign TBLADRx = E0en ? {1'b1, TBLADR[6:0]} : TBLADR;

kbtbl tbl (
	.address(TBLADRx),
	.clock  (clk),
	.q      (TBLDAT)
);

datfifo #(.depth(32), .dwidth(8)) fifo (
	.datin  (fifowdat),
	.datwr  (fifowr),

	.datout (fifordat),
	.datrd  (fiford),

	.indat  (fifoex),
	.buffull(),
	.datnum (),

	.clr    (1'b0),

	.clk    (clk),
	.rstn   (rstn)
);

//----------------------------------------------------------------------------
// FIFO consumption and interrupt.
// The latch `intreq` is armed on NEW DATA (keyrecv) and drops when the machine
// FINISHES reading 0x600 -- falling edge of the access. See the note at the
// head of the file: using fifoex, which is a level, made a storm of
// interrupts with the PIC in level trigger.
//----------------------------------------------------------------------------
assign vrd = cs & rd;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		intreq <= 1'b0;
		lrd    <= 1'b0;
		fiford <= 1'b0;
	end
	else begin
		fiford <= 1'b0;
		if(keyrecv) intreq <= 1'b1;
		if(!vrd && lrd) begin
			if(!addr && bsel[0] && fifoex) fiford <= 1'b1;
			// Only a read of 0x600 clears KBINT (Tsugaru keyboard.cpp,
			// IOReadByte TOWNSIO_KEYBOARD_DATA). It was cleared by a read of
			// 0x602 (status) or 0x604 (interrupt cause) too, and the BIOS reads
			// 0x602 before 0x600 to check OBF.
			if(!addr && bsel[0]) intreq <= 1'b0;
		end
		lrd <= vrd;
	end
end

assign OBF      = fifoex;
assign kbstatus = {6'b000000, IBF, OBF};
assign kbintsrc = {7'b0000000, intb};

assign rdat = (!addr) ? {8'h00, kbstatus, 8'h00, fifordat}
                      : {24'h000000, kbintsrc};
assign doe  = cs ? rd : 1'b0;

assign intb = intreq & intmsk;
assign int  = intb;

endmodule
