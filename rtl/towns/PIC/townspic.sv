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

    Author: Umberto Parisi (rmonic79)
    Version: 1.0
    Date: 2026

*/

//============================================================================
// townspic -- the two i8259A of the FM Towns, primary (0x00/0x02) and
// secondary (0x10/0x12), as ONE device.
//
// Transcription of TownsPIC of Tsugaru, src/towns/pic/
// pic.cpp and pic.h. Tsugaru models the pair as one device because the choice
// of which chip fires is made looking at both (ProcessIRQ, pic.h:188-229);
// the same is done here, so the vector given to the CPU and the ISR bit that
// is set come from the SAME choice, in the SAME cycle.
//
// Replaces the two 8259 of the original (PICM/PICS). Their design kept a single
// "in service" slot (iISR) instead of the ISR bit vector: after a nested
// interrupt the slot no longer named the outer request, a non-specific EOI
// cleared the wrong bit, and a level request still high could be served again
// while its own handler was running. Whether that happened depended on when
// the timer tick fell with respect to a disk interrupt.
//
// What is taken from the reference, point by point:
//   IRR       owned by the devices: it is the level of the request line
//             (SetInterruptRequestBit, pic.cpp:151-170). The trigger mode bit
//             is stored but changes nothing, as there ([2] pp.61: the Towns
//             is fixed to level trigger, pic.cpp:134-138).
//   ICW/OCW   WriteReg0 / WriteReg1 (pic.cpp:39-132): ICW1 restarts the
//             sequence and three more bytes follow (ICW2, ICW3, ICW4); OCW1
//             is the IMR; OCW2 is the EOI / rotation command; OCW3 is kept
//             for the read select.
//   EOI       non-specific clears the highest priority bit in service
//             (GetHighestPriorityINTInService, 139-150, which gives 0 when
//             none is in service), specific clears bit L.
//   INTToGo   highest priority request with IRR on, ISR off, IMR off
//             (176-188), starting from highestPriorityInt.
//   choice    ProcessIRQ (pic.h:188-229): with bit 7 of the primary IMR clear
//             both chips are looked at, the secondary first only when the
//             primary's highestPriorityInt is 7; the other chip is tried only
//             if the first has nothing to go AND nothing in service. With bit
//             7 set only the primary. SFNM holds the request back while a
//             higher priority one is in service (HigherPriorityINTIsInService,
//             189-205).
//   fire      FireIRQ (206-221): ISR bit on, vector = (ICW2 & F8) | number.
//   reads     IOReadByte (292-321): port 0 gives IRR or ISR as selected by
//             OCW3 (bit 7 of the primary tells whether the secondary has
//             any), 0xFF otherwise; port 2 gives the IMR.
//
// Where hardware differs from the emulator:
//   - Tsugaru fires the interrupt and enters the handler in one step. Here INT
//     goes to the CPU and the CPU answers with interrupt_done (INTA), sampling
//     the vector in that same cycle. The
//     ISR bit is set on that INTA, from the choice of that cycle.
//   - If the request went away between INT and INTA there is nothing to give:
//     a real 8259 answers with IR7 of the primary and sets nothing, and so
//     does this.
//   - Automatic EOI: Tsugaru stops with "Still trying to figure out what to do
//     with PIC AEOI mode" (pic.cpp:211-214). Here, as an 8259 does, the bit is
//     not set, and with rotate-on-AEOI the priority moves past it.
//============================================================================

module townspic
(
	input             cs_m,     // primary,   io 0x00/0x02
	input             cs_s,     // secondary, io 0x10/0x12
	input             addr,     // io address bit 1: 0 = port 0, 1 = port 2
	input       [7:0] din,
	input             rd,
	input             wr,
	output      [7:0] dout_m,
	output            doe_m,
	output      [7:0] dout_s,
	output            doe_s,

	input      [15:0] ir,       // request lines, IRQ0..IRQ15

	output            int_o,
	output      [7:0] ivect,
	input             inta,

	input             clk,
	input             rstn
);

//----------------------------------------------------------------------------
// State, index 0 = primary, 1 = secondary (TownsPIC::State::i8259A[2])
//----------------------------------------------------------------------------
reg [7:0] IRR [2];
reg [7:0] ISR [2];
reg [7:0] IMR [2];                  // OCW[0]
reg [7:0] ICW1[2], ICW2[2], ICW3[2], ICW4[2];
reg [7:0] OCW3[2];
reg [2:0] hpi [2];                  // highestPriorityInt
reg [1:0] init_stage[2];
reg       autorot[2];               // autoRotateOnAEOI

always @(posedge clk) begin
	IRR[0] <= ir[7:0];
	IRR[1] <= ir[15:8];
end

//----------------------------------------------------------------------------
// INTToGo (pic.cpp:176-188): 4'd8 when nothing can go
//----------------------------------------------------------------------------
function automatic [3:0] int_to_go(input [7:0] irr, input [7:0] isr,
                                   input [7:0] imr, input [2:0] hp);
	reg [2:0] n;
	int_to_go = 4'd8;
	for(int pri=7; pri>=0; pri--) begin
		n = hp + pri[2:0];
		if(irr[n] && !isr[n] && !imr[n]) int_to_go = {1'b0, n};
	end
endfunction

// GetHighestPriorityINTInService (pic.cpp:139-150): 0 when none
function automatic [2:0] hi_in_service(input [7:0] isr, input [2:0] hp);
	reg [2:0] n;
	hi_in_service = 3'd0;
	for(int pri=7; pri>=0; pri--) begin
		n = hp + pri[2:0];
		if(isr[n]) hi_in_service = n;
	end
endfunction

// HigherPriorityINTIsInService (pic.cpp:189-205)
function automatic higher_in_service(input [7:0] isr, input [2:0] hp,
                                     input [2:0] num);
	reg [2:0] n;
	reg       stop;
	higher_in_service = 1'b0;
	stop = 1'b0;
	for(int pri=0; pri<7; pri++) begin
		n = hp + pri[2:0];
		if(n == num) stop = 1'b1;
		if(!stop && isr[n]) higher_in_service = 1'b1;
	end
endfunction

//----------------------------------------------------------------------------
// ProcessIRQ (pic.h:188-229): which chip, which request
//----------------------------------------------------------------------------
wire [3:0] go0 = int_to_go(IRR[0], ISR[0], IMR[0], hpi[0]);
wire [3:0] go1 = int_to_go(IRR[1], ISR[1], IMR[1], hpi[1]);

reg       chip;
reg [3:0] go;
always @(*) begin
	if(!IMR[0][7]) begin
		// both chips; the secondary first only if the primary's
		// highestPriorityInt is 7
		chip = (hpi[0] == 3'd7);
		go   = chip ? go1 : go0;
		if(go[3] && ((chip ? ISR[1] : ISR[0]) == 8'h00)) begin
			chip = ~chip;
			go   = chip ? go1 : go0;
		end
	end
	else begin
		chip = 1'b0;
		go   = go0;
	end
end

wire sfnm_hold = (chip ? ICW4[1][4] : ICW4[0][4]) &&
                 higher_in_service(chip ? ISR[1] : ISR[0],
                                   chip ? hpi[1] : hpi[0], go[2:0]);

wire fire = !go[3] && !sfnm_hold;

assign int_o = fire;
// FireIRQ (pic.cpp:218): (ICW2 & F8) | number. Nothing to fire: IR7 of the
// primary, as a real 8259 does for a request that went away.
assign ivect = fire ? {(chip ? ICW2[1][7:3] : ICW2[0][7:3]), go[2:0]}
                    : {ICW2[0][7:3], 3'd7};

//----------------------------------------------------------------------------
// Register writes, taken on the falling edge of CS&WR with address and data
// already latched (same capture as the original 8259 it replaces)
//----------------------------------------------------------------------------
wire cwr_m = cs_m & wr;
wire cwr_s = cs_s & wr;
reg  cwr_m_d, cwr_s_d;
reg  laddr;
reg  [7:0] ldin;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		cwr_m_d <= 1'b0;
		cwr_s_d <= 1'b0;
		laddr   <= 1'b0;
		ldin    <= 8'h00;
	end
	else begin
		cwr_m_d <= cwr_m;
		cwr_s_d <= cwr_s;
		if(cwr_m | cwr_s) begin laddr <= addr; ldin <= din; end
	end
end

wire [1:0] wstb = {cwr_s_d & ~cwr_s, cwr_m_d & ~cwr_m};

integer c;
reg [7:0] isr_clr;
reg [7:0] isr_set;
reg [2:0] n;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		for(c=0;c<2;c=c+1) begin
			ISR[c]  <= 8'h00;
			IMR[c]  <= 8'h00;
			ICW1[c] <= 8'h00;
			ICW2[c] <= 8'h00;
			ICW3[c] <= 8'h00;
			ICW4[c] <= 8'h00;
			OCW3[c] <= 8'h00;
			hpi[c]  <= 3'd0;
			init_stage[c] <= 2'd0;
			autorot[c]    <= 1'b0;
		end
	end
	else begin
		for(c=0;c<2;c=c+1) begin
			isr_clr = 8'h00;
			isr_set = 8'h00;

			if(wstb[c]) begin
				if(!laddr) begin
					// WriteReg0 (pic.cpp:39-106)
					if(ldin[4]) begin
						ICW1[c]       <= ldin;
						init_stage[c] <= 2'd1;
					end
					else if(ldin[4:3] == 2'b00) begin
						// OCW2
						case(ldin[7:5])
						3'd1: begin	// non-specific EOI
							n = hi_in_service(ISR[c], hpi[c]);
							isr_clr[n] = 1'b1;
						end
						3'd3: isr_clr[ldin[2:0]] = 1'b1;	// specific EOI
						3'd5: begin	// rotate on non-specific EOI
							n = hi_in_service(ISR[c], hpi[c]);
							isr_clr[n] = 1'b1;
							hpi[c] <= n + 3'd1;
						end
						3'd4: autorot[c] <= 1'b1;	// rotate in AEOI (set)
						3'd0: autorot[c] <= 1'b0;	// rotate in AEOI (clear)
						3'd7: begin	// rotate on specific EOI
							isr_clr[ldin[2:0]] = 1'b1;
							hpi[c] <= ldin[2:0] + 3'd1;
						end
						3'd6: hpi[c] <= ldin[2:0] + 3'd1;	// set priority
						default: ;	// 2: NOP
						endcase
					end
					else if(ldin[4:3] == 2'b01) begin
						OCW3[c] <= ldin;	// OCW3
					end
				end
				else begin
					// WriteReg1 (pic.cpp:107-132)
					if(init_stage[c] == 2'd0) IMR[c] <= ldin;	// OCW1
					else begin
						case(init_stage[c])
						2'd1: ICW2[c] <= ldin;
						2'd2: ICW3[c] <= ldin;
						default: ICW4[c] <= ldin;
						endcase
						init_stage[c] <= init_stage[c] + 2'd1;	// 3 -> 0
					end
				end
			end

			// FireIRQ (pic.cpp:206-221), on the CPU's acknowledge
			if(inta && fire && chip == c[0]) begin
				if(!ICW4[c][1]) isr_set[go[2:0]] = 1'b1;
				else if(autorot[c]) hpi[c] <= go[2:0] + 3'd1;
			end

			// The acknowledged request has its ISR bit off (INTToGo), so a set
			// and a clear never meet on a bit that is in service; if an EOI with
			// nothing in service meets an acknowledge, the acknowledge comes
			// after it, as in the reference (the write is an instruction, the
			// interrupt is taken at the end of one).
			ISR[c] <= (ISR[c] & ~isr_clr) | isr_set;
		end
	end
end

//----------------------------------------------------------------------------
// Reads, IOReadByte (pic.cpp:292-321)
//----------------------------------------------------------------------------
assign dout_m = addr                   ? IMR[0] :
                (OCW3[0][1:0] == 2'd2) ? (IRR[0] | {(IRR[1] != 8'h00), 7'd0}) :
                (OCW3[0][1:0] == 2'd3) ? (ISR[0] | {(ISR[1] != 8'h00), 7'd0}) :
                                         8'hFF;
assign dout_s = addr                   ? IMR[1] :
                (OCW3[1][1:0] == 2'd2) ? IRR[1] :
                (OCW3[1][1:0] == 2'd3) ? ISR[1] :
                                         8'hFF;
assign doe_m  = cs_m & rd;
assign doe_s  = cs_s & rd;

endmodule
