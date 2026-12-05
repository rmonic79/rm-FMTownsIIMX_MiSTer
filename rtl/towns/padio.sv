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
//  Joypad and mute ports: 0x04D0-0x04D7.
//
//  From the original VHDL, same ports.
//
//  0x4D0 port A, 0x4D2 port B: six bits from the pad (active low) and bit 6,
//  which the top makes from the COM output of that port.
//  0x4D5 mute: bit 1 FM, bit 0 PCM.
//  0x4D6 outputs: bits 1:0 TRIG of port A, bits 3:2 TRIG of port B,
//  bit 4 COM of port A, bit 5 COM of port B.
//
//  Compared with Tsugaru (gameport.cpp:775-790 and 139-262; sound.cpp:84-86
//  and 202-204) and with MAME (towns_padport_r, towns_pad_mask_w). Write of
//  0x4D6 and 0x4D5, and read back of 0x4D5: they match.
//
//  ----------------------------------------------------------------------
//  THREE DEFECTS FIXED
//
//  1) BUTTONS A AND B WERE NOT MASKED BY THE TRIG OUTPUTS. The two references
//     agree: bits 4 and 5 read as zero if the matching TRIG is written as
//     zero.
//         Tsugaru (2-button pad and mouse): data&=(0xCF|(TRIG<<4));
//         MAME: read() & (0x0f | (bitswap<3>(m_towns_pad_mask, pad+4,
//               (pad*2)+1, pad*2) << 4))
//     It is also the physical behaviour of the port: TRIG and button are on
//     the same pin. For the 6-button pad Tsugaru does not apply the mask and
//     MAME does: here it is always applied. With TRIG at one -- as the BIOS
//     writes it to read the pads, and as it is after reset -- nothing changes;
//     it matters only when the software lowers a TRIG.
//
//  2) RESET VALUE OF THE TRIGs. The original started at zero. Tsugaru has
//     `unsigned char TRIG=3;` (gameport.h:92), MAME `m_towns_pad_mask = 0x7f`
//     at reset: all high. It also serves point 1: with the mask and the TRIGs
//     at zero, after reset the BIOS would have read A and B pressed -- and A
//     and B at power-up are boot combinations.
//
//  3) READ OF 0x4D4, 0x4D6 AND 0x4D7. The original gave zero. Tsugaru has an
//     empty case for 0x4D6 that falls to the final `return 0xff`, and
//     0x4D4/0x4D7 do not exist; in MAME 0x4D6 is write-only and the others
//     are not mapped (high value). Now they read 0xFF.
//  ----------------------------------------------------------------------
//
//  LEFT AS IT WAS, because the references do not agree:
//  - 0x4D1 and 0x4D3 read zero: Tsugaru 0xFF, MAME repeats port A/B.
//  - bit 7 of the ports is zero: MAME ("Tatsujin Ou expects it to read as
//    zero") and Tsugaru for the 2-button pad; Tsugaru for the 6-button pad
//    one.
//  - COM starts at zero after reset: Tsugaru COM=false, MAME high.
//
//  NOTE ON THE NAMES: `fmmute` and `pcmmute` at ONE mean sound ON. In Tsugaru
//  FM sound comes out only if (muteFlag & 2) and PCM only if (muteFlag & 1)
//  (sound.cpp:375 and 394), and at reset they are zero. In the top they gate
//  FM and PCM in the mixer (opn_gL/R and pcm_gL/R, together with snd_audon).
//============================================================================

module padio
(
	input             cs,
	input             addr,
	input       [3:0] bsel,
	input             rd,
	input             wr,
	output     [31:0] rdat,
	input      [31:0] wdat,
	output            doe,

	input       [6:0] padain,
	input       [6:0] padbin,
	output reg        triga1,
	output reg        triga2,
	output reg        trigb1,
	output reg        trigb2,
	output reg        coma,
	output reg        comb,
	output            fmmute,
	output            pcmmute,

	input             clk,
	input             rstn
);

reg [6:0] spadain;
reg [6:0] spadbin;
reg       fmmuteb;
reg       pcmmuteb;

always @(posedge clk) begin
	spadain <= padain;
	spadbin <= padbin;
end

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		triga1   <= 1'b1;
		triga2   <= 1'b1;
		trigb1   <= 1'b1;
		trigb2   <= 1'b1;
		coma     <= 1'b0;
		comb     <= 1'b0;
		fmmuteb  <= 1'b0;
		pcmmuteb <= 1'b0;
	end
	else if(cs && wr && addr) begin
		if(bsel[1]) begin					// 0x4D5
			pcmmuteb <= wdat[8];
			fmmuteb  <= wdat[9];
		end
		if(bsel[2]) begin					// 0x4D6
			triga1 <= wdat[16];
			triga2 <= wdat[17];
			trigb1 <= wdat[18];
			trigb2 <= wdat[19];
			coma   <= wdat[20];
			comb   <= wdat[21];
		end
	end
end

// buttons A (bit 4) and B (bit 5) masked by the TRIG of the same port
wire [7:0] port_a = {1'b0, spadain[6], spadain[5] & triga2, spadain[4] & triga1, spadain[3:0]};
wire [7:0] port_b = {1'b0, spadbin[6], spadbin[5] & trigb2, spadbin[4] & trigb1, spadbin[3:0]};

assign rdat = !addr ? {8'h00, port_b, 8'h00, port_a}
                    : {8'hFF, 8'hFF, 6'b000000, fmmuteb, pcmmuteb, 8'hFF};
assign doe  = cs & rd;

assign fmmute  = fmmuteb;
assign pcmmute = pcmmuteb;

endmodule
