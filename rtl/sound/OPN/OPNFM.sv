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
// OPNFM -- one FM block of three channels with four operators each, and
// envcont, the ADSR envelope machine.
//
// From the original VHDL. The ports of OPNFM are identical name by name and
// in the same order; `CPU_RDAT` and `CPU_RWAIT` are outputs OPN2.sv leaves
// unconnected, and it writes so explicitly (`.CPU_RDAT()`, `.CPU_RWAIT()`),
// so that the lint of the whole hierarchy does not take them for a forgotten
// pin.
//
// The two modules are in the same file because the state of `envcont`, an
// enumerated type in the original, is a three-bit vector passed between them.
//
// How it works: at every `fmsft` pulse it walks twelve steps -- three channels
// by four operators -- and for each one reads the registers back from the
// internal RAM, computes the phase, the sine, the envelope and the level, and
// accumulates. At the thirteenth step it mixes the three channels with the
// L/R enables.
//============================================================================

//----------------------------------------------------------------------------
// envcont -- the next state and the next level of the envelope
//----------------------------------------------------------------------------
module envcont #(
	parameter totalwidth = 48
)(
	input                    KEY,
	input              [4:0] AR,
	input              [4:0] DR,
	input              [3:0] SL,
	input              [3:0] RR,
	input              [4:0] SR,
	input              [4:0] RKS,

	input              [2:0] CURSTATE,
	output reg         [2:0] NXTSTATE,

	input  [totalwidth-1:0]  CURLEVEL,
	output reg [totalwidth-1:0] NXTLEVEL,

	// gain for the output multiplier, 0xFFFF = full level, worked out during
	// GAINPH from the level and the state already stored; right from the
	// second clock of GAINPH.
	output            [15:0] EGGAIN,

	// The constant tables are synchronous ROMs (M10K), read at every clock.
	// The sequencer of OPNFM moves only on sft, so each of its states lasts
	// one sft period (6 or 7 clocks), and the inputs of a step do not change
	// inside IS_CALCENV, the state that takes NXTLEVEL and NXTSTATE at its
	// end: from its second clock they are what the combinational tables gave.
	// KEY is the exception, it comes straight from the CPU's key register and
	// can change in any clock: nothing that depends on it goes through a ROM
	// address (see the step ROMs).
	//   GAINPH    high during IS_CALCTL, the state after IS_CALCENV; CURSTATE
	//             is then the state just stored
	//   GAINLEVEL the level stored at the end of IS_CALCENV
	input                    clk,
	input                    GAINPH,
	input  [totalwidth-1:0]  GAINLEVEL
);

// THE ENVELOPE WORKS IN DECIBELS, AS THE CHIP DOES, AND TAKES ITS TIMES FROM
// THE REFERENCE, RATE BY RATE.
// It used to keep a LINEAR amplitude and take a fixed amount off it at every
// step, so a decay was a straight line in amplitude, while on the chip -- and
// in the reference -- it is a straight line in decibels; half way through a
// decay the two were tens of dB apart. The level now means two things, told
// apart by the state:
//   ES_ATK          linear amplitude, 2^48 = full
//   ES_DEC/SUS/REL  ATTENUATION: 0 = full, 2^48 = 16 octaves = 96,33 dB;
//                   bits [47:44] are whole octaves, [43:36] the fraction
//   ES_OFF          silence
// At the top of the attack the level becomes attenuation 0. A key pressed again
// during the release resumes the attack from the level it had, as the reference
// does ("from the last output level"), where it used to drop to silence; a key
// released during the attack turns its linear level into attenuation first.
// 48 bits instead of 28 so that the step keeps its precision at the slowest
// rates too.

localparam [2:0] ES_OFF = 3'd0, ES_ATK = 3'd1, ES_DEC = 3'd2,
                 ES_SUS = 3'd3, ES_REL = 3'd4;

// The rate of the phase the envelope is going to be in. A released key uses RR
// whatever state it was in: the first release step used to take AR, DR or SR.
// Both are worked out, the rate for a pressed key and the rate for a released
// one, and KEY picks the step after the ROMs (see below).
wire [4:0] RSEL_on  = (CURSTATE == ES_ATK) ? AR :
                      (CURSTATE == ES_DEC) ? DR :
                      (CURSTATE == ES_SUS) ? SR : {RR, 1'b1};
wire [4:0] RSEL_off = {RR, 1'b1};

// effective rate = 2*RSEL + RKS, saturated at 63
function automatic [5:0] eff_rate(input [4:0] rsel, input [4:0] rks);
	reg [6:0] t;
	begin
		t        = {1'b0, rsel, 1'b0} + {2'b00, rks};
		eff_rate = t[6] ? 6'b111111 : t[5:0];
	end
endfunction
wire [5:0] RATE_on  = eff_rate(RSEL_on,  RKS);
wire [5:0] RATE_off = eff_rate(RSEL_off, RKS);


// DECAY / SUSTAIN / RELEASE STEP, one per rate, from the reference table
// sustainDecayReleaseTime0to96dB (ym2612wave.cpp:224), for a step every FM
// sample at 11 MHz / 198 = 55.555,6 Hz. Worst deviation from the table over all
// 64 rates: 0.17391% (0.89 samples). The old step was
// 8, 9, 11, 13 shifted by the rate: a geometric run where the chip's is 4:5:6:7,
// and three times too small.

// ATTACK STEP, one per rate, from the reference table attackTime0to96dB
// (ym2612wave.cpp:152), with the four segments below (8x, 4x, 2x, 1x) that
// slow the attack as the level climbs. Worst deviation over all 64 rates:
// 2.85714% (0.44 samples; at the fastest rates the whole attack
// is fifteen samples long, so one sample is the resolution of any sampled
// envelope). The attack used to share the decay's step, and came out about
// fourteen times too slow.
// THE STEP TABLES IN SYNCHRONOUS ROMs (M10K). step_on_q, 128 x 48: DELTA at
// 0..63, DELTA_ATK at 64..127, the step for a pressed key (the attack step in
// the attack). step_off_q, 64 x 48: DELTA again, the step for a released key
// (RR). KEY chooses between the two words in the clock it is used, as it did
// with the combinational tables: had it been part of the address, a key
// pressed or released in the last clock of IS_CALCENV would have taken the
// step of the other phase. The addresses depend only on the state and the
// rates, which do not change inside IS_CALCENV. The tables used to be two
// 64-entry case statements in logic.
wire       use_atk = (CURSTATE == ES_ATK);
(* romstyle = "M10K" *) reg [totalwidth-1:0] step_on_q;
always @(posedge clk) begin
	case({use_atk, RATE_on})
	7'd0: step_on_q <= 48'd22280139;
	7'd1: step_on_q <= 48'd27850173;
	7'd2: step_on_q <= 48'd33420210;
	7'd3: step_on_q <= 48'd38990246;
	7'd4: step_on_q <= 48'd44560278;
	7'd5: step_on_q <= 48'd55700345;
	7'd6: step_on_q <= 48'd66840414;
	7'd7: step_on_q <= 48'd77980491;
	7'd8: step_on_q <= 48'd89120549;
	7'd9: step_on_q <= 48'd111400687;
	7'd10: step_on_q <= 48'd133680853;
	7'd11: step_on_q <= 48'd155960998;
	7'd12: step_on_q <= 48'd178241101;
	7'd13: step_on_q <= 48'd222801378;
	7'd14: step_on_q <= 48'd267361705;
	7'd15: step_on_q <= 48'd311922095;
	7'd16: step_on_q <= 48'd356482206;
	7'd17: step_on_q <= 48'd445602759;
	7'd18: step_on_q <= 48'd534723689;
	7'd19: step_on_q <= 48'd623844194;
	7'd20: step_on_q <= 48'd712964416;
	7'd21: step_on_q <= 48'd891205521;
	7'd22: step_on_q <= 48'd1069447381;
	7'd23: step_on_q <= 48'd1247689937;
	7'd24: step_on_q <= 48'd1425928836;
	7'd25: step_on_q <= 48'd1782411045;
	7'd26: step_on_q <= 48'd2138899295;
	7'd27: step_on_q <= 48'd2495386035;
	7'd28: step_on_q <= 48'd2851857675;
	7'd29: step_on_q <= 48'd3564822094;
	7'd30: step_on_q <= 48'd4277798594;
	7'd31: step_on_q <= 48'd4990772074;
	7'd32: step_on_q <= 48'd5703715353;
	7'd33: step_on_q <= 48'd7129644192;
	7'd34: step_on_q <= 48'd8555669678;
	7'd35: step_on_q <= 48'd9981642813;
	7'd36: step_on_q <= 48'd11407559575;
	7'd37: step_on_q <= 48'd14259691089;
	7'd38: step_on_q <= 48'd17111339359;
	7'd39: step_on_q <= 48'd19963680287;
	7'd40: step_on_q <= 48'd22815119150;
	7'd41: step_on_q <= 48'd28520187632;
	7'd42: step_on_q <= 48'd34222678721;
	7'd43: step_on_q <= 48'd39927360577;
	7'd44: step_on_q <= 48'd45632300213;
	7'd45: step_on_q <= 48'd57040375267;
	7'd46: step_on_q <= 48'd68454636913;
	7'd47: step_on_q <= 48'd79867352400;
	7'd48: step_on_q <= 48'd91272849219;
	7'd49: step_on_q <= 48'd114106531499;
	7'd50: step_on_q <= 48'd136909273830;
	7'd51: step_on_q <= 48'd159734704804;
	7'd52: step_on_q <= 48'd182545698441;
	7'd53: step_on_q <= 48'd228264648232;
	7'd54: step_on_q <= 48'd273818547663;
	7'd55: step_on_q <= 48'd319570507526;
	7'd56: step_on_q <= 48'd365091396885;
	7'd57: step_on_q <= 48'd456529296468;
	7'd58: step_on_q <= 48'd547637095330;
	7'd59: step_on_q <= 48'd639141015056;
	7'd60: step_on_q <= 48'd730711146013;
	7'd61: step_on_q <= 48'd914712684593;
	7'd62: step_on_q <= 48'd1097655221512;
	7'd63: step_on_q <= 48'd1281526400751;
	7'd64: step_on_q <= 48'd98586248;
	7'd65: step_on_q <= 48'd123232766;
	7'd66: step_on_q <= 48'd147879243;
	7'd67: step_on_q <= 48'd172525693;
	7'd68: step_on_q <= 48'd197172082;
	7'd69: step_on_q <= 48'd246464886;
	7'd70: step_on_q <= 48'd295757708;
	7'd71: step_on_q <= 48'd345050538;
	7'd72: step_on_q <= 48'd394343058;
	7'd73: step_on_q <= 48'd492927615;
	7'd74: step_on_q <= 48'd591515416;
	7'd75: step_on_q <= 48'd690096002;
	7'd76: step_on_q <= 48'd788683906;
	7'd77: step_on_q <= 48'd985853502;
	7'd78: step_on_q <= 48'd1183025859;
	7'd79: step_on_q <= 48'd1380171700;
	7'd80: step_on_q <= 48'd1577367812;
	7'd81: step_on_q <= 48'd1971665570;
	7'd82: step_on_q <= 48'd2366051719;
	7'd83: step_on_q <= 48'd2760316330;
	7'd84: step_on_q <= 48'd3154700267;
	7'd85: step_on_q <= 48'd3943165414;
	7'd86: step_on_q <= 48'd4731944333;
	7'd87: step_on_q <= 48'd5520632659;
	7'd88: step_on_q <= 48'd6309117691;
	7'd89: step_on_q <= 48'd7886220350;
	7'd90: step_on_q <= 48'd9463888667;
	7'd91: step_on_q <= 48'd11041698443;
	7'd92: step_on_q <= 48'd12617669747;
	7'd93: step_on_q <= 48'd15771556940;
	7'd94: step_on_q <= 48'd18926504620;
	7'd95: step_on_q <= 48'd22085129596;
	7'd96: step_on_q <= 48'd25226292948;
	7'd97: step_on_q <= 48'd31541346561;
	7'd98: step_on_q <= 48'd37827573809;
	7'd99: step_on_q <= 48'd44146012659;
	7'd100: step_on_q <= 48'd50461630820;
	7'd101: step_on_q <= 48'd63096834054;
	7'd102: step_on_q <= 48'd75665316321;
	7'd103: step_on_q <= 48'd88236669815;
	7'd104: step_on_q <= 48'd100814819739;
	7'd105: step_on_q <= 48'd126108860533;
	7'd106: step_on_q <= 48'd151168086310;
	7'd107: step_on_q <= 48'd176473339630;
	7'd108: step_on_q <= 48'd201629639477;
	7'd109: step_on_q <= 48'd251092753534;
	7'd110: step_on_q <= 48'd301365071425;
	7'd111: step_on_q <= 48'd353168101268;
	7'd112: step_on_q <= 48'd403259278955;
	7'd113: step_on_q <= 48'd501737926400;
	7'd114: step_on_q <= 48'd601442257929;
	7'd115: step_on_q <= 48'd705451069451;
	7'd116: step_on_q <= 48'd797379537423;
	7'd117: step_on_q <= 48'd1005267773966;
	7'd118: step_on_q <= 48'd1202884515858;
	7'd119: step_on_q <= 48'd1400373018461;
	7'd120: step_on_q <= 48'd1581320093881;
	7'd121: step_on_q <= 48'd1996276430573;
	7'd122: step_on_q <= 48'd2345624805923;
	7'd123: step_on_q <= 48'd2706490160680;
	7'd124: step_on_q <= 48'd3162640187761;
	7'd125: step_on_q <= 48'd3909374676536;
	7'd126: step_on_q <= 48'd4853016839838;
	7'd127: step_on_q <= 48'd5212499568715;
	endcase
end

(* romstyle = "M10K" *) reg [totalwidth-1:0] step_off_q;
always @(posedge clk) begin
	case(RATE_off)
	6'd0: step_off_q <= 48'd22280139;
	6'd1: step_off_q <= 48'd27850173;
	6'd2: step_off_q <= 48'd33420210;
	6'd3: step_off_q <= 48'd38990246;
	6'd4: step_off_q <= 48'd44560278;
	6'd5: step_off_q <= 48'd55700345;
	6'd6: step_off_q <= 48'd66840414;
	6'd7: step_off_q <= 48'd77980491;
	6'd8: step_off_q <= 48'd89120549;
	6'd9: step_off_q <= 48'd111400687;
	6'd10: step_off_q <= 48'd133680853;
	6'd11: step_off_q <= 48'd155960998;
	6'd12: step_off_q <= 48'd178241101;
	6'd13: step_off_q <= 48'd222801378;
	6'd14: step_off_q <= 48'd267361705;
	6'd15: step_off_q <= 48'd311922095;
	6'd16: step_off_q <= 48'd356482206;
	6'd17: step_off_q <= 48'd445602759;
	6'd18: step_off_q <= 48'd534723689;
	6'd19: step_off_q <= 48'd623844194;
	6'd20: step_off_q <= 48'd712964416;
	6'd21: step_off_q <= 48'd891205521;
	6'd22: step_off_q <= 48'd1069447381;
	6'd23: step_off_q <= 48'd1247689937;
	6'd24: step_off_q <= 48'd1425928836;
	6'd25: step_off_q <= 48'd1782411045;
	6'd26: step_off_q <= 48'd2138899295;
	6'd27: step_off_q <= 48'd2495386035;
	6'd28: step_off_q <= 48'd2851857675;
	6'd29: step_off_q <= 48'd3564822094;
	6'd30: step_off_q <= 48'd4277798594;
	6'd31: step_off_q <= 48'd4990772074;
	6'd32: step_off_q <= 48'd5703715353;
	6'd33: step_off_q <= 48'd7129644192;
	6'd34: step_off_q <= 48'd8555669678;
	6'd35: step_off_q <= 48'd9981642813;
	6'd36: step_off_q <= 48'd11407559575;
	6'd37: step_off_q <= 48'd14259691089;
	6'd38: step_off_q <= 48'd17111339359;
	6'd39: step_off_q <= 48'd19963680287;
	6'd40: step_off_q <= 48'd22815119150;
	6'd41: step_off_q <= 48'd28520187632;
	6'd42: step_off_q <= 48'd34222678721;
	6'd43: step_off_q <= 48'd39927360577;
	6'd44: step_off_q <= 48'd45632300213;
	6'd45: step_off_q <= 48'd57040375267;
	6'd46: step_off_q <= 48'd68454636913;
	6'd47: step_off_q <= 48'd79867352400;
	6'd48: step_off_q <= 48'd91272849219;
	6'd49: step_off_q <= 48'd114106531499;
	6'd50: step_off_q <= 48'd136909273830;
	6'd51: step_off_q <= 48'd159734704804;
	6'd52: step_off_q <= 48'd182545698441;
	6'd53: step_off_q <= 48'd228264648232;
	6'd54: step_off_q <= 48'd273818547663;
	6'd55: step_off_q <= 48'd319570507526;
	6'd56: step_off_q <= 48'd365091396885;
	6'd57: step_off_q <= 48'd456529296468;
	6'd58: step_off_q <= 48'd547637095330;
	6'd59: step_off_q <= 48'd639141015056;
	6'd60: step_off_q <= 48'd730711146013;
	6'd61: step_off_q <= 48'd914712684593;
	6'd62: step_off_q <= 48'd1097655221512;
	6'd63: step_off_q <= 48'd1281526400751;
	endcase
end

wire [totalwidth-1:0] step_q = KEY ? step_on_q : step_off_q;

// Sustain level as attenuation: 3 dB per step of SL, and SL = 15 is 93 dB,
// silence. It used to go through the TL table at SL*4, which gives 45 dB for
// SL = 15: a note meant to die out stayed audible for good.
reg [totalwidth-1:0] SLATT;
always @* begin
	case(SL)
	4'd0: SLATT = 48'd0;
	4'd1: SLATT = 48'd8765996560715;
	4'd2: SLATT = 48'd17531993121429;
	4'd3: SLATT = 48'd26297989682144;
	4'd4: SLATT = 48'd35063986242859;
	4'd5: SLATT = 48'd43829982803573;
	4'd6: SLATT = 48'd52595979364288;
	4'd7: SLATT = 48'd61361975925002;
	4'd8: SLATT = 48'd70127972485717;
	4'd9: SLATT = 48'd78893969046432;
	4'd10: SLATT = 48'd87659965607146;
	4'd11: SLATT = 48'd96425962167861;
	4'd12: SLATT = 48'd105191958728576;
	4'd13: SLATT = 48'd113957955289290;
	4'd14: SLATT = 48'd122723951850005;
	4'd15: SLATT = 48'd271745893382154;
	endcase
end

// Attenuation to gain: 2^-(octaves). Mantissa from a 256-entry table of one
// octave, 17 bits so that whole octaves are exact powers of two, then a shift by
// the whole octaves. Within one LSB everywhere; the table's step is
// 0.0235 dB, four times finer than the chip's 10-bit envelope (0,094 dB).
// The mantissa table is a synchronous ROM (M10K, 256 x 17) read with the
// CURRENT level until the level is stored (for a key pressed again during the
// release, which resumes the attack from that level), and with the STORED
// level during GAINPH, for the gain. The whole-octave shift and the saturation
// stay in logic on the ROM word.
wire  [7:0] att_idx = GAINPH ? GAINLEVEL[43:36] : CURLEVEL[43:36];
(* romstyle = "M10K" *) reg [16:0] m_q;
always @(posedge clk) begin
	case(att_idx)
	8'd0: m_q <= 17'd65536;
	8'd1: m_q <= 17'd65359;
	8'd2: m_q <= 17'd65182;
	8'd3: m_q <= 17'd65006;
	8'd4: m_q <= 17'd64830;
	8'd5: m_q <= 17'd64655;
	8'd6: m_q <= 17'd64480;
	8'd7: m_q <= 17'd64306;
	8'd8: m_q <= 17'd64132;
	8'd9: m_q <= 17'd63958;
	8'd10: m_q <= 17'd63785;
	8'd11: m_q <= 17'd63613;
	8'd12: m_q <= 17'd63441;
	8'd13: m_q <= 17'd63269;
	8'd14: m_q <= 17'd63098;
	8'd15: m_q <= 17'd62928;
	8'd16: m_q <= 17'd62757;
	8'd17: m_q <= 17'd62588;
	8'd18: m_q <= 17'd62419;
	8'd19: m_q <= 17'd62250;
	8'd20: m_q <= 17'd62081;
	8'd21: m_q <= 17'd61914;
	8'd22: m_q <= 17'd61746;
	8'd23: m_q <= 17'd61579;
	8'd24: m_q <= 17'd61413;
	8'd25: m_q <= 17'd61247;
	8'd26: m_q <= 17'd61081;
	8'd27: m_q <= 17'd60916;
	8'd28: m_q <= 17'd60751;
	8'd29: m_q <= 17'd60587;
	8'd30: m_q <= 17'd60423;
	8'd31: m_q <= 17'd60260;
	8'd32: m_q <= 17'd60097;
	8'd33: m_q <= 17'd59934;
	8'd34: m_q <= 17'd59772;
	8'd35: m_q <= 17'd59611;
	8'd36: m_q <= 17'd59449;
	8'd37: m_q <= 17'd59289;
	8'd38: m_q <= 17'd59128;
	8'd39: m_q <= 17'd58968;
	8'd40: m_q <= 17'd58809;
	8'd41: m_q <= 17'd58650;
	8'd42: m_q <= 17'd58491;
	8'd43: m_q <= 17'd58333;
	8'd44: m_q <= 17'd58176;
	8'd45: m_q <= 17'd58018;
	8'd46: m_q <= 17'd57861;
	8'd47: m_q <= 17'd57705;
	8'd48: m_q <= 17'd57549;
	8'd49: m_q <= 17'd57393;
	8'd50: m_q <= 17'd57238;
	8'd51: m_q <= 17'd57083;
	8'd52: m_q <= 17'd56929;
	8'd53: m_q <= 17'd56775;
	8'd54: m_q <= 17'd56622;
	8'd55: m_q <= 17'd56468;
	8'd56: m_q <= 17'd56316;
	8'd57: m_q <= 17'd56163;
	8'd58: m_q <= 17'd56012;
	8'd59: m_q <= 17'd55860;
	8'd60: m_q <= 17'd55709;
	8'd61: m_q <= 17'd55558;
	8'd62: m_q <= 17'd55408;
	8'd63: m_q <= 17'd55258;
	8'd64: m_q <= 17'd55109;
	8'd65: m_q <= 17'd54960;
	8'd66: m_q <= 17'd54811;
	8'd67: m_q <= 17'd54663;
	8'd68: m_q <= 17'd54515;
	8'd69: m_q <= 17'd54368;
	8'd70: m_q <= 17'd54221;
	8'd71: m_q <= 17'd54074;
	8'd72: m_q <= 17'd53928;
	8'd73: m_q <= 17'd53782;
	8'd74: m_q <= 17'd53637;
	8'd75: m_q <= 17'd53492;
	8'd76: m_q <= 17'd53347;
	8'd77: m_q <= 17'd53203;
	8'd78: m_q <= 17'd53059;
	8'd79: m_q <= 17'd52916;
	8'd80: m_q <= 17'd52773;
	8'd81: m_q <= 17'd52630;
	8'd82: m_q <= 17'd52488;
	8'd83: m_q <= 17'd52346;
	8'd84: m_q <= 17'd52204;
	8'd85: m_q <= 17'd52063;
	8'd86: m_q <= 17'd51922;
	8'd87: m_q <= 17'd51782;
	8'd88: m_q <= 17'd51642;
	8'd89: m_q <= 17'd51502;
	8'd90: m_q <= 17'd51363;
	8'd91: m_q <= 17'd51224;
	8'd92: m_q <= 17'd51085;
	8'd93: m_q <= 17'd50947;
	8'd94: m_q <= 17'd50810;
	8'd95: m_q <= 17'd50672;
	8'd96: m_q <= 17'd50535;
	8'd97: m_q <= 17'd50399;
	8'd98: m_q <= 17'd50262;
	8'd99: m_q <= 17'd50126;
	8'd100: m_q <= 17'd49991;
	8'd101: m_q <= 17'd49856;
	8'd102: m_q <= 17'd49721;
	8'd103: m_q <= 17'd49586;
	8'd104: m_q <= 17'd49452;
	8'd105: m_q <= 17'd49319;
	8'd106: m_q <= 17'd49185;
	8'd107: m_q <= 17'd49052;
	8'd108: m_q <= 17'd48920;
	8'd109: m_q <= 17'd48787;
	8'd110: m_q <= 17'd48655;
	8'd111: m_q <= 17'd48524;
	8'd112: m_q <= 17'd48393;
	8'd113: m_q <= 17'd48262;
	8'd114: m_q <= 17'd48131;
	8'd115: m_q <= 17'd48001;
	8'd116: m_q <= 17'd47871;
	8'd117: m_q <= 17'd47742;
	8'd118: m_q <= 17'd47613;
	8'd119: m_q <= 17'd47484;
	8'd120: m_q <= 17'd47356;
	8'd121: m_q <= 17'd47228;
	8'd122: m_q <= 17'd47100;
	8'd123: m_q <= 17'd46973;
	8'd124: m_q <= 17'd46846;
	8'd125: m_q <= 17'd46719;
	8'd126: m_q <= 17'd46593;
	8'd127: m_q <= 17'd46467;
	8'd128: m_q <= 17'd46341;
	8'd129: m_q <= 17'd46216;
	8'd130: m_q <= 17'd46091;
	8'd131: m_q <= 17'd45966;
	8'd132: m_q <= 17'd45842;
	8'd133: m_q <= 17'd45718;
	8'd134: m_q <= 17'd45594;
	8'd135: m_q <= 17'd45471;
	8'd136: m_q <= 17'd45348;
	8'd137: m_q <= 17'd45225;
	8'd138: m_q <= 17'd45103;
	8'd139: m_q <= 17'd44981;
	8'd140: m_q <= 17'd44859;
	8'd141: m_q <= 17'd44738;
	8'd142: m_q <= 17'd44617;
	8'd143: m_q <= 17'd44497;
	8'd144: m_q <= 17'd44376;
	8'd145: m_q <= 17'd44256;
	8'd146: m_q <= 17'd44137;
	8'd147: m_q <= 17'd44017;
	8'd148: m_q <= 17'd43898;
	8'd149: m_q <= 17'd43780;
	8'd150: m_q <= 17'd43661;
	8'd151: m_q <= 17'd43543;
	8'd152: m_q <= 17'd43425;
	8'd153: m_q <= 17'd43308;
	8'd154: m_q <= 17'd43191;
	8'd155: m_q <= 17'd43074;
	8'd156: m_q <= 17'd42958;
	8'd157: m_q <= 17'd42841;
	8'd158: m_q <= 17'd42726;
	8'd159: m_q <= 17'd42610;
	8'd160: m_q <= 17'd42495;
	8'd161: m_q <= 17'd42380;
	8'd162: m_q <= 17'd42265;
	8'd163: m_q <= 17'd42151;
	8'd164: m_q <= 17'd42037;
	8'd165: m_q <= 17'd41923;
	8'd166: m_q <= 17'd41810;
	8'd167: m_q <= 17'd41697;
	8'd168: m_q <= 17'd41584;
	8'd169: m_q <= 17'd41472;
	8'd170: m_q <= 17'd41360;
	8'd171: m_q <= 17'd41248;
	8'd172: m_q <= 17'd41136;
	8'd173: m_q <= 17'd41025;
	8'd174: m_q <= 17'd40914;
	8'd175: m_q <= 17'd40804;
	8'd176: m_q <= 17'd40693;
	8'd177: m_q <= 17'd40583;
	8'd178: m_q <= 17'd40473;
	8'd179: m_q <= 17'd40364;
	8'd180: m_q <= 17'd40255;
	8'd181: m_q <= 17'd40146;
	8'd182: m_q <= 17'd40037;
	8'd183: m_q <= 17'd39929;
	8'd184: m_q <= 17'd39821;
	8'd185: m_q <= 17'd39714;
	8'd186: m_q <= 17'd39606;
	8'd187: m_q <= 17'd39499;
	8'd188: m_q <= 17'd39392;
	8'd189: m_q <= 17'd39286;
	8'd190: m_q <= 17'd39180;
	8'd191: m_q <= 17'd39074;
	8'd192: m_q <= 17'd38968;
	8'd193: m_q <= 17'd38863;
	8'd194: m_q <= 17'd38757;
	8'd195: m_q <= 17'd38653;
	8'd196: m_q <= 17'd38548;
	8'd197: m_q <= 17'd38444;
	8'd198: m_q <= 17'd38340;
	8'd199: m_q <= 17'd38236;
	8'd200: m_q <= 17'd38133;
	8'd201: m_q <= 17'd38030;
	8'd202: m_q <= 17'd37927;
	8'd203: m_q <= 17'd37824;
	8'd204: m_q <= 17'd37722;
	8'd205: m_q <= 17'd37620;
	8'd206: m_q <= 17'd37518;
	8'd207: m_q <= 17'd37417;
	8'd208: m_q <= 17'd37316;
	8'd209: m_q <= 17'd37215;
	8'd210: m_q <= 17'd37114;
	8'd211: m_q <= 17'd37014;
	8'd212: m_q <= 17'd36914;
	8'd213: m_q <= 17'd36814;
	8'd214: m_q <= 17'd36715;
	8'd215: m_q <= 17'd36615;
	8'd216: m_q <= 17'd36516;
	8'd217: m_q <= 17'd36417;
	8'd218: m_q <= 17'd36319;
	8'd219: m_q <= 17'd36221;
	8'd220: m_q <= 17'd36123;
	8'd221: m_q <= 17'd36025;
	8'd222: m_q <= 17'd35928;
	8'd223: m_q <= 17'd35831;
	8'd224: m_q <= 17'd35734;
	8'd225: m_q <= 17'd35637;
	8'd226: m_q <= 17'd35541;
	8'd227: m_q <= 17'd35445;
	8'd228: m_q <= 17'd35349;
	8'd229: m_q <= 17'd35253;
	8'd230: m_q <= 17'd35158;
	8'd231: m_q <= 17'd35063;
	8'd232: m_q <= 17'd34968;
	8'd233: m_q <= 17'd34874;
	8'd234: m_q <= 17'd34779;
	8'd235: m_q <= 17'd34685;
	8'd236: m_q <= 17'd34591;
	8'd237: m_q <= 17'd34498;
	8'd238: m_q <= 17'd34405;
	8'd239: m_q <= 17'd34312;
	8'd240: m_q <= 17'd34219;
	8'd241: m_q <= 17'd34126;
	8'd242: m_q <= 17'd34034;
	8'd243: m_q <= 17'd33942;
	8'd244: m_q <= 17'd33850;
	8'd245: m_q <= 17'd33759;
	8'd246: m_q <= 17'd33667;
	8'd247: m_q <= 17'd33576;
	8'd248: m_q <= 17'd33486;
	8'd249: m_q <= 17'd33395;
	8'd250: m_q <= 17'd33305;
	8'd251: m_q <= 17'd33215;
	8'd252: m_q <= 17'd33125;
	8'd253: m_q <= 17'd33035;
	8'd254: m_q <= 17'd32946;
	8'd255: m_q <= 17'd32857;
	endcase
end

wire [16:0] att2lin_cur_sh = m_q >> CURLEVEL[47:44];
wire [15:0] att2lin_cur    = att2lin_cur_sh[16] ? 16'hFFFF : att2lin_cur_sh[15:0];

// Linear level to attenuation, for a key released during the attack: leading
// one for the whole octaves, 256-entry log table for the fraction. Round trip
// with att2lin within 0.0339 dB.
// Leading one and shift of the CURRENT level in logic, the 256-entry log table
// a synchronous ROM (M10K, 256 x 8) read at every clock: the level is stable
// from the start of the operator's step.
reg    [5:0] lead_p;
integer      lead_i;
always @* begin
	lead_p = 6'd0;
	for(lead_i = 0; lead_i < totalwidth; lead_i = lead_i + 1) if(CURLEVEL[lead_i]) lead_p = lead_i[5:0];
end
wire [totalwidth-1:0] lead_n  = CURLEVEL << (6'd47 - lead_p);
wire            [5:0] lead_ex = 6'd48 - lead_p;
(* romstyle = "M10K" *) reg [7:0] lg_q;
always @(posedge clk) begin
	case(lead_n[46:39])
	8'd0: lg_q <= 8'd0;
	8'd1: lg_q <= 8'd1;
	8'd2: lg_q <= 8'd3;
	8'd3: lg_q <= 8'd4;
	8'd4: lg_q <= 8'd6;
	8'd5: lg_q <= 8'd7;
	8'd6: lg_q <= 8'd9;
	8'd7: lg_q <= 8'd10;
	8'd8: lg_q <= 8'd11;
	8'd9: lg_q <= 8'd13;
	8'd10: lg_q <= 8'd14;
	8'd11: lg_q <= 8'd16;
	8'd12: lg_q <= 8'd17;
	8'd13: lg_q <= 8'd18;
	8'd14: lg_q <= 8'd20;
	8'd15: lg_q <= 8'd21;
	8'd16: lg_q <= 8'd22;
	8'd17: lg_q <= 8'd24;
	8'd18: lg_q <= 8'd25;
	8'd19: lg_q <= 8'd26;
	8'd20: lg_q <= 8'd28;
	8'd21: lg_q <= 8'd29;
	8'd22: lg_q <= 8'd30;
	8'd23: lg_q <= 8'd32;
	8'd24: lg_q <= 8'd33;
	8'd25: lg_q <= 8'd34;
	8'd26: lg_q <= 8'd36;
	8'd27: lg_q <= 8'd37;
	8'd28: lg_q <= 8'd38;
	8'd29: lg_q <= 8'd40;
	8'd30: lg_q <= 8'd41;
	8'd31: lg_q <= 8'd42;
	8'd32: lg_q <= 8'd44;
	8'd33: lg_q <= 8'd45;
	8'd34: lg_q <= 8'd46;
	8'd35: lg_q <= 8'd47;
	8'd36: lg_q <= 8'd49;
	8'd37: lg_q <= 8'd50;
	8'd38: lg_q <= 8'd51;
	8'd39: lg_q <= 8'd52;
	8'd40: lg_q <= 8'd54;
	8'd41: lg_q <= 8'd55;
	8'd42: lg_q <= 8'd56;
	8'd43: lg_q <= 8'd57;
	8'd44: lg_q <= 8'd59;
	8'd45: lg_q <= 8'd60;
	8'd46: lg_q <= 8'd61;
	8'd47: lg_q <= 8'd62;
	8'd48: lg_q <= 8'd63;
	8'd49: lg_q <= 8'd65;
	8'd50: lg_q <= 8'd66;
	8'd51: lg_q <= 8'd67;
	8'd52: lg_q <= 8'd68;
	8'd53: lg_q <= 8'd69;
	8'd54: lg_q <= 8'd71;
	8'd55: lg_q <= 8'd72;
	8'd56: lg_q <= 8'd73;
	8'd57: lg_q <= 8'd74;
	8'd58: lg_q <= 8'd75;
	8'd59: lg_q <= 8'd77;
	8'd60: lg_q <= 8'd78;
	8'd61: lg_q <= 8'd79;
	8'd62: lg_q <= 8'd80;
	8'd63: lg_q <= 8'd81;
	8'd64: lg_q <= 8'd82;
	8'd65: lg_q <= 8'd84;
	8'd66: lg_q <= 8'd85;
	8'd67: lg_q <= 8'd86;
	8'd68: lg_q <= 8'd87;
	8'd69: lg_q <= 8'd88;
	8'd70: lg_q <= 8'd89;
	8'd71: lg_q <= 8'd90;
	8'd72: lg_q <= 8'd92;
	8'd73: lg_q <= 8'd93;
	8'd74: lg_q <= 8'd94;
	8'd75: lg_q <= 8'd95;
	8'd76: lg_q <= 8'd96;
	8'd77: lg_q <= 8'd97;
	8'd78: lg_q <= 8'd98;
	8'd79: lg_q <= 8'd99;
	8'd80: lg_q <= 8'd100;
	8'd81: lg_q <= 8'd102;
	8'd82: lg_q <= 8'd103;
	8'd83: lg_q <= 8'd104;
	8'd84: lg_q <= 8'd105;
	8'd85: lg_q <= 8'd106;
	8'd86: lg_q <= 8'd107;
	8'd87: lg_q <= 8'd108;
	8'd88: lg_q <= 8'd109;
	8'd89: lg_q <= 8'd110;
	8'd90: lg_q <= 8'd111;
	8'd91: lg_q <= 8'd112;
	8'd92: lg_q <= 8'd113;
	8'd93: lg_q <= 8'd114;
	8'd94: lg_q <= 8'd116;
	8'd95: lg_q <= 8'd117;
	8'd96: lg_q <= 8'd118;
	8'd97: lg_q <= 8'd119;
	8'd98: lg_q <= 8'd120;
	8'd99: lg_q <= 8'd121;
	8'd100: lg_q <= 8'd122;
	8'd101: lg_q <= 8'd123;
	8'd102: lg_q <= 8'd124;
	8'd103: lg_q <= 8'd125;
	8'd104: lg_q <= 8'd126;
	8'd105: lg_q <= 8'd127;
	8'd106: lg_q <= 8'd128;
	8'd107: lg_q <= 8'd129;
	8'd108: lg_q <= 8'd130;
	8'd109: lg_q <= 8'd131;
	8'd110: lg_q <= 8'd132;
	8'd111: lg_q <= 8'd133;
	8'd112: lg_q <= 8'd134;
	8'd113: lg_q <= 8'd135;
	8'd114: lg_q <= 8'd136;
	8'd115: lg_q <= 8'd137;
	8'd116: lg_q <= 8'd138;
	8'd117: lg_q <= 8'd139;
	8'd118: lg_q <= 8'd140;
	8'd119: lg_q <= 8'd141;
	8'd120: lg_q <= 8'd142;
	8'd121: lg_q <= 8'd143;
	8'd122: lg_q <= 8'd144;
	8'd123: lg_q <= 8'd145;
	8'd124: lg_q <= 8'd146;
	8'd125: lg_q <= 8'd147;
	8'd126: lg_q <= 8'd148;
	8'd127: lg_q <= 8'd149;
	8'd128: lg_q <= 8'd150;
	8'd129: lg_q <= 8'd151;
	8'd130: lg_q <= 8'd152;
	8'd131: lg_q <= 8'd153;
	8'd132: lg_q <= 8'd154;
	8'd133: lg_q <= 8'd155;
	8'd134: lg_q <= 8'd155;
	8'd135: lg_q <= 8'd156;
	8'd136: lg_q <= 8'd157;
	8'd137: lg_q <= 8'd158;
	8'd138: lg_q <= 8'd159;
	8'd139: lg_q <= 8'd160;
	8'd140: lg_q <= 8'd161;
	8'd141: lg_q <= 8'd162;
	8'd142: lg_q <= 8'd163;
	8'd143: lg_q <= 8'd164;
	8'd144: lg_q <= 8'd165;
	8'd145: lg_q <= 8'd166;
	8'd146: lg_q <= 8'd167;
	8'd147: lg_q <= 8'd168;
	8'd148: lg_q <= 8'd169;
	8'd149: lg_q <= 8'd169;
	8'd150: lg_q <= 8'd170;
	8'd151: lg_q <= 8'd171;
	8'd152: lg_q <= 8'd172;
	8'd153: lg_q <= 8'd173;
	8'd154: lg_q <= 8'd174;
	8'd155: lg_q <= 8'd175;
	8'd156: lg_q <= 8'd176;
	8'd157: lg_q <= 8'd177;
	8'd158: lg_q <= 8'd178;
	8'd159: lg_q <= 8'd178;
	8'd160: lg_q <= 8'd179;
	8'd161: lg_q <= 8'd180;
	8'd162: lg_q <= 8'd181;
	8'd163: lg_q <= 8'd182;
	8'd164: lg_q <= 8'd183;
	8'd165: lg_q <= 8'd184;
	8'd166: lg_q <= 8'd185;
	8'd167: lg_q <= 8'd185;
	8'd168: lg_q <= 8'd186;
	8'd169: lg_q <= 8'd187;
	8'd170: lg_q <= 8'd188;
	8'd171: lg_q <= 8'd189;
	8'd172: lg_q <= 8'd190;
	8'd173: lg_q <= 8'd191;
	8'd174: lg_q <= 8'd192;
	8'd175: lg_q <= 8'd192;
	8'd176: lg_q <= 8'd193;
	8'd177: lg_q <= 8'd194;
	8'd178: lg_q <= 8'd195;
	8'd179: lg_q <= 8'd196;
	8'd180: lg_q <= 8'd197;
	8'd181: lg_q <= 8'd198;
	8'd182: lg_q <= 8'd198;
	8'd183: lg_q <= 8'd199;
	8'd184: lg_q <= 8'd200;
	8'd185: lg_q <= 8'd201;
	8'd186: lg_q <= 8'd202;
	8'd187: lg_q <= 8'd203;
	8'd188: lg_q <= 8'd203;
	8'd189: lg_q <= 8'd204;
	8'd190: lg_q <= 8'd205;
	8'd191: lg_q <= 8'd206;
	8'd192: lg_q <= 8'd207;
	8'd193: lg_q <= 8'd208;
	8'd194: lg_q <= 8'd208;
	8'd195: lg_q <= 8'd209;
	8'd196: lg_q <= 8'd210;
	8'd197: lg_q <= 8'd211;
	8'd198: lg_q <= 8'd212;
	8'd199: lg_q <= 8'd212;
	8'd200: lg_q <= 8'd213;
	8'd201: lg_q <= 8'd214;
	8'd202: lg_q <= 8'd215;
	8'd203: lg_q <= 8'd216;
	8'd204: lg_q <= 8'd216;
	8'd205: lg_q <= 8'd217;
	8'd206: lg_q <= 8'd218;
	8'd207: lg_q <= 8'd219;
	8'd208: lg_q <= 8'd220;
	8'd209: lg_q <= 8'd220;
	8'd210: lg_q <= 8'd221;
	8'd211: lg_q <= 8'd222;
	8'd212: lg_q <= 8'd223;
	8'd213: lg_q <= 8'd224;
	8'd214: lg_q <= 8'd224;
	8'd215: lg_q <= 8'd225;
	8'd216: lg_q <= 8'd226;
	8'd217: lg_q <= 8'd227;
	8'd218: lg_q <= 8'd228;
	8'd219: lg_q <= 8'd228;
	8'd220: lg_q <= 8'd229;
	8'd221: lg_q <= 8'd230;
	8'd222: lg_q <= 8'd231;
	8'd223: lg_q <= 8'd231;
	8'd224: lg_q <= 8'd232;
	8'd225: lg_q <= 8'd233;
	8'd226: lg_q <= 8'd234;
	8'd227: lg_q <= 8'd234;
	8'd228: lg_q <= 8'd235;
	8'd229: lg_q <= 8'd236;
	8'd230: lg_q <= 8'd237;
	8'd231: lg_q <= 8'd238;
	8'd232: lg_q <= 8'd238;
	8'd233: lg_q <= 8'd239;
	8'd234: lg_q <= 8'd240;
	8'd235: lg_q <= 8'd241;
	8'd236: lg_q <= 8'd241;
	8'd237: lg_q <= 8'd242;
	8'd238: lg_q <= 8'd243;
	8'd239: lg_q <= 8'd244;
	8'd240: lg_q <= 8'd244;
	8'd241: lg_q <= 8'd245;
	8'd242: lg_q <= 8'd246;
	8'd243: lg_q <= 8'd247;
	8'd244: lg_q <= 8'd247;
	8'd245: lg_q <= 8'd248;
	8'd246: lg_q <= 8'd249;
	8'd247: lg_q <= 8'd249;
	8'd248: lg_q <= 8'd250;
	8'd249: lg_q <= 8'd251;
	8'd250: lg_q <= 8'd252;
	8'd251: lg_q <= 8'd252;
	8'd252: lg_q <= 8'd253;
	8'd253: lg_q <= 8'd254;
	8'd254: lg_q <= 8'd255;
	8'd255: lg_q <= 8'd255;
	endcase
end
wire [totalwidth:0]   l2a_r = ({43'd0, lead_ex} << 44) - ({41'd0, lg_q} << 36);
wire [totalwidth-1:0] lin2att_cur = (CURLEVEL < 48'd4294967296) ? {totalwidth{1'b1}} :
                                    l2a_r[totalwidth] ? {totalwidth{1'b1}} : l2a_r[totalwidth-1:0];

// ONE ADDER for every phase: the level (or, for a key released during the
// attack, its attenuation) plus the step of the phase. It used to be written
// once per phase, four 49-bit adders.
wire                  key_off_atk = !KEY && (CURSTATE == ES_ATK);
wire [totalwidth-1:0] opa = key_off_atk ? lin2att_cur : CURLEVEL;
// The step of the phase: zero, or step_q shifted left by add_sh (49 bits, the
// bits above dropped as before). The attack slows as the level climbs: with
// the key down, the top three bits of the level pick the segment, 0xx -> 3,
// 10x -> 2, 110 -> 1, 111 -> 0. Removed here, both from the original VHDL:
// an extra half step whenever AR was odd (AR's low bit is already in RATE =
// 2*AR + RKS, so it was counted twice) and a shortcut at rate 63 that jumped
// to full level in two samples.
wire [2:0] lev_top = CURLEVEL[totalwidth-1 -: 3];
wire [1:0] add_sh  = !(KEY && (CURSTATE == ES_ATK)) ? 2'd0 :
                     !lev_top[2] ? 2'd3 : !lev_top[1] ? 2'd2 : !lev_top[0] ? 2'd1 : 2'd0;
wire       add_on  = KEY ? ((CURSTATE == ES_ATK && AR != 5'b00000) ||
                            (CURSTATE == ES_DEC && DR != 5'b00000) ||
                            (CURSTATE == ES_SUS && SR != 5'b00000))
                         : (CURSTATE != ES_OFF);
wire [totalwidth:0] adddat  = add_on ? ({1'b0, step_q} << add_sh) : {(totalwidth+1){1'b0}};
wire [totalwidth:0] venvlev = {1'b0, opa} + adddat;

// the decay reaches the sustain level (or the top)
wire dec_top = venvlev[totalwidth] || (venvlev[totalwidth-1:0] >= SLATT);

always @* begin
	NXTSTATE = CURSTATE;
	if(KEY) begin
		case(CURSTATE)
		ES_OFF, ES_REL: NXTSTATE = ES_ATK;   // pressed (again while releasing)
		ES_ATK: if(venvlev[totalwidth]) NXTSTATE = ES_DEC;   // at the top: attenuation 0, decay
		ES_DEC: if(dec_top) NXTSTATE = ES_SUS;
		ES_SUS: ;
		default: NXTSTATE = ES_OFF;
		endcase
	end
	else if(CURSTATE != ES_OFF) NXTSTATE = venvlev[totalwidth] ? ES_OFF : ES_REL;   // key released
end

// The next level is one of five values, picked by selects that exclude each
// other (none: 0): the level resumed from a release (key pressed again), the
// sustain level reached by the decay, full attenuation at the top of the
// sustain, or the level stepped (attack, decay, sustain, release).
wire nl_a2l  = KEY && (CURSTATE == ES_REL);
wire nl_sl   = KEY && (CURSTATE == ES_DEC) && dec_top;
wire nl_ones = KEY && (CURSTATE == ES_SUS) && venvlev[totalwidth];
wire nl_venv = !venvlev[totalwidth] &&
               (KEY ? (CURSTATE == ES_ATK || CURSTATE == ES_SUS || (CURSTATE == ES_DEC && !dec_top))
                    : (CURSTATE != ES_OFF));
always @* begin
	NXTLEVEL = ({totalwidth{nl_venv}} & venvlev[totalwidth-1:0]) |
	           ({totalwidth{nl_sl}}   & SLATT) |
	           {totalwidth{nl_ones}} |
	           ({totalwidth{nl_a2l}}  & {att2lin_cur, 32'd0});
end

// THE GAIN, during GAINPH, from the level and the state stored at the end of
// IS_CALCENV: the same function of them the combinational EGGAIN was of
// NXTLEVEL and NXTSTATE. The mantissa is read with GAINLEVEL from the first
// clock of GAINPH, so EGGAIN is right from the second.
wire [16:0] att2lin_g_sh = m_q >> GAINLEVEL[47:44];
assign EGGAIN = (CURSTATE == ES_OFF) ? 16'd0 :
                (CURSTATE == ES_ATK) ? GAINLEVEL[totalwidth-1 -: 16] :
                att2lin_g_sh[16] ? 16'hFFFF : att2lin_g_sh[15:0];

endmodule


//----------------------------------------------------------------------------
// OPNFM -- three channels, four operators each
//----------------------------------------------------------------------------
module OPNFM #(
	parameter res = 16
)(
	input       [7:0] CPU_RADR,
	input             CPU_RWR,
	input       [7:0] CPU_WDAT,
	output reg  [7:0] CPU_RDAT,
	output            CPU_RWAIT,
	input       [3:0] KEY1,
	input       [3:0] KEY2,
	input       [3:0] KEY3,
	input       [1:0] C3M,

	input             fmsft,

	output  [res-1:0] sndL,
	output  [res-1:0] sndR,

	input             INITDONE,
	input             clk,
	input             cpuclk,
	input             sft,
	input             rstn
);

localparam [2:0] ES_OFF = 3'd0, ES_ATK = 3'd1, ES_DEC = 3'd2,
                 ES_SUS = 3'd3, ES_REL = 3'd4;

localparam [3:0] FS_IDLE=4'd0,
                 FS_C1Oa=4'd1,  FS_C1Ob=4'd2,  FS_C1Oc=4'd3,  FS_C1Od=4'd4,
                 FS_C2Oa=4'd5,  FS_C2Ob=4'd6,  FS_C2Oc=4'd7,  FS_C2Od=4'd8,
                 FS_C3Oa=4'd9,  FS_C3Ob=4'd10, FS_C3Oc=4'd11, FS_C3Od=4'd12,
                 FS_MIX=4'd13,  FS_REG=4'd14;

localparam [4:0] IS_IDLE=5'd0,      IS_INIT=5'd1,     IS_READF2=5'd2,
                 IS_READF1=5'd3,    IS_READALGFB=5'd4, IS_SETDETMUL=5'd5,
                 IS_READLFOSEN=5'd6, IS_READDETMUL=5'd7, IS_CALCTHITA=5'd8,
                 IS_READTL=5'd9,    IS_READKSAR=5'd10, IS_READDR=5'd11,
                 IS_READSR=5'd12,   IS_READSLRR=5'd13, IS_CALCENVW=5'd14,
                 IS_CALCENV=5'd15,  IS_CALCTL=5'd16,   IS_CMIX=5'd17,
                 IS_REG=5'd18;

reg  [3:0] FMSTATE;
reg  [4:0] INTST;
reg  [7:0] INT_RADR;
wire [7:0] INT_RDAT;
reg        intbgn, intend;
reg  [1:0] channel, slot;
reg  [1:0] C3mode;
reg  [2:0] Algo, FdBck, Blk;
reg [10:0] Fnum;
reg  [3:0] Mult;
reg  [2:0] Detune;
reg  [4:0] AR, DR, SR;
reg  [1:0] KS;
reg  [3:0] RR;
reg  [6:0] TL;
reg [15:0] TLlevel;
reg  [3:0] SLv;
reg        senL, senR;
reg        envcalc;
reg  [7:0] rdaddr, rdaddrx;
reg [20:0] thita;
reg [20:0] thitawd;
reg        thitawr;
reg [47:0] elevwd_r;	// envelope level of this step, registered
reg [15:0] eggain_r;	// and the gain that goes with it
reg        elevwr;
reg [15:0] fbsrc1, fbsrc2, fbsrc3;
reg [15:0] fbprv1, fbprv2, fbprv3;
reg [15:0] toutxa, toutxb, toutxc, toutxd;
reg [15:0] Lcout1, Lcout2, Lcout3, Rcout1, Rcout2, Rcout3;
reg [15:0] fm_smixL, fm_smixR;
reg  [2:0] envst [0:11];
reg [11:0] keyprev;	// key of each operator at the previous step

wire [20:0] thitard;
wire [47:0] elevrd, elevwd;
wire [15:0] sinthita, TLval, envsin, toutc;
wire [15:0] add13, add23, add24, add234, add1234;
wire [15:0] Lcout01, Lcout23, Lcout123, Rcout01, Rcout23, Rcout123;
wire  [2:0] nenvst;
wire [15:0] eggain;

//----------------------------------------------------------------------------
// Register RAM: the CPU writes on its clock, the synthesis reads on its own
//----------------------------------------------------------------------------
sram1wc1rc #(.awidth(8), .dwidth(8)) reg_ram (
	.waddr(CPU_RADR), .wdata(CPU_WDAT), .wr(CPU_RWR), .wclk(cpuclk),
	.raddr(INT_RADR), .rdata(INT_RDAT), .rclk(clk));

//----------------------------------------------------------------------------
// THE PITCH IS SET IN TWO WRITES, AND THE FIRST ONE MUST NOT BE HEARD.
//
// The Databook says it plainly (section 5.4, the F-Number/Block register):
// "When setting the pitch, first write the BLOCK and top three bits of the
// F-Number (F-number2), and then write the bottom eight bits (F-number1).
// Getting this order wrong can lead to the incorrect setting." That warning
// exists because the chip holds the high write and only applies it together
// with the low one; the reference does the same thing, and it is visible in
// what it calls: writing 0xA4 sets F_NUM and BLOCK but does NOT recompute the
// phase step, while writing 0xA0 completes the value and then calls
// UpdatePhase12StepSlot (ym2612.cpp:645-656).
//
// Reading both bytes straight out of the register RAM, as this module did,
// makes the high half take effect on its own: between the two writes the
// channel plays with the NEW high bits and the OLD low ones, a pitch that was
// never asked for. It happens on every change of note, so a piece of music
// that keeps changing notes comes out as wrong notes all the way through.
//
// So the six high registers do not live in the RAM any more: a write to
// 0xA4-0xA6 (or 0xAC-0xAE for the channel 3 slots) is only held, and the
// write of the matching low register applies it. The low bytes stay in the
// RAM, where the read of IS_READF1 finds them as before.
//----------------------------------------------------------------------------
reg [7:0] fhi_hold, fhi_hold_sp;                     // the two held writes
reg [7:0] fhi_a4, fhi_a5, fhi_a6;                    // channels 1..3
reg [7:0] fhi_ac, fhi_ad, fhi_ae;                    // channel 3 slots

always @(posedge cpuclk or negedge rstn) begin
	if(!rstn) begin
		fhi_hold    <= 8'h00;
		fhi_hold_sp <= 8'h00;
		fhi_a4 <= 8'h00; fhi_a5 <= 8'h00; fhi_a6 <= 8'h00;
		fhi_ac <= 8'h00; fhi_ad <= 8'h00; fhi_ae <= 8'h00;
	end
	else if(CPU_RWR) begin
		case(CPU_RADR)
		8'ha4, 8'ha5, 8'ha6: fhi_hold    <= CPU_WDAT;
		8'hac, 8'had, 8'hae: fhi_hold_sp <= CPU_WDAT;
		8'ha0: fhi_a4 <= fhi_hold;
		8'ha1: fhi_a5 <= fhi_hold;
		8'ha2: fhi_a6 <= fhi_hold;
		8'ha8: fhi_ac <= fhi_hold_sp;
		8'ha9: fhi_ad <= fhi_hold_sp;
		8'haa: fhi_ae <= fhi_hold_sp;
		default: ;
		endcase
	end
end

// The read of the high half comes from these registers instead of the RAM.
// INT_RADR still holds the address asked for in IS_INIT when IS_READF2 runs,
// so it selects the right one with the same timing the RAM had.
wire [7:0] fhi_rdat = (INT_RADR == 8'ha4) ? fhi_a4 :
                      (INT_RADR == 8'ha5) ? fhi_a5 :
                      (INT_RADR == 8'ha6) ? fhi_a6 :
                      (INT_RADR == 8'hac) ? fhi_ac :
                      (INT_RADR == 8'had) ? fhi_ad : fhi_ae;

//----------------------------------------------------------------------------
// Sequence of the twelve steps, plus the mix step
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		FMSTATE <= FS_IDLE;
		C3mode  <= 2'b00;
		intbgn  <= 1'b0;
	end
	else if(INITDONE && sft) begin
		intbgn <= 1'b0;
		case(FMSTATE)
		FS_IDLE: if(fmsft) begin FMSTATE <= FS_C1Oa; intbgn <= 1'b1; C3mode <= C3M; end
		FS_C1Oa: if(intend) begin FMSTATE <= FS_C1Ob; intbgn <= 1'b1; end
		FS_C1Ob: if(intend) begin FMSTATE <= FS_C1Oc; intbgn <= 1'b1; end
		FS_C1Oc: if(intend) begin FMSTATE <= FS_C1Od; intbgn <= 1'b1; end
		FS_C1Od: if(intend) begin FMSTATE <= FS_C2Oa; intbgn <= 1'b1; end
		FS_C2Oa: if(intend) begin FMSTATE <= FS_C2Ob; intbgn <= 1'b1; end
		FS_C2Ob: if(intend) begin FMSTATE <= FS_C2Oc; intbgn <= 1'b1; end
		FS_C2Oc: if(intend) begin FMSTATE <= FS_C2Od; intbgn <= 1'b1; end
		FS_C2Od: if(intend) begin FMSTATE <= FS_C3Oa; intbgn <= 1'b1; end
		FS_C3Oa: if(intend) begin FMSTATE <= FS_C3Ob; intbgn <= 1'b1; end
		FS_C3Ob: if(intend) begin FMSTATE <= FS_C3Oc; intbgn <= 1'b1; end
		FS_C3Oc: if(intend) begin FMSTATE <= FS_C3Od; intbgn <= 1'b1; end
		FS_C3Od: if(intend) begin FMSTATE <= FS_MIX;  intbgn <= 1'b1; end
		// FS_REG (read-back of the registers to the CPU) is skipped: the
		// original had already commented it out of the chain.
		FS_MIX:  if(intend)       FMSTATE <= FS_IDLE;
		FS_REG:  if(intend)       FMSTATE <= FS_IDLE;
		default:                  FMSTATE <= FS_IDLE;
		endcase
	end
end

// current channel and operator, derived from the step
always @* begin
	case(FMSTATE)
	FS_C1Oa, FS_C1Ob, FS_C1Oc, FS_C1Od: channel = 2'b00;
	FS_C2Oa, FS_C2Ob, FS_C2Oc, FS_C2Od: channel = 2'b01;
	FS_C3Oa, FS_C3Ob, FS_C3Oc, FS_C3Od: channel = 2'b10;
	default:                            channel = 2'b11;
	endcase
	case(FMSTATE)
	FS_C1Oa, FS_C2Oa, FS_C3Oa: slot = 2'b00;
	FS_C1Ob, FS_C2Ob, FS_C3Ob: slot = 2'b01;
	FS_C1Oc, FS_C2Oc, FS_C3Oc: slot = 2'b10;
	FS_C1Od, FS_C2Od, FS_C3Od: slot = 2'b11;
	default:                   slot = 2'b00;
	endcase
end

// index of the operator among the twelve: channel*4 + slot
wire [3:0] opidx = {channel, slot};

FMreg #(.DWIDTH(21)) thitareg (.CH(channel), .SL(slot), .RDAT(thitard),
                               .WDAT(thitawd), .WR(thitawr), .clk(clk));
FMreg #(.DWIDTH(48)) elevreg  (.CH(channel), .SL(slot), .RDAT(elevrd),
                               .WDAT(elevwd_r), .WR(elevwr), .clk(clk));

//----------------------------------------------------------------------------
// The step itself
//----------------------------------------------------------------------------
reg [20:0] vthita;
reg [15:0] addA, addB, coutc;   // the phase modulation is addA + addB (at most two outputs)
reg [15:0] xtoutxa, xtoutxb, xtoutxc;
reg  [7:0] baseaddr;
integer k;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		baseaddr <= 8'h00;
		INT_RADR <= 8'h00;
		INTST    <= IS_IDLE;
		intend   <= 1'b0;
		for(k=0;k<12;k=k+1) envst[k] <= ES_OFF;
		keyprev <= 12'd0;
		envcalc  <= 1'b0;
		thitawd  <= 21'd0;
		thitawr  <= 1'b0;
		elevwr   <= 1'b0;
		elevwd_r <= 48'd0;
		fbsrc1   <= 16'd0; fbsrc2 <= 16'd0; fbsrc3 <= 16'd0;
		fbprv1   <= 16'd0; fbprv2 <= 16'd0; fbprv3 <= 16'd0;
		TL       <= 7'd0;
		TLlevel  <= 16'd0;
		SLv      <= 4'd0;
		Blk      <= 3'd0;
		senL     <= 1'b0; senR <= 1'b0;
		rdaddr   <= 8'hff; rdaddrx <= 8'hff;
		CPU_RDAT <= 8'hff;
		Algo <= 3'd0; FdBck <= 3'd0; Fnum <= 11'd0; Mult <= 4'd0; Detune <= 3'd0;
		AR <= 5'd0; DR <= 5'd0; SR <= 5'd0; KS <= 2'd0; RR <= 4'd0;
		thita <= 21'd0;
		toutxa <= 16'd0; toutxb <= 16'd0; toutxc <= 16'd0; toutxd <= 16'd0;
		Lcout1 <= 16'd0; Lcout2 <= 16'd0; Lcout3 <= 16'd0;
		Rcout1 <= 16'd0; Rcout2 <= 16'd0; Rcout3 <= 16'd0;
		fm_smixL <= 16'd0; fm_smixR <= 16'd0;
	end
	else if(INITDONE && sft) begin
		thitawr <= 1'b0;
		elevwr  <= 1'b0;
		intend  <= 1'b0;
		envcalc <= 1'b0;

		if(FMSTATE >= FS_C1Oa && FMSTATE <= FS_C3Od) begin
			if(intbgn) INTST <= IS_INIT;
			else begin
				case(INTST)
				IS_INIT: begin
					// the frequency number is read back only on the first
					// operator, except in the three-frequency mode of channel 3
					if(slot == 2'b00 || (C3mode != 2'b00 && channel == 2'b10)) begin
						case(FMSTATE)
						FS_C1Oa: INT_RADR <= 8'ha4;
						FS_C2Oa: INT_RADR <= 8'ha5;
						FS_C3Oa: INT_RADR <= (C3mode != 2'b00) ? 8'had : 8'ha6;	// special mode: slot 1 has its own 0xAD/0xA9
						FS_C3Ob: INT_RADR <= 8'hae;
						FS_C3Oc: INT_RADR <= 8'hac;
						FS_C3Od: INT_RADR <= 8'ha6;
						default: INT_RADR <= 8'h00;
						endcase
						INTST <= IS_READF2;
					end
					else INTST <= IS_SETDETMUL;
				end

				IS_READF2: begin
					Blk        <= fhi_rdat[5:3];
					Fnum[10:8] <= fhi_rdat[2:0];
					INT_RADR   <= INT_RADR - 8'h04;
					INTST      <= IS_READF1;
				end
				IS_READF1: begin
					Fnum[7:0] <= INT_RDAT;
					INTST     <= IS_READALGFB;
					case(FMSTATE)
					FS_C1Oa: INT_RADR <= 8'hb0;
					FS_C2Oa: INT_RADR <= 8'hb1;
					FS_C3Oa: INT_RADR <= 8'hb2;
					default: INTST    <= IS_SETDETMUL;
					endcase
				end
				IS_READALGFB: begin
					Algo     <= INT_RDAT[2:0];
					FdBck    <= INT_RDAT[5:3];
					INT_RADR <= INT_RADR + 8'h04;
					INTST    <= IS_READLFOSEN;
				end
				IS_READLFOSEN: begin
					senL  <= INT_RDAT[7];
					senR  <= INT_RDAT[6];
					INTST <= IS_SETDETMUL;
				end

				IS_SETDETMUL: begin
					case(FMSTATE)
					FS_C1Oa: baseaddr <= 8'h00;
					FS_C1Ob: baseaddr <= 8'h08;
					FS_C1Oc: baseaddr <= 8'h04;
					FS_C1Od: baseaddr <= 8'h0c;
					FS_C2Oa: baseaddr <= 8'h01;
					FS_C2Ob: baseaddr <= 8'h09;
					FS_C2Oc: baseaddr <= 8'h05;
					FS_C2Od: baseaddr <= 8'h0d;
					FS_C3Oa: baseaddr <= 8'h02;
					FS_C3Ob: baseaddr <= 8'h0a;
					FS_C3Oc: baseaddr <= 8'h06;
					FS_C3Od: baseaddr <= 8'h0e;
					default: baseaddr <= 8'h00;
					endcase
					case(FMSTATE)
					FS_C1Oa: INT_RADR <= 8'h00 + 8'h30;
					FS_C1Ob: INT_RADR <= 8'h08 + 8'h30;
					FS_C1Oc: INT_RADR <= 8'h04 + 8'h30;
					FS_C1Od: INT_RADR <= 8'h0c + 8'h30;
					FS_C2Oa: INT_RADR <= 8'h01 + 8'h30;
					FS_C2Ob: INT_RADR <= 8'h09 + 8'h30;
					FS_C2Oc: INT_RADR <= 8'h05 + 8'h30;
					FS_C2Od: INT_RADR <= 8'h0d + 8'h30;
					FS_C3Oa: INT_RADR <= 8'h02 + 8'h30;
					FS_C3Ob: INT_RADR <= 8'h0a + 8'h30;
					FS_C3Oc: INT_RADR <= 8'h06 + 8'h30;
					FS_C3Od: INT_RADR <= 8'h0e + 8'h30;
					default: INT_RADR <= 8'h30;
					endcase
					INTST <= IS_READDETMUL;
				end
				IS_READDETMUL: begin
					Detune   <= INT_RDAT[6:4];
					Mult     <= INT_RDAT[3:0];
					INT_RADR <= CPU_RADR;
					rdaddr   <= CPU_RADR;
					INTST    <= IS_CALCTHITA;
				end

				IS_CALCTHITA: begin
					CPU_RDAT <= INT_RDAT;
					rdaddrx  <= rdaddr;
					xtoutxa   = {toutxa[11:0], 4'b0000};
					xtoutxb   = {toutxb[11:0], 4'b0000};
					xtoutxc   = {toutxc[11:0], 4'b0000};
					vthita    = thitard + MSFnum;
					// the modulating outputs as two operands, added to the phase in
					// one sum below: ((A+B) mod 2^16) << 5 is (A<<5) + (B<<5) mod 2^21
					addA = 16'd0; addB = 16'd0;
					case(slot)
					2'b00: addA = addfb;
					2'b01: case(Algo)
					       3'b000, 3'b011, 3'b100, 3'b101, 3'b110: addA = xtoutxa;
					       default:                                ;
					       endcase
					2'b10: case(Algo)
					       3'b000, 3'b010: addB = xtoutxb;
					       3'b001:         begin addA = xtoutxa; addB = xtoutxb; end
					       3'b101:         addA = xtoutxa;
					       default:        ;
					       endcase
					2'b11: case(Algo)
					       3'b000, 3'b001, 3'b100: addB = xtoutxc;
					       3'b010:                 begin addA = xtoutxa; addB = xtoutxc; end
					       3'b011:                 begin addA = xtoutxb; addB = xtoutxc; end
					       3'b101:                 addA = xtoutxa;
					       default:                ;
					       endcase
					default: ;
					endcase
					// key not pressed and envelope off: the phase stays at zero
					if(!keyc && cenvst == ES_OFF) vthita = 21'd0;
					// The phase starts from zero when the key goes down, as in the
					// reference (KeyOn clears phaseS12). Only the off state cleared
					// it here, and a retriggered note reaches that state almost
					// never: 701 of the 896 retriggers in Monkey Island 2 started
					// from an arbitrary phase.
					if(keyc && !keyprev[opidx]) vthita = 21'd0;
					keyprev[opidx] <= keyc;
					thitawd  <= vthita;
					thitawr  <= 1'b1;
					thita    <= vthita + {addA, 5'd0} + {addB, 5'd0};
					INT_RADR <= baseaddr + 8'h40;
					INTST    <= IS_READTL;
				end

				IS_READTL: begin
					TL       <= INT_RDAT[6:0];
					INT_RADR <= baseaddr + 8'h50;
					INTST    <= IS_READKSAR;
				end
				IS_READKSAR: begin
					TLlevel  <= TLval;
					KS       <= INT_RDAT[7:6];
					AR       <= INT_RDAT[4:0];
					INT_RADR <= baseaddr + 8'h60;
					INTST    <= IS_READDR;
				end
				IS_READDR: begin
					DR       <= INT_RDAT[4:0];
					INT_RADR <= baseaddr + 8'h70;
					INTST    <= IS_READSR;
				end
				IS_READSR: begin
					SR       <= INT_RDAT[4:0];
					INT_RADR <= baseaddr + 8'h80;
					INTST    <= IS_READSLRR;
				end
				IS_READSLRR: begin
					// the sustain level goes to the envelope as it is (3 dB steps,
					// SL = 15 is 93 dB); it used to be looked up in the TL table
					SLv      <= INT_RDAT[7:4];
					RR       <= INT_RDAT[3:0];
					envcalc  <= 1'b1;
					INT_RADR <= CPU_RADR;
					rdaddr   <= CPU_RADR;
					INTST    <= IS_CALCENVW;
				end
				IS_CALCENVW: begin
					CPU_RDAT <= INT_RDAT;
					rdaddrx  <= rdaddr;
					INTST    <= IS_CALCENV;
				end
				IS_CALCENV: begin
					// The level RAM has no clock enable and elevwr stays high until the
					// next step, so writing the COMBINATIONAL next level made it take
					// two or three steps per sample: each write changed the level that
					// the next clock read back. The value is registered here, once, and
					// the repeated writes of the same value are harmless, as they
					// already were for the phase.
					elevwr        <= 1'b1;
					elevwd_r      <= elevwd;
					envst[opidx]  <= nenvst;
					INTST         <= IS_CALCTL;
				end

				IS_CALCTL: begin
					case(slot)
					2'b00: begin
						toutxa <= toutc;
						case(channel)
						2'b00: begin fbprv1 <= fbsrc1; fbsrc1 <= toutc; end
						2'b01: begin fbprv2 <= fbsrc2; fbsrc2 <= toutc; end
						2'b10: begin fbprv3 <= fbsrc3; fbsrc3 <= toutc; end
						default: ;
						endcase
					end
					2'b01: toutxb <= toutc;
					2'b10: toutxc <= toutc;
					2'b11: toutxd <= toutc;
					endcase
					if(slot == 2'b11) INTST <= IS_CMIX;
					else begin INTST <= IS_IDLE; intend <= 1'b1; end
				end

				IS_CMIX: begin
					// which operator goes out depends on the connection algorithm
					case(Algo)
					3'b000, 3'b001, 3'b010, 3'b011: coutc = toutxd;
					3'b100:                         coutc = add24;
					3'b101, 3'b110:                 coutc = add234;
					3'b111:                         coutc = add1234;
					default:                        coutc = toutxd;
					endcase
					case(FMSTATE)
					FS_C1Od: begin
						Lcout1 <= senL ? coutc : 16'd0;
						Rcout1 <= senR ? coutc : 16'd0;
					end
					FS_C2Od: begin
						Lcout2 <= senL ? coutc : 16'd0;
						Rcout2 <= senR ? coutc : 16'd0;
					end
					FS_C3Od: begin
						Lcout3 <= senL ? coutc : 16'd0;
						Rcout3 <= senR ? coutc : 16'd0;
					end
					default: ;
					endcase
					INTST  <= IS_IDLE;
					intend <= 1'b1;
				end

				default: INTST <= IS_IDLE;
				endcase
			end
		end
		else if(FMSTATE == FS_MIX) begin
			if(intbgn) begin
				fm_smixL <= Lcout123;
				fm_smixR <= Rcout123;
				intend   <= 1'b1;
				INTST    <= IS_IDLE;
			end
		end
		else if(FMSTATE == FS_REG) begin
			if(intbgn) begin
				INT_RADR <= CPU_RADR;
				rdaddr   <= CPU_RADR;
				INTST    <= IS_REG;
			end
			else if(INTST == IS_REG) begin
				CPU_RDAT <= INT_RDAT;
				intend   <= 1'b1;
				rdaddrx  <= rdaddr;
				INTST    <= IS_IDLE;
			end
			else INTST <= IS_IDLE;
		end
		else INTST <= IS_IDLE;
	end
end

//----------------------------------------------------------------------------
// Saturating sums between the operators and between the channels
//----------------------------------------------------------------------------
addsat #(.datwidth(16)) addr13   (.INA(toutxa),  .INB(toutxc),  .OUTQ(add13),   .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) addr23   (.INA(toutxb),  .INB(toutxc),  .OUTQ(add23),   .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) addr24   (.INA(toutxb),  .INB(toutxd),  .OUTQ(add24),   .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) addr234  (.INA(add23),   .INB(toutxd),  .OUTQ(add234),  .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) addr1234 (.INA(add13),   .INB(add24),   .OUTQ(add1234), .OFLOW(), .UFLOW());

addsat #(.datwidth(16)) Lcadd01  (.INA(16'h0000), .INB(Lcout1),  .OUTQ(Lcout01),  .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) Lcadd23  (.INA(Lcout2),   .INB(Lcout3),  .OUTQ(Lcout23),  .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) Ldadd123 (.INA(Lcout01),  .INB(Lcout23), .OUTQ(Lcout123), .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) Rcadd01  (.INA(16'h0000), .INB(Rcout1),  .OUTQ(Rcout01),  .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) Rcadd23  (.INA(Rcout2),   .INB(Rcout3),  .OUTQ(Rcout23),  .OFLOW(), .UFLOW());
addsat #(.datwidth(16)) Rdadd123 (.INA(Rcout01),  .INB(Rcout23), .OUTQ(Rcout123), .OFLOW(), .UFLOW());

//----------------------------------------------------------------------------
// Frequency: the frequency number scaled by the octave, then by the multiplier
//----------------------------------------------------------------------------
// THE OCTAVE ONLY EVER MULTIPLIES, IT NEVER DIVIDES.
// This used to shift the frequency number RIGHT for the lower octaves, down
// to Fnum[10:5] at block 0: five bits of the note thrown away, and the phase
// accumulator was 16 bits wide with the sine table using every one of them
// (sintbl takes addr[15:8] for the entry and addr[7:0] for the interpolation),
// so those were bits of real resolution. Measured on the notes Monkey Island 2
// actually plays: up to 13.9 cents off, and 79% of its notes live in the
// octaves where something was dropped. The reference never divides either: it
// scales by 2^BLOCK (ym2612.h:569-578).
// So the step is Fnum << Blk and the accumulator carries five fractional bits
// below the old 16, which the sine table simply does not look at.
wire [20:0] SFnum = {10'd0, Fnum} << Blk;

// SFnumD * MULTI, mod 2^21, as one signed multiply by 2*MULTI and bits 21:1
// (was four shifted adds). MULTI 0 is a half: an arithmetic shift, so that a
// step taken below zero by the detune halves as a negative step too: the
// multiplier is then 1, and bits 21:1 of the sign-extended product are
// {SFnumD[20], SFnumD[20:1]}.
wire signed [26:0] MSFprod = $signed(SFnumD) * $signed({1'b0, (Mult == 4'h0) ? 5'd1 : {Mult, 1'b0}});
wire        [20:0] MSFnum  = MSFprod[21:1];

// Key code = {BLOCK, NOTE}, NOTE from the four top bits of the F-number
// exactly as the reference's note_Table (ym2612wave.cpp:586: 0..6 -> 0, 7 -> 1,
// 8 -> 2, 9..15 -> 3), which is also what the Databook prescribes. It scales
// the envelope rates through KS and picks the row of the detune table.
wire [1:0] kcnote = {Fnum[10], (Fnum[10] & (Fnum[9] | Fnum[8] | Fnum[7]))
                               | (~Fnum[10] & Fnum[9] & Fnum[8] & Fnum[7])};
wire [4:0] KCd = {Blk, kcnote};

// DETUNE. The register was read and then thrown away: the phase step never saw
// it. It is the reference's table detune1000Table (ym2612wave.cpp:535), row =
// key code, column = DT[1:0], in thousandths of a hertz, turned into steps of
// this core's phase (one step of SFnum = 55.555,6 / 2^21 Hz = 0,0265 Hz) and
// rounded; DT[2] subtracts. It is added before the multiple, as the reference
// multiplies the detune by MULTI too (ym2612wave.cpp:953-965). A net negative
// step wraps modulo one turn, which is the same as turning backwards.
function automatic [5:0] dtval(input [6:0] idx);
	begin
		case(idx)
	7'd0: dtval = 6'd0;
	7'd1: dtval = 6'd0;
	7'd2: dtval = 6'd2;
	7'd3: dtval = 6'd4;
	7'd4: dtval = 6'd0;
	7'd5: dtval = 6'd0;
	7'd6: dtval = 6'd2;
	7'd7: dtval = 6'd4;
	7'd8: dtval = 6'd0;
	7'd9: dtval = 6'd0;
	7'd10: dtval = 6'd2;
	7'd11: dtval = 6'd4;
	7'd12: dtval = 6'd0;
	7'd13: dtval = 6'd0;
	7'd14: dtval = 6'd2;
	7'd15: dtval = 6'd4;
	7'd16: dtval = 6'd0;
	7'd17: dtval = 6'd2;
	7'd18: dtval = 6'd4;
	7'd19: dtval = 6'd4;
	7'd20: dtval = 6'd0;
	7'd21: dtval = 6'd2;
	7'd22: dtval = 6'd4;
	7'd23: dtval = 6'd5;
	7'd24: dtval = 6'd0;
	7'd25: dtval = 6'd2;
	7'd26: dtval = 6'd4;
	7'd27: dtval = 6'd5;
	7'd28: dtval = 6'd0;
	7'd29: dtval = 6'd2;
	7'd30: dtval = 6'd4;
	7'd31: dtval = 6'd5;
	7'd32: dtval = 6'd0;
	7'd33: dtval = 6'd2;
	7'd34: dtval = 6'd4;
	7'd35: dtval = 6'd7;
	7'd36: dtval = 6'd0;
	7'd37: dtval = 6'd2;
	7'd38: dtval = 6'd5;
	7'd39: dtval = 6'd7;
	7'd40: dtval = 6'd0;
	7'd41: dtval = 6'd2;
	7'd42: dtval = 6'd5;
	7'd43: dtval = 6'd7;
	7'd44: dtval = 6'd0;
	7'd45: dtval = 6'd2;
	7'd46: dtval = 6'd5;
	7'd47: dtval = 6'd9;
	7'd48: dtval = 6'd0;
	7'd49: dtval = 6'd4;
	7'd50: dtval = 6'd7;
	7'd51: dtval = 6'd9;
	7'd52: dtval = 6'd0;
	7'd53: dtval = 6'd4;
	7'd54: dtval = 6'd7;
	7'd55: dtval = 6'd11;
	7'd56: dtval = 6'd0;
	7'd57: dtval = 6'd4;
	7'd58: dtval = 6'd7;
	7'd59: dtval = 6'd11;
	7'd60: dtval = 6'd0;
	7'd61: dtval = 6'd4;
	7'd62: dtval = 6'd9;
	7'd63: dtval = 6'd13;
	7'd64: dtval = 6'd0;
	7'd65: dtval = 6'd4;
	7'd66: dtval = 6'd9;
	7'd67: dtval = 6'd14;
	7'd68: dtval = 6'd0;
	7'd69: dtval = 6'd5;
	7'd70: dtval = 6'd11;
	7'd71: dtval = 6'd14;
	7'd72: dtval = 6'd0;
	7'd73: dtval = 6'd5;
	7'd74: dtval = 6'd11;
	7'd75: dtval = 6'd16;
	7'd76: dtval = 6'd0;
	7'd77: dtval = 6'd5;
	7'd78: dtval = 6'd13;
	7'd79: dtval = 6'd18;
	7'd80: dtval = 6'd0;
	7'd81: dtval = 6'd7;
	7'd82: dtval = 6'd14;
	7'd83: dtval = 6'd20;
	7'd84: dtval = 6'd0;
	7'd85: dtval = 6'd7;
	7'd86: dtval = 6'd14;
	7'd87: dtval = 6'd22;
	7'd88: dtval = 6'd0;
	7'd89: dtval = 6'd7;
	7'd90: dtval = 6'd16;
	7'd91: dtval = 6'd23;
	7'd92: dtval = 6'd0;
	7'd93: dtval = 6'd9;
	7'd94: dtval = 6'd18;
	7'd95: dtval = 6'd25;
	7'd96: dtval = 6'd0;
	7'd97: dtval = 6'd9;
	7'd98: dtval = 6'd20;
	7'd99: dtval = 6'd29;
	7'd100: dtval = 6'd0;
	7'd101: dtval = 6'd11;
	7'd102: dtval = 6'd22;
	7'd103: dtval = 6'd31;
	7'd104: dtval = 6'd0;
	7'd105: dtval = 6'd11;
	7'd106: dtval = 6'd23;
	7'd107: dtval = 6'd34;
	7'd108: dtval = 6'd0;
	7'd109: dtval = 6'd13;
	7'd110: dtval = 6'd25;
	7'd111: dtval = 6'd36;
	7'd112: dtval = 6'd0;
	7'd113: dtval = 6'd15;
	7'd114: dtval = 6'd29;
	7'd115: dtval = 6'd40;
	7'd116: dtval = 6'd0;
	7'd117: dtval = 6'd15;
	7'd118: dtval = 6'd29;
	7'd119: dtval = 6'd40;
	7'd120: dtval = 6'd0;
	7'd121: dtval = 6'd15;
	7'd122: dtval = 6'd29;
	7'd123: dtval = 6'd40;
	7'd124: dtval = 6'd0;
	7'd125: dtval = 6'd15;
	7'd126: dtval = 6'd29;
	7'd127: dtval = 6'd40;
		endcase
	end
endfunction
wire  [5:0] dtv    = dtval({KCd, Detune[1:0]});
wire [20:0] SFnumD = Detune[2] ? (SFnum - {15'd0, dtv}) : (SFnum + {15'd0, dtv});

wire [4:0] RKS = (KS == 2'b11) ? KCd :
                 (KS == 2'b10) ? {1'b0,  KCd[4:1]} :
                 (KS == 2'b01) ? {2'b00, KCd[4:2]} :
                                 {3'b000, KCd[4:3]};

//----------------------------------------------------------------------------
// Feedback of operator 1 onto itself
//----------------------------------------------------------------------------
// FEEDBACK FROM THE SUM OF THE LAST TWO OUTPUTS. The reference feeds back the
// average of the last two outputs of operator 1 (it is what keeps the loop
// from running away) and reaches 4 pi at FB = 7 for a full-scale operator.
// This took one output only, and since an operator's full scale here is
// +-2^14 (measured through the sine ROMs and sintbl's arithmetic), the loop
// had exactly half the reference's gain at every FB. The sum of the last two
// is twice the average, so with the same shifts as before both are right:
// FB = 7 gives 2^14 * 2 * 4 = 2^17 = two turns = 4 pi. Past 16 bits the value
// wraps, which is harmless: 2^16 here (x32 below) is one full turn of phase.
wire [15:0] FBcur = (channel == 2'b00) ? fbsrc1 :
                    (channel == 2'b01) ? fbsrc2 :
                    (channel == 2'b10) ? fbsrc3 : 16'd0;
wire [15:0] FBprv = (channel == 2'b00) ? fbprv1 :
                    (channel == 2'b01) ? fbprv2 :
                    (channel == 2'b10) ? fbprv3 : 16'd0;
wire signed [16:0] FBsum = $signed(FBcur) + $signed(FBprv);
wire signed [18:0] FBe   = {{2{FBsum[16]}}, FBsum};
wire signed [18:0] FBsh  = (FdBck == 3'b001) ? (FBe >>> 4) :
                           (FdBck == 3'b010) ? (FBe >>> 3) :
                           (FdBck == 3'b011) ? (FBe >>> 2) :
                           (FdBck == 3'b100) ? (FBe >>> 1) :
                           (FdBck == 3'b101) ?  FBe        :
                           (FdBck == 3'b110) ? (FBe <<< 1) :
                           (FdBck == 3'b111) ? (FBe <<< 2) : 19'sd0;
wire [15:0] addfb = FBsh[15:0];

//----------------------------------------------------------------------------
// Envelope state and key of the current operator
//----------------------------------------------------------------------------
wire [2:0] cenvst = (FMSTATE >= FS_C1Oa && FMSTATE <= FS_C3Od) ? envst[opidx] : ES_OFF;

wire [3:0] keyall = (channel == 2'b00) ? KEY1 :
                    (channel == 2'b01) ? KEY2 :
                    (channel == 2'b10) ? KEY3 : 4'h0;
// THE KEY BIT IS TAKEN WITH THE INDEX OF THE OPERATOR BEING WORKED ON, and
// that is right, proved rather than assumed, because it looks wrong at first
// sight and must not be "fixed" again:
//   - the reference stores the parameters of register 0x30+4n into operator
//     T[n], with T = {0,2,1,3} (ym2612.cpp:413), while the key bit i acts on
//     operator i with no table at all (ym2612wave.cpp:876-879, the loop over
//     slotFlags & (1<<i));
//   - here operator k of the working order reads its parameters at offsets
//     0x00, 0x08, 0x04, 0x0C, that is register T[k];
//   - the parameters of register T[k] live, in the reference, in operator
//     T[T[k]], and T swaps only 1 and 2, so T[T[k]] = k.
// Operator k here IS operator k there, so the key bit to use is bit k.
wire keyc = (FMSTATE >= FS_C1Oa && FMSTATE <= FS_C3Od) ? keyall[slot] : 1'b0;

//----------------------------------------------------------------------------
// Tables and multipliers
//----------------------------------------------------------------------------
sintbl sint (.addr(thita[20:5]), .dat(sinthita),
             .mon_cosw(), .mon_sinw(), .mon_cosn(), .mon_sinn(), .clk(clk));

envcont #(.totalwidth(48)) env (
	.KEY(keyc), .AR(AR), .DR(DR), .SL(SLv), .RR(RR), .SR(SR), .RKS(RKS),
	.CURSTATE(cenvst), .NXTSTATE(nenvst),
	.CURLEVEL(elevrd), .NXTLEVEL(elevwd), .EGGAIN(eggain),
	.clk(clk), .GAINPH(INTST == IS_CALCTL), .GAINLEVEL(elevwd_r));

// THE GAIN OF THE OPERATOR goes into eggain_r during IS_CALCTL, at every clock
// of it: envcont works it out from the level and the state stored at the end
// of IS_CALCENV, and it is right from the second clock. tlm multiplies at
// every clock and its product is taken at the END of IS_CALCTL (toutc into
// toutx*), so eggain_r must hold this operator's gain at least two clocks
// before that edge; IS_CALCTL lasts one sft period, 6 or 7 clocks (4 would be
// enough). It used to be loaded at that very edge, after tlm had multiplied by
// the gain still there: every operator came out with the envelope of the
// operator before it.
always @(posedge clk or negedge rstn) begin
	if(!rstn) eggain_r <= 16'd0;
	else if(INITDONE && INTST == IS_CALCTL) eggain_r <= eggain;
end

TLtbl TLC (.address(TL), .clock(clk), .q(TLval));

muls16xu16 envm (.ins(sinthita), .inu(TLlevel),      .q(envsin), .clk(clk));
muls16xu16 tlm  (.ins(envsin),   .inu(eggain_r),      .q(toutc),  .clk(clk));

assign sndL      = fm_smixL;
assign sndR      = fm_smixR;
assign CPU_RWAIT = (CPU_RADR == rdaddrx) ? 1'b0 : 1'b1;

endmodule
