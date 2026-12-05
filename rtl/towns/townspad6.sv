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
//  6-button pad: from the physical pad (buttons active low) to the six pins of
//  the joystick port, according to the COM output.
//
//  From the original VHDL, same ports.
//
//  Compared with the reference, gameport.cpp:477-539 (GAMEPAD_6BTN):
//      COM low:  bit 0 up, 1 down, 2 left, 3 right, 4 A, 5 B;
//                START turns on bits 3:2, SELECT bits 1:0.
//      COM high: bit 0 Z, 1 Y, 2 X, 3 C, 4 A, 5 B.
//  Here, active low: with COM low pin1 = Un & seln, pin2 = Dn & seln,
//  pin3 = Ln & runn, pin4 = Rn & runn; with COM high pin1..4 = Z, Y, X, C;
//  pin6 = A and pin7 = B always. It matches.
//
//  The standard 2-button pad is this same module with COM held low: the top
//  passes COM only when the OSD says 6 buttons or CPSF (TOWNSMiSTer.sv,
//  pad6comA/B).
//
//  CAPCOM CPSF (cpsf = 1): the CPS Fighter joystick, the pad types 1 and 2 of
//  Super Street Fighter II (its own key configuration). Tsugaru
//  gameport.cpp:413-475 (CAPCOMCPSF):
//      COM low:  bit 0 up, 1 down, 2 left, 3 right, 4 A, 5 B;
//      COM high: bit 0 R, 1 Y, 2 X, 3 SELECT, 4 L, 5 START.
//  START and SELECT are buttons of their own, not direction combinations.
//  The physical buttons are taken in the order Tsugaru takes them
//  (fssimplewindow_connection.cpp:860-901: buttons 0..7 -> A, B, X, Y, L, R,
//  START, SELECT; the same buttons are A, B, C, X, Y, Z, START, SELECT of the
//  6-button pad), which is the order of the MiSTer button names of the core
//  ("J,A,B,C,X,Y,Z,Run,Select"): A -> A, B -> B, C -> X, X -> Y, Y -> L,
//  Z -> R, Run -> START, Select -> SELECT. The trigger mask of bits 4 and 5
//  (data &= 0xCF|(TRIG<<4)) is applied by padio, as for the other pads.
//============================================================================

module townspad6
(
	input  Un,
	input  Dn,
	input  Ln,
	input  Rn,
	input  An,
	input  Bn,
	input  Cn,
	input  Xn,
	input  Yn,
	input  Zn,
	input  seln,
	input  runn,

	input  com,
	input  cpsf,
	output pin1,
	output pin2,
	output pin3,
	output pin4,
	output pin6,
	output pin7
);

// CPSF, active low: COM low = directions, A, B; COM high = R, Y, X, SELECT,
// L, START (with A = An, B = Bn, X = Cn, Y = Xn, L = Yn, R = Zn).
wire c1 = com ? Zn   : Un;
wire c2 = com ? Xn   : Dn;
wire c3 = com ? Cn   : Ln;
wire c4 = com ? seln : Rn;
wire c6 = com ? Yn   : An;
wire c7 = com ? runn : Bn;

assign pin1 = cpsf ? c1 : com ? Zn : (Un & seln);
assign pin2 = cpsf ? c2 : com ? Yn : (Dn & seln);
assign pin3 = cpsf ? c3 : com ? Xn : (Ln & runn);
assign pin4 = cpsf ? c4 : com ? Cn : (Rn & runn);
assign pin6 = cpsf ? c6 : An;
assign pin7 = cpsf ? c7 : Bn;

endmodule
