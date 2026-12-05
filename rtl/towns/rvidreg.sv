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
//  FMR video registers: 0xCFF80-0xCFF86 in memory, 0xFF80-0xFF86 in I/O.
//
//  From the original VHDL, same ports.
//
//  Compared with Tsugaru (memaccess.cpp:166-195 read, 363-387 write;
//  physmem.cpp:108-116 and 241-242 for the I/O ports; crtc.cpp:775-796) and
//  with MAME (fmtowns_v.cpp, towns_video_cff80_r/_w).
//
//  0xCFF81 FMR VRAM mask: bits 3:0 planes written, bits 7:6 plane read. It
//      matches (Tsugaru FMRVRAMMask, shift = (mask>>6)&3).
//  0xCFF82 display mode: bits 5 and 2:0 visible planes, bit 4 page.
//      Tsugaru: disp = ((data>>2)&8) | (data&7), page = (data>>4)&1. It
//      matches.
//  0xCFF83 FMR page of the CPU: bit 4. It matches.
//  0xCFF84 always zero ("Always zero in FM TOWNS"). It matches.
//  0xCFF86 syncs: 0x10 | VSYNC 0x04 | HSYNC 0x80. It matches.
//
//  ----------------------------------------------------------------------
//  THREE DEFECTS FIXED
//
//  1) RESET VALUES. The original cleared mask and visible planes. Tsugaru
//     after reset has, quoting the databook:
//         FMRVRAMMask=0x0F; // [2] pp.159          (physmem.cpp:43)
//         FMRGVRAMDisplayPlanes=0x0F;              (crtc.cpp:237)
//     that is four planes written and four planes visible. With zeros, in FMR
//     mode nothing was written and nothing seen until the software programmed
//     the two registers again. MAME sets the mask to zero in video_start, but
//     with no source: the one with the databook counts. Now after reset
//     0xCFF81 = 0x0F and 0xCFF82 = 0x27 (bits 5 and 2:0, the four planes).
//
//  2) READ BACK OF 0xCFF83 / 0xFF83. It returned bits 4:3; Tsugaru and MAME
//     return only bit 4 (0x10 or 0), the only one that has an effect:
//         return (0==FMRVRAMWriteOffset) ? 0 : 0x10;   (memaccess.cpp:172-180)
//         if(m_video.towns_vram_page_sel != 0) return 0x10; else return 0x00;
//     Bit 3 stays stored because the port rvid_cpupage has two bits.
//
//  3) READ BACK OF 0xCFF82 / 0xFF82. It returned zero. MAME returns what was
//     written in the bits of the planes and of the page:
//         return m_video.towns_display_plane | m_video.towns_display_page_sel;
//     with display_plane = data & 0x27 and page_sel = data & 0x10, that is
//     data & 0x37. Tsugaru has no read case here (it falls to the final
//     0xFF), so the explicit implementation is MAME's.
//  ----------------------------------------------------------------------
//
//  LEFT AS IT WAS, because the two references do not agree:
//  - 0xCFF80 / 0xFF80: bits 5 and 3 are stored and read back. Tsugaru treats
//    it as a dummy register ("Called Dummy [2] pp.22, pp.158"), MAME as a full
//    register.
//  - 0xCFF81 / 0xFF81 on read: bits 5:4 return zero, as MAME; Tsugaru reads
//    back the whole byte.
//
//  The outputs rvid_curslsb, rvid_width and rvid_MI of the original are gone:
//  its top did not connect them.
//============================================================================

module rvidreg
(
	input             mcs,
	input             maddr,
	input       [3:0] mbsel,
	input             mrd,
	input             mwr,
	output reg [31:0] mrdat,
	input      [31:0] mwdat,
	output reg        mrval,

	input             iocs,
	input       [2:0] ioaddr,
	input             iord,
	input             iowr,
	output      [7:0] iordat,
	input       [7:0] iowdat,
	output            iodoe,

	output      [3:0] rvid_dispen,
	output      [1:0] rvid_disppage,

	output      [3:0] rvid_wrsel,
	output      [1:0] rvid_rdsel,
	output      [1:0] rvid_cpupage,

	input             hsync,
	input             vsync,

	input             clk,
	input             rstn
);

reg       cursorlsb;   // 0xCFF80 bit 5
reg       twidth;      // 0xCFF80 bit 3
reg [1:0] rdsel;       // 0xCFF81 bit 7:6
reg [3:0] wrsel;       // 0xCFF81 bit 3:0
reg [7:0] dmode;       // 0xCFF82
reg [1:0] cpupage;     // 0xCFF83 bit 4:3

reg shsync;
reg svsync;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		cursorlsb <= 1'b0;
		twidth    <= 1'b0;
		rdsel     <= 2'b00;
		wrsel     <= 4'hF;     // FMRVRAMMask = 0x0F
		dmode     <= 8'h27;    // FMRGVRAMDisplayPlanes = 0x0F, page 0
		cpupage   <= 2'b00;
	end
	else begin
		if(mcs && mwr && !maddr) begin
			if(mbsel[0]) begin
				cursorlsb <= mwdat[5];
				twidth    <= mwdat[3];
			end
			if(mbsel[1]) begin
				rdsel <= mwdat[15:14];
				wrsel <= mwdat[11:8];
			end
			if(mbsel[2]) dmode   <= mwdat[23:16];
			if(mbsel[3]) cpupage <= mwdat[28:27];
		end
		if(iocs && iowr) begin
			case(ioaddr)
				3'd0: begin
					cursorlsb <= iowdat[5];
					twidth    <= iowdat[3];
				end
				3'd1: begin
					rdsel <= iowdat[7:6];
					wrsel <= iowdat[3:0];
				end
				3'd2: dmode   <= iowdat;
				3'd3: cpupage <= iowdat[4:3];
				default: ;
			endcase
		end
	end
end

always @(posedge clk) begin
	shsync <= hsync;
	svsync <= vsync;
end

// the bytes as the CPU reads them
wire [7:0] r80 = {2'b00, cursorlsb, 1'b0, twidth, 3'b000};
wire [7:0] r81 = {rdsel, 2'b00, wrsel};
wire [7:0] r82 = dmode & 8'h37;
wire [7:0] r83 = {3'b000, cpupage[1], 4'b0000};
wire [7:0] r86 = {shsync, 2'b00, 1'b1, 1'b0, svsync, 2'b00};

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		mrval <= 1'b0;
		mrdat <= 32'h00000000;
	end
	else begin
		mrval <= 1'b0;
		mrdat <= 32'h00000000;
		if(mcs && mrd) begin
			mrdat <= maddr ? {8'h00, r86, 16'h0000} : {r83, r82, r81, r80};
			mrval <= 1'b1;
		end
	end
end

assign iordat = (ioaddr == 3'd0) ? r80 :
                (ioaddr == 3'd1) ? r81 :
                (ioaddr == 3'd2) ? r82 :
                (ioaddr == 3'd3) ? r83 :
                (ioaddr == 3'd6) ? r86 : 8'h00;
assign iodoe  = iocs & iord;

assign rvid_dispen   = {dmode[5], dmode[2:0]};
assign rvid_disppage = dmode[4:3];
assign rvid_wrsel    = wrsel;
assign rvid_rdsel    = rdsel;
assign rvid_cpupage  = cpupage;

endmodule
