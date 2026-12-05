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
//  sprite_engine -- the FM Towns sprite drawing engine (sprite.cpp, Render)
//
//  A frame: at the VSYNC edge with SPEN the pages are swapped, the back page
//  is cleared to 0x8000 (transparent for the mixer), then the sprites from
//  firstidx to 1023 are drawn, 16x16 each, rotated/flipped/halved as the
//  attribute says, 16-colour (palette in the sprite RAM) or 32768-colour.
//
//  THE PACE IS THE ONE OF THE MACHINE. The real hardware clears the page in
//  32 us and then takes, for every index from the first one to 1023, drawn or
//  not, 57 us with the FAST lamp on and 73 us with it off (Tsugaru
//  sprite.h:24-27, busy time sprite.cpp:336, AdjustMachineSpeedForMemoryWait
//  townsio.cpp:350-362). BUSY (0x44C bit 1) lasts that long, and the next page
//  swap is the first VSYNC edge after it (sprite.cpp:343-357).
//  The software is built on it. Truxton II (TJO.EXP) waits for BUSY to clear,
//  writes the sprite table and queues its background scroll for the VSYNC
//  handler with a delay of 2 VSYNCs, or of 3 when it draws 206 sprites or
//  more, in which case it also pads the table with 40 more: at 73 us that
//  keeps BUSY past the frame, the swap skips a VSYNC and sprites and
//  background come out together three frames on. This engine was busy for a
//  few milliseconds and swapped on every VSYNC: in the busy scenes the sprites
//  came out one frame before the background while it scrolled.
//  An index is read no earlier than the machine reads it, and the hardware
//  offset is taken when the index is read.
//
//  The drawing is done one DESTINATION ROW at a time: the 16 pattern pixels
//  that land on the same VRAM line go into a 16-word row buffer with a mask of
//  the opaque ones, then the visible span of the row is written to the SDRAM
//  as ONE burst; the words of the burst that are transparent go out with the
//  byte selects off (sdrc_towns2 samples SUBBSEL and SUBWDAT per word, the word
//  index is SUBBNUM).
//
//  The pattern of a sprite (and its palette, in 16 colours) is loaded once
//  into a local buffer, and the pixels are then taken one per clock. Before,
//  every pixel was two reads of the sprite RAM with their latency, about
//  32 us a sprite, and with the waits for the SDRAM a busy frame could fall
//  behind the pace of the machine.
//
//  The pixel order inside a row and the order of the rows keep the "last
//  write wins" result of the reference for the half-size cases (two pattern
//  pixels on the same destination pixel).
//============================================================================
module sprite_engine #(
	parameter int ADRWIDTH = 24,
	parameter int CLKKHZ   = 75000     // clk (ramclk) in kHz: the machine's times are counted in it
)(
	// sprite registers
	input                    spen,      // enable (CONTROL1 bit 7)
	input              [9:0] firstidx,  // first sprite index
	input              [8:0] hofs,
	input              [8:0] vofs,

	input                    vsync,     // video domain, only the edge is used
	input                    fastmode,  // FAST lamp (0x5EC bit 0): the time of an index

	// index port of PATRAM
	output             [9:0] si_index,
	input             [15:0] si_posX,
	input             [15:0] si_posY,
	input             [15:0] si_attr,
	input             [15:0] si_ctable,

	// pattern/palette port of PATRAM: dword address, 32-bit data
	output            [14:0] sp_paddr,
	input             [31:0] sp_pdat,

	// SUB port of sdrc_towns2
	output reg [ADRWIDTH-1:0] sub_addr,
	output            [15:0]  sub_wdat,
	output             [1:0]  sub_bsel,
	output reg         [8:0]  sub_blen,
	output reg                sub_wr,
	input                     sub_done,
	input              [8:0]  sub_bnum,  // index of the word being written in the burst (SUBBNUM)

	output                    busy,
	output                    rpage,   // page being drawn (back buffer)
	output                    dpage,   // page shown = NOT rpage

	input                     clk,     // ramclk
	input                     rstn
);

// base of the sprite layer VRAM, in words (RAM_VRAM1 of mem_addr_pkg)
localparam [ADRWIDTH-1:0] VRAM_SPR_BASE = {{(ADRWIDTH-21){1'b0}}, 21'h120000};
localparam [ADRWIDTH-1:0] PAGE_WORDS    = {{(ADRWIDTH-17){1'b0}}, 17'h10000};

// the machine's times in clocks: SPRITE_SCREEN_CLEAR_TIME = 32000 ns,
// SPRITE_ONE_TRANSFER_TIME_FASTMODE = 57000 ns, SPRITE_ONE_TRANSFER_TIME =
// 73000 ns (Tsugaru sprite.h:24-27). us * kHz / 1000 = cycles: at 66667 kHz
// 2133, 3800 and 4866 (31,995 / 57,0 / 72,99 us); they were 2400, 4275 and
// 5475 at 75 MHz. The longest frame, 1024 indices at 73 us after the clear,
// is 4.984.917 cycles: 23 bits hold it.
localparam [22:0] CLEAR_CYC = 23'(32 * CLKKHZ / 1000);
localparam [22:0] XFER_FAST = 23'(57 * CLKKHZ / 1000);
localparam [22:0] XFER_SLOW = 23'(73 * CLKKHZ / 1000);

localparam [4:0] ST_IDLE      = 5'd0,
                 ST_CLR_SET   = 5'd1,
                 ST_CLR_WAIT  = 5'd2,
                 ST_IDX_SET   = 5'd3,
                 ST_IDX_WAIT  = 5'd4,
                 ST_IDX_LAT   = 5'd5,
                 ST_IDX_DEC   = 5'd6,
                 ST_LOAD      = 5'd7,
                 ST_ROW_INIT  = 5'd8,
                 ST_PX        = 5'd9,
                 ST_PX_DRAIN  = 5'd10,
                 ST_ROW_MASK  = 5'd11,
                 ST_ROW_ENC   = 5'd12,
                 ST_ROW_WRITE = 5'd13,
                 ST_ROW_WAIT  = 5'd14,
                 ST_ROW_NEXT  = 5'd15;

reg  [4:0] state;
reg        vs_meta, vs_sync, vs_d;
reg  [8:0] hofs_m, hofs_q, vofs_m, vofs_q;   // hardware offsets, taken into this clock
reg        fm_m, fm_q;  // FAST lamp, taken into this clock
reg [22:0] xfer_s;      // time of one index in this frame, taken at the page swap
reg [10:0] curidx;      // 0..1024, 1024 = done
reg [22:0] tcount;      // clocks since the page swap
reg [22:0] due;         // when the machine reads index curidx; past 1023, when its BUSY ends
reg  [8:0] dstX, dstY;
reg [15:0] palinfo;
reg  [9:0] patidx;
reg  [2:0] rot;
reg        sux, suy, cten;
reg  [7:0] spys;
reg  [4:0] outer, inner;   // pattern coordinates: rows of the destination (outer) and pixels along it (inner)
reg  [8:0] sy;             // destination line of the current row
reg        rendpage;
reg        busy_i;
reg [12:0] clrpos;      // 16-word pieces of the page: line clrpos[11:4], piece clrpos[3:0]; 4096 = done
reg [14:0] sp_paddr_i;

// the row buffer: word k is the destination pixel x = dstX + k
reg [15:0] rowbuf [0:15];
reg [15:0] rowmask;
reg  [3:0] boff;        // buffer index of the first visible word
reg  [8:0] bstart;      // destination x of that word
reg [15:0] vism;        // mask of the visible words, bit j = buffer index boff + j
reg  [3:0] bfirst, blast;
reg  [3:0] bidx_base;   // buffer index of word 0 of the burst

// local copy of the sprite: pattern (32 dwords in 16 colours, 128 in 32768
// colours) and, in 16 colours, its palette (8 dwords, 16 colours)
reg [31:0] pcache [0:127];
reg [31:0] pc_q;            // pattern dword of the pixel of stage A, read for stage B
reg [31:0] palc [0:7];
reg  [7:0] ld_n;            // next item to request
reg  [7:0] ld_last;         // last item: 39 (8 palette + 32 pattern) or 127
reg        ld_v1, ld_v2;    // an item requested one / two clocks ago
reg  [7:0] ld_k1, ld_k2;
// pixel pipeline: stage B, one clock after stage A
reg        b_v;
reg  [3:0] b_dx;
reg  [2:0] b_sel;           // {patX[2:1], patX[0]}: byte lane and nibble (16 colours), half word (32768)

assign si_index = curidx[9:0];
assign sp_paddr = sp_paddr_i;
assign busy     = busy_i;
assign rpage    = rendpage;
assign dpage    = ~rendpage;	// DisplayPage() = !PAGE(), sprite.h:127

// pattern coordinates and destination offsets from the rotation (transform(), sprite.cpp:228-267):
//   rot 0..3: patY is the destination row, patX runs along it; rot 4..7: patX is the row, patY runs along it
//   dx = rot[1] ? 15 - along : along;  dy = rot[0] ? 15 - row : row;  halved by SUX / SUY
// The pixels that land on one destination row are visited in the order of the
// reference (patY outer, patX inner), so that the last opaque one wins as there.
// With rot 4..7 and SUY two pattern columns (2a, 2a+1) land on the same row: the
// row is then walked in 32 steps, patY outer and the two columns inner.
wire       pair    = rot[2] & suy;
wire [4:0] along   = pair ? {1'b0, inner[4:1]} : inner;                 // coordinate that runs along the destination row
wire [4:0] patX    = rot[2] ? (pair ? {outer[4:1], inner[0]} : outer) : inner;
wire [4:0] patY    = rot[2] ? along : outer;
wire [4:0] rowc    = rot[2] ? patX : outer;                              // coordinate that sets the destination row
wire [4:0] dx_full = rot[1] ? (5'd15 - along) : along;
wire [3:0] dx      = sux ? dx_full[4:1] : dx_full[3:0];
wire [4:0] dy_full = rot[0] ? (5'd15 - rowc) : rowc;
wire [4:0] dy      = suy ? {1'b0, dy_full[4:1]} : dy_full;
wire [4:0] inner_last = pair ? 5'd31 : 5'd15;
wire [4:0] outer_last = pair ? 5'd14 : 5'd15;
wire [4:0] outer_step = pair ? 5'd2  : 5'd1;

// data of the burst: the clear writes 0x8000 on every word, a row writes the
// buffer word selected by the burst index, transparent words with no byte enabled
wire       clearing = (state == ST_CLR_SET) || (state == ST_CLR_WAIT);
wire [3:0] bidx     = bidx_base + sub_bnum[3:0];
assign sub_wdat = clearing ? 16'h8000 : rowbuf[bidx];
assign sub_bsel = clearing ? 2'b11    : (rowmask[bidx] ? 2'b11 : 2'b00);

//----------------------------------------------------------------------------
// Loading of the local copy. The addresses are the ones the pixel path used:
//   16 colours:  pattern byte (patidx<<7) + (patY<<3) + (patX>>1): dword (patidx<<5) + patY*2 + patX[3]
//                palette byte (paletteIndex<<5) + (colour<<1):      dword (paletteIndex<<3) + colour[3:1]
//   32768:       pattern byte ((patidx&~3)<<7) + (patY<<5) + (patX<<1): dword (patidx[9:2]<<7) + patY*8 + patX[3:1]
// Items 0..7 are the palette in 16 colours, the pattern follows.
// PATRAM registers the address on this clock: the address set here on clock c
// is taken by PATRAM at the end of c+1 and its data is on sp_pdat during c+2
// (the pixel path read it on c+3, with the address held).
//----------------------------------------------------------------------------
wire [14:0] palbase = {palinfo[11:0], 3'b000};
wire [14:0] patbase = cten ? {patidx, 5'b00000} : {patidx[9:2], 7'b0000000};
wire  [7:0] ld_pk   = cten ? (ld_n - 8'd8) : ld_n;                 // pattern dword of item ld_n
wire [14:0] ld_addr = (cten && ld_n < 8'd8) ? (palbase + {12'd0, ld_n[2:0]})
                                            : (patbase + {8'd0, ld_pk[6:0]});
wire  [7:0] ld_k2p  = ld_k2 - 8'd8;
wire        pc_we   = ld_v2 && !(cten && ld_k2 < 8'd8);
wire  [6:0] pc_wa   = cten ? ld_k2p[6:0] : ld_k2[6:0];
wire  [6:0] pc_raddr = cten ? {2'b00, patY[3:0], patX[3]} : {patY[3:0], patX[3:1]};

always @(posedge clk) begin
	if(pc_we) pcache[pc_wa] <= sp_pdat;
	if(ld_v2 && cten && ld_k2 < 8'd8) palc[ld_k2[2:0]] <= sp_pdat;
	pc_q <= pcache[pc_raddr];	// stage A: the dword of the pixel (patX, patY) of this clock
end

// stage B: the pixel from the dword read for it
wire  [7:0] b_byte  = (b_sel[2:1] == 2'd0) ? pc_q[7:0]   :
                      (b_sel[2:1] == 2'd1) ? pc_q[15:8]  :
                      (b_sel[2:1] == 2'd2) ? pc_q[23:16] : pc_q[31:24];
wire  [3:0] b_pix4  = b_sel[0] ? b_byte[7:4] : b_byte[3:0];          // the low nibble is the even pixel
wire [31:0] b_pald  = palc[b_pix4[3:1]];
wire [15:0] b_pal   = b_pix4[0] ? b_pald[31:16] : b_pald[15:0];
wire [15:0] b_pix16 = b_sel[0] ? pc_q[31:16] : pc_q[15:0];

//----------------------------------------------------------------------------
// VSYNC and the hardware offsets in the ramclk domain
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		vs_meta <= 1'b0; vs_sync <= 1'b0; vs_d <= 1'b0;
		hofs_m <= 9'd0; hofs_q <= 9'd0; vofs_m <= 9'd0; vofs_q <= 9'd0;
		fm_m <= 1'b0; fm_q <= 1'b0;
	end
	else begin
		vs_meta <= vsync; vs_sync <= vs_meta; vs_d <= vs_sync;
		hofs_m <= hofs;   hofs_q <= hofs_m;
		vofs_m <= vofs;   vofs_q <= vofs_m;
		fm_m   <= fastmode; fm_q <= fm_m;
	end
end

//----------------------------------------------------------------------------
// Drawing machine
//----------------------------------------------------------------------------
reg  [8:0] syv;
reg [ADRWIDTH-1:0] widx;
reg  [3:0] boff_v;
reg  [4:0] vlen_v;
reg [15:0] lenmask_v;
integer k;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		state      <= ST_IDLE;
		curidx     <= 11'd0;
		tcount     <= 23'd0;
		due        <= 23'd0;
		xfer_s     <= XFER_FAST;
		outer      <= 5'd0;
		inner      <= 5'd0;
		sub_wr     <= 1'b0;
		busy_i     <= 1'b0;
		rendpage   <= 1'b0;
		sp_paddr_i <= 15'd0;
		sub_addr   <= '0;
		sub_blen   <= 9'd1;
		clrpos     <= 13'd0;
		dstX <= 9'd0; dstY <= 9'd0; palinfo <= 16'd0; patidx <= 10'd0;
		rot <= 3'd0; sux <= 1'b0; suy <= 1'b0; cten <= 1'b0; spys <= 8'd0;
		sy <= 9'd0;
		rowmask <= 16'd0; boff <= 4'd0; bstart <= 9'd0; vism <= 16'd0;
		bfirst <= 4'd0; blast <= 4'd0; bidx_base <= 4'd0;
		ld_n <= 8'd0; ld_last <= 8'd0;
		ld_v1 <= 1'b0; ld_v2 <= 1'b0; ld_k1 <= 8'd0; ld_k2 <= 8'd0;
		b_v <= 1'b0; b_dx <= 4'd0; b_sel <= 3'd0;
	end
	else begin
		sub_wr <= 1'b0;	// one-cycle pulse
		if(tcount != 23'h7FFFFF) tcount <= tcount + 23'd1;

		// loading pipeline: the item requested now is written two clocks later
		ld_v1 <= (state == ST_LOAD) && (ld_n <= ld_last);
		ld_k1 <= ld_n;
		ld_v2 <= ld_v1;
		ld_k2 <= ld_k1;

		b_v <= 1'b0;

		case(state)
		//--------------------------------------------------------------------
		ST_IDLE: begin
			busy_i <= 1'b0;
			if(vs_sync && !vs_d && spen) begin
				// VSYNC edge with SPEN: new frame, swap the pages
				// (Tsugaru RunScheduledTask: state.page = 1 - state.page)
				rendpage <= ~rendpage;
				curidx   <= {1'b0, firstidx};
				tcount   <= 23'd0;
				due      <= CLEAR_CYC;	// the first index is read when the machine has cleared the page
				xfer_s   <= fm_q ? XFER_FAST : XFER_SLOW;	// the time Tsugaru takes when it schedules the frame
				clrpos   <= 13'd0;
				busy_i   <= 1'b1;
				state    <= ST_CLR_SET;
			end
		end
		//-------------------- clearing of the back buffer -------------------
		// Cleared to 0x8000, not to zero: the mixer of tvideo takes a pixel of
		// the sprite layer as transparent only when bit 15 is set.
		//
		// IN BURSTS OF 16 WORDS, the length of a row burst, not 256. The clear
		// starts at the VSYNC edge, the instant the CPU enters the VSYNC
		// interrupt, and the software writes the background scroll (FA0/HAJ0)
		// there: Truxton II from its handler at 5300:0946, reached through
		// RUN386 and the BIOS. videocont takes the scroll and the sprite page
		// together at the first fetch of the frame (1.056 ms after the edge in
		// Truxton's mode), so the scroll has to be written by then or the
		// background comes out one frame after the sprites. An access of the
		// CPU waits for the SUB burst in progress (sdrc serves its ports by
		// priority, the bus before SUB), and every data access of that path
		// goes to the SDRAM (the BIOS window is not cached):
		// with 256-word bursts (262 clocks each, the clear
		// lasting about 1 ms) the CPU made one access every ~3.5 us through the
		// whole window and the scroll landed after the first fetch. With 16-word
		// bursts (about 24 clocks) it waits at most one of them per access. On
		// the machine the sprite controller clears its own VRAM and never holds
		// the CPU: the handler writes the scroll 21 us after the edge.
		// The longest non-video job on the SDRAM stays a 16-word burst, as the
		// rows already are, so the video fetch waits no longer than before.
		ST_CLR_SET: begin
			if(clrpos[12]) state <= ST_IDX_SET;
			else begin
				widx = VRAM_SPR_BASE + {{(ADRWIDTH-16){1'b0}}, clrpos[11:0], 4'd0};	// line*256 + piece*16
				if(rendpage) widx = widx + PAGE_WORDS;
				sub_addr <= widx;
				sub_blen <= 9'd16;
				sub_wr   <= 1'b1;
				state    <= ST_CLR_WAIT;
			end
		end
		ST_CLR_WAIT: if(sub_done) begin clrpos <= clrpos + 13'd1; state <= ST_CLR_SET; end
		//---------------------- loading of the entry ------------------------
		// An index is read no earlier than the machine reads it; past the last
		// index the engine stays busy until the machine's busy time is over.
		ST_IDX_SET: begin
			if(tcount >= due) begin
				if(curidx >= 11'd1024) begin state <= ST_IDLE; busy_i <= 1'b0; end
				else                        state <= ST_IDX_WAIT;	// latency of the index port
			end
		end
		ST_IDX_WAIT: state <= ST_IDX_LAT;
		ST_IDX_LAT:  state <= ST_IDX_DEC;
		ST_IDX_DEC: begin
			if(si_ctable[13]) begin	// PALETTE_DISP = 0x2000, active low: skip
				curidx <= curidx + 11'd1;
				due    <= due + xfer_s;
				state  <= ST_IDX_SET;
			end
			else begin
				if(si_attr[15]) begin	// ATTR_OFFS: the offset as it is when the index is read
					dstX <= si_posX[8:0] + hofs_q;
					dstY <= si_posY[8:0] + vofs_q;
				end
				else begin
					dstX <= si_posX[8:0];
					dstY <= si_posY[8:0];
				end
				palinfo <= si_ctable;
				patidx  <= si_attr[9:0];    // ATTR_PAT
				rot     <= si_attr[14:12];  // ATTR_ROT >> 12
				sux     <= si_attr[10];     // ATTR_SUX
				suy     <= si_attr[11];     // ATTR_SUY
				cten    <= si_ctable[15];   // PALETTE_CTEN
				spys    <= si_ctable[14] ? 8'h80 : 8'h00;	// PALETTE_SPYS
				outer   <= 5'd0;
				inner   <= 5'd0;
				ld_n    <= 8'd0;
				ld_last <= si_ctable[15] ? 8'd39 : 8'd127;
				state   <= ST_LOAD;
			end
		end
		//------------------ local copy of pattern and palette ---------------
		ST_LOAD: begin
			if(ld_n <= ld_last) begin
				sp_paddr_i <= ld_addr;
				ld_n       <= ld_n + 8'd1;
			end
			else if(!ld_v1 && !ld_v2) state <= ST_ROW_INIT;	// the last item is written
		end
		//------------------------ one destination row -----------------------
		ST_ROW_INIT: begin
			syv = dstY + {4'd0, dy};	// the 9 bits do the &0x1ff
			sy      <= syv;
			rowmask <= 16'd0;
			inner   <= 5'd0;
			// clip: 2 <= sy < 256; a row outside the screen is skipped whole
			if(!syv[8] && syv >= 9'd2) state <= ST_PX;
			else                       state <= ST_ROW_NEXT;
		end
		// stage A: one pixel per clock, in the order of the reference; its
		// dword is read from the local copy (pc_q) and stage B, one clock
		// later, puts it in the row buffer
		ST_PX: begin
			b_v   <= 1'b1;
			b_dx  <= dx;
			b_sel <= {patX[2:1], patX[0]};
			if(inner == inner_last) state <= ST_PX_DRAIN;
			else                    inner <= inner + 5'd1;
		end
		ST_PX_DRAIN: state <= ST_ROW_MASK;	// stage B of the last pixel of the row
		//----------------------- the burst of the row -----------------------
		// buffer word k is the destination pixel (dstX + k) & 0x1ff, visible when < 256:
		//   dstX < 256:  words 0 .. min(15, 255 - dstX) from x = dstX
		//   dstX >= 497: words 512-dstX .. 15 wrap to x = 0 .. dstX-497
		//   otherwise nothing is visible
		ST_ROW_MASK: begin
			if(!dstX[8]) begin
				boff_v = 4'd0;
				vlen_v = (dstX <= 9'd240) ? 5'd16 : (5'd0 - dstX[4:0]);	// 256 - dstX, 1..15
				bstart <= dstX;
			end
			else begin
				boff_v = 4'd0 - dstX[3:0];	// 512 - dstX, 1..15 when dstX >= 497
				vlen_v = (dstX >= 9'd497) ? (5'd16 - {1'b0, boff_v}) : 5'd0;
				bstart <= 9'd0;
			end
			lenmask_v = (vlen_v >= 5'd16) ? 16'hFFFF : ((16'd1 << vlen_v) - 16'd1);
			boff <= boff_v;
			vism <= (rowmask >> boff_v) & lenmask_v;
			state <= ST_ROW_ENC;
		end
		ST_ROW_ENC: begin
			if(vism == 16'd0) state <= ST_ROW_NEXT;	// nothing opaque on the screen
			else begin
				for(k = 15; k >= 0; k = k - 1) if(vism[k]) bfirst <= k[3:0];	// lowest set bit
				for(k = 0; k <= 15; k = k + 1) if(vism[k]) blast  <= k[3:0];	// highest set bit
				state <= ST_ROW_WRITE;
			end
		end
		ST_ROW_WRITE: begin
			widx = VRAM_SPR_BASE
			     + {{(ADRWIDTH-17){1'b0}}, 1'b0, sy[7:0], 8'd0}                    // sy*256
			     + {{(ADRWIDTH-9){1'b0}},  bstart[7:0] + {4'd0, bfirst}};           // first visible opaque word
			if(rendpage) widx = widx + PAGE_WORDS;
			sub_addr  <= widx;
			sub_blen  <= {4'd0, blast - bfirst} + 9'd1;
			bidx_base <= boff + bfirst;
			sub_wr    <= 1'b1;
			state     <= ST_ROW_WAIT;
		end
		ST_ROW_WAIT: if(sub_done) state <= ST_ROW_NEXT;
		ST_ROW_NEXT: begin
			inner <= 5'd0;
			if(outer == outer_last) begin
				curidx <= curidx + 11'd1;
				due    <= due + xfer_s;
				state  <= ST_IDX_SET;
			end
			else begin outer <= outer + outer_step; state <= ST_ROW_INIT; end
		end
		default: state <= ST_IDLE;
		endcase

		// stage B: the pixel of the dword read on the previous clock
		if(b_v) begin
			if(cten) begin
				if(b_pix4 != 4'd0) begin	// nibble zero = transparent
					// the high byte is masked to 0x7f and or-ed with spys (sprite.cpp:292)
					rowbuf[b_dx]  <= {(b_pal[15:8] & 8'h7f) | spys, b_pal[7:0]};
					rowmask[b_dx] <= 1'b1;
				end
			end
			else if(!b_pix16[15]) begin	// bit 15 = transparent
				rowbuf[b_dx]  <= {b_pix16[15:8] | spys, b_pix16[7:0]};
				rowmask[b_dx] <= 1'b1;
			end
		end
	end
end

endmodule
