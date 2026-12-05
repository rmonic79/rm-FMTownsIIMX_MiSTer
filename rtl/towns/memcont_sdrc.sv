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

// memcont_sdrc -- the bus side of the original memory controller (memcont)
// on a port of sdrc.
//
// The original memcont joined the system bus to the CPU port of its SDRAM
// controller (SDRAMC) across two clocks: it took a transaction on the bus,
// turned it into a job of halfwords and gave the data back, with a handshake
// between its two sides. With one clock for the system and the memory, and
// sdrc in place of SDRAMC, the job and the handshake were cycles lost at
// every access.
//
// This module keeps the bus side of the original memcont as it was: the same
// states, and the same answers in the same cycles as memorymap, the DMA,
// busbusy and the ROM loader see them. In particular bus_wait rises at the
// edge after the last beat of a write, as in the original (busbusy waits for
// it in its WRITE2, the ROM loader waits for it to rise and fall). What
// changes is behind it:
//   write: the dwords of the burst go into the write buffer of sdrc, one per
//          cycle, and bus_wait drops at the edge sdrc takes the last one.
//          A planar dword (bus_rvwr) is the eight halfwords the original
//          wrote for it: halfword j from wdat[j/4], with the byte enables of
//          that half if plane j%4 is selected; here four dwords, one per pair
//          of planes.
//   read:  one read of 2n halfwords (planar: 8n, of which rdat[k/4] keeps
//          the halfword k with k%4 = 3, the last one the original's
//          rdat[inum[5:2]] kept); then the beats as in the original.
// Writes are posted: when bus_wait drops sdrc has them, and a read taken
// after that, from any port, sees them (sdrc order).
//
// The two buffers of the burst are block RAM, read with the index of the
// next cycle (see THE BUFFERS below): they were 544 registers, with the
// 16:1 muxes that read them and the decoders that wrote them, only because
// the reset loop cleared them. What they held after a reset was never read:
// a burst writes its dwords before sdrc takes them, and a read fills its
// halfwords before the beats.
//============================================================================

module memcont_sdrc #(
	parameter ADDRLEN  = 23,            // halfword address bits, as the original
	parameter LEN_BITS = 10             // read length of the sdrc port
)
(
	input  [ADDRLEN-2:0] bus_addr,
	input                bus_rd,
	input                bus_wr,
	input                bus_rvrd,
	input                bus_rvwr,
	input          [1:0] bus_rvrsel,     // not used by the original either
	input          [3:0] bus_rvwsel,
	input          [2:0] bus_blen,
	input          [3:0] bus_byteen,
	output reg    [31:0] bus_rdat,
	input         [31:0] bus_wdat,
	output reg           bus_rdval,
	output reg           bus_wait,
	input                clk,

	// one port of sdrc
	output               p_req,
	output               p_we,
	output        [25:0] p_addr,
	output [LEN_BITS-1:0] p_len,
	output        [31:0] p_wdata,
	output         [3:0] p_wbe,
	input                p_ready,
	input         [15:0] p_rdata,
	input                p_rvalid,

	input                rstn
);

	localparam [2:0] BST_IDLE    = 3'd0,
	                 BST_RWAIT   = 3'd1,
	                 BST_READ    = 3'd2,
	                 BST_WRECV   = 3'd3,
	                 BST_RVWRECV = 3'd4,
	                 BST_WRITE   = 3'd5,
	                 BST_RLOAD   = 3'd6;    // all halfwords in: the first beat next

	reg [2:0]         bstate;
	reg [2:0]         bcount;
	reg [3:0]         wr_blen;
	reg [ADDRLEN-2:0] wr_addr;
	reg [3:0]         wr_rvsel;
	reg               wr_rv;             // planar write
	reg [ADDRLEN-2:0] rd_addr;
	reg [3:0]         rd_blen;
	reg               rd_rv;             // planar read

	// behind the bus side: dwords given to sdrc, read asked, halfwords back
	reg [5:0]         m_k;
	reg               m_asked;
	reg [6:0]         m_rv;
	reg [15:0]        last_hw;           // the halfword that came in last

	wire [3:0] bus_blenx = (bus_blen == 3'b000) ? 4'b1000 : {1'b0, bus_blen};

	// the same reset as the original: asserted at once, released on the clock
	/* verilator lint_off SYNCASYNCNET */
	reg [1:0] rstn_sr;
	always @(posedge clk or negedge rstn) begin
		if(!rstn) rstn_sr <= 2'b00;
		else      rstn_sr <= {rstn_sr[0], 1'b1};
	end
	wire rstn_b = rstn_sr[1];
	/* verilator lint_on SYNCASYNCNET */

	//------------------------------------------------------------------------
	// The port of sdrc
	//------------------------------------------------------------------------
	// write: dword d of the job at halfword {wr_addr,0} + 2d
	//   normal: wdat[2d+1:2d], wrben[2d+1:2d]
	//   planar: wdat[d/2] in both halves; low half on if plane 2(d%2) is
	//           selected, high half if plane 2(d%2)+1 is
	wire [5:0]  wr_n    = wr_rv ? {wr_blen, 2'b00} : {2'b00, wr_blen};
	wire        pl_lo   = !wr_rv || wr_rvsel[{m_k[0], 1'b0}];
	wire        pl_hi   = !wr_rv || wr_rvsel[{m_k[0], 1'b1}];
	wire [25:0] wr_ha   = 26'({wr_addr, 1'b0}) + 26'({m_k, 1'b0});
	// read: 2n halfwords, planar 8n, at {rd_addr,0}
	wire [6:0]  rd_n    = rd_rv ? {rd_blen, 3'b000} : {2'b00, rd_blen, 1'b0};

	wire in_wr = (bstate == BST_WRITE);
	wire in_rd = (bstate == BST_RWAIT) && !m_asked;
	assign p_req   = in_wr || in_rd;
	assign p_we    = in_wr;
	assign p_addr  = in_wr ? wr_ha : 26'({rd_addr, 1'b0});
	assign p_len   = LEN_BITS'(rd_n);

	//------------------------------------------------------------------------
	// THE BUFFERS of the burst, as in the original: halfwords, 16 of them.
	//
	// wbuf: one word per dword of the bus, {wrben odd, wdat odd, wrben even,
	//       wdat even}, written in BST_IDLE (dword 0) and at the beats of
	//       BST_WRECV / BST_RVWRECV (dword bcount+1), read in BST_WRITE at the
	//       dword sdrc is given. The port shows the dword of m_k, so the RAM
	//       is read with the address m_k will have after the edge: 0 going
	//       into BST_WRITE, then m_k+1 when sdrc takes a dword, m_k otherwise.
	//       A planar dword is halfword m_k[4:1] in both lanes: the word
	//       m_k[4:2], its even or odd half by m_k[1].
	// rbuf: the even and the odd halfwords of each dword, written as they
	//       come from sdrc, read for bus_rdat with the dword of the next beat:
	//       0 at the edge that enters BST_RLOAD, 1 at the edge that leaves it,
	//       bcount+2 at the beats. The only halfword written at the same edge
	//       as a read of its dword is the odd half of dword 0 of a one-dword
	//       read (its last halfword, the one that enters BST_RLOAD): BST_RLOAD
	//       takes it from last_hw instead. No other write and read of the
	//       same word meet at one edge: a write burst goes to BST_WRITE at
	//       least one edge after its last beat, and a read fills its
	//       halfwords before BST_RLOAD.
	//------------------------------------------------------------------------
	(* ramstyle = "M10K, no_rw_check" *) reg [35:0] wbuf   [0:7];
	(* ramstyle = "M10K, no_rw_check" *) reg [15:0] rbuf_e [0:7];
	(* ramstyle = "M10K, no_rw_check" *) reg [15:0] rbuf_o [0:7];
	reg [35:0] wq;
	reg [15:0] rq_e, rq_o;

	// write buffer: the dwords of the bus
	wire        wb_beat = (bstate == BST_WRECV || bstate == BST_RVWRECV)
	                      && (bus_wr || bus_rvwr) && (bcount != 3'd7);
	wire        wb_we   = ((bstate == BST_IDLE) && !bus_rd && !bus_rvrd && (bus_wr || bus_rvwr))
	                      || wb_beat;
	wire  [2:0] wb_wa   = (bstate == BST_IDLE) ? 3'd0 : (bcount + 3'd1);
	wire [35:0] wb_wd   = {bus_byteen[3:2], bus_wdat[31:16], bus_byteen[1:0], bus_wdat[15:0]};
	wire  [5:0] m_k_nx  = (bstate != BST_WRITE) ? 6'd0 : p_ready ? (m_k + 6'd1) : m_k;
	wire  [2:0] wb_ra   = wr_rv ? m_k_nx[4:2] : m_k_nx[2:0];

	// read buffer: the halfwords from sdrc
	wire        rb_we   = p_rvalid && (!rd_rv || m_rv[1:0] == 2'd3);
	wire  [3:0] rb_j    = rd_rv ? m_rv[5:2] : m_rv[3:0];
	wire        rload_nx = (bstate == BST_RWAIT) && p_rvalid && (m_rv + 7'd1 == rd_n);
	wire  [2:0] rb_ra   = rload_nx ? 3'd0 : (bstate == BST_RLOAD) ? 3'd1 : (bcount + 3'd2);

	always @(posedge clk) begin
		if(wb_we) wbuf[wb_wa] <= wb_wd;
		wq <= wbuf[wb_ra];
		if(rb_we && !rb_j[0]) rbuf_e[rb_j[3:1]] <= p_rdata;
		if(rb_we &&  rb_j[0]) rbuf_o[rb_j[3:1]] <= p_rdata;
		rq_e <= rbuf_e[rb_ra];
		rq_o <= rbuf_o[rb_ra];
	end

	// the dword of m_k on the port, from wq (see THE BUFFERS)
	wire [15:0] wq_lo = wq[15:0];
	wire  [1:0] wb_lo = wq[17:16];
	wire [15:0] wq_hi = wq[33:18];
	wire  [1:0] wb_hi = wq[35:34];
	wire [15:0] d_lo  = (wr_rv &&  m_k[1]) ? wq_hi : wq_lo;
	wire [15:0] d_hi  = (wr_rv && !m_k[1]) ? wq_lo : wq_hi;
	wire  [1:0] b_lo  = (wr_rv &&  m_k[1]) ? wb_hi : wb_lo;
	wire  [1:0] b_hi  = (wr_rv && !m_k[1]) ? wb_lo : wb_hi;
	assign p_wdata = {d_hi, d_lo};
	assign p_wbe   = {pl_hi ? b_hi : 2'b00, pl_lo ? b_lo : 2'b00};

	//------------------------------------------------------------------------
	// Bus side (the original's, with the job behind it replaced)
	//------------------------------------------------------------------------
	always @(posedge clk or negedge rstn_b) begin
		if(!rstn_b) begin
			bstate    <= BST_IDLE;
			bcount    <= 3'd0;
			bus_rdval <= 1'b0;
			bus_rdat  <= 32'd0;
			bus_wait  <= 1'b0;
			wr_blen   <= 4'd0;
			wr_addr   <= '0;
			wr_rvsel  <= 4'd0;
			wr_rv     <= 1'b0;
			rd_addr   <= '0;
			rd_blen   <= 4'd0;
			rd_rv     <= 1'b0;
			m_k       <= 6'd0;
			m_asked   <= 1'b0;
			m_rv      <= 7'd0;
			last_hw   <= 16'd0;
		end
		else begin
			// halfwords of a read, kept as the original kept them (in rbuf above)
			if(p_rvalid) begin
				last_hw <= p_rdata;
				m_rv    <= m_rv + 7'd1;
			end

			case(bstate)

			BST_IDLE: begin
				if(bus_rd || bus_rvrd) begin
					bcount  <= 3'd0;
					bstate  <= BST_RWAIT;
					// bus_rd first, as the original
					rd_rv   <= bus_rvrd & ~bus_rd;
					rd_addr <= bus_addr;
					rd_blen <= bus_blenx;
					m_asked <= 1'b0;
					m_rv    <= 7'd0;
				end
				else if(bus_wr) begin
					bcount   <= 3'd0;
					bstate   <= BST_WRECV;
					wr_addr  <= bus_addr;
					wr_blen  <= 4'd1;
					wr_rvsel <= 4'b1111;
					wr_rv    <= 1'b0;
				end
				else if(bus_rvwr) begin
					bcount   <= 3'd0;
					bstate   <= BST_RVWRECV;
					wr_addr  <= bus_addr;
					wr_blen  <= 4'd1;
					wr_rvsel <= bus_rvwsel;
					wr_rv    <= 1'b1;
				end
			end

			BST_RWAIT: begin
				if(in_rd && p_ready) m_asked <= 1'b1;
				// the last halfword arrives in this cycle: the beats start after it
				if(rload_nx) bstate <= BST_RLOAD;
			end

			BST_RLOAD: begin
				// dword 0; its odd half from last_hw when it is the halfword that
				// came in at the edge of this state (a one-dword read)
				bus_rdat  <= {(rd_blen == 4'd1) ? last_hw : rq_o, rq_e};
				bus_rdval <= 1'b1;
				bstate    <= BST_READ;
			end

			BST_READ: begin
				if(bus_blen == (bcount + 3'd1)) begin
					bus_rdval <= 1'b0;
					bstate    <= BST_IDLE;
				end
				else begin
					bcount   <= bcount + 3'd1;
					// as the original: with bcount=111 zero instead of past the burst
					bus_rdat <= (bcount == 3'd7) ? 32'd0 : {rq_o, rq_e};
				end
			end

			BST_WRECV, BST_RVWRECV: begin
				if(!bus_wr && !bus_rvwr) begin
					bstate   <= BST_WRITE;
					bus_wait <= 1'b1;
					m_k      <= 6'd0;
				end
				else begin
					// the beats as the original takes them (at most eight, in wbuf above)
					if(wr_blen != 4'd8) wr_blen <= wr_blen + 4'd1;
					bcount <= bcount + 3'd1;
				end
			end

			BST_WRITE: begin
				if(p_ready) begin
					m_k <= m_k + 6'd1;
					if(m_k + 6'd1 == wr_n) begin
						bus_wait <= 1'b0;
						bstate   <= BST_IDLE;
					end
				end
			end

			default: bstate <= BST_IDLE;
			endcase
		end
	end

endmodule
