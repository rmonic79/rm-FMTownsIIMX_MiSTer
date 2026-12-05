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
//  z486_towns -- the z486 CPU (rtl/cpu/z486, nand2mario, Apache 2.0) behind
//  the ports TOWNSMiSTer.sv gives to its CPU, so TOWNSMiSTer.sv
//  keeps every bus of the machine as it is: memorymap and memcont_sdrc on the
//  memory side, iocont on the I/O side, townspic for the interrupts, the DMA
//  snoop.
//
//  THE BUS OF z486 is one request at a time: valid held until ready, reads
//  answered by resp_valid beats (one dword each, four for a cache line), writes
//  done at ready, I/O and INTA on the same bus (io / inta high while valid).
//  No request starts while a read is still being answered.
//
//  MEMORY -> Avalon: read/write held until waitrequest
//  drops, one readdatavalid per dword of the burst. Writes are always one dword
//  (l1_cache), line reads are bursts of four.
//
//  I/O -> Avalon: the dword address with
//  the byte enables of the access in ONE cycle (iocont takes byte enables, no
//  byte-by-byte split), write held until waitrequest drops, read held until
//  readdatavalid, which is also the answer. Address, byte enables and write
//  data stay on the bus after the access, until the next one (see I/O below).
//  FPU cycles: built without the x87 (ENABLE_X87 0, the upstream default), the
//  microcode's coprocessor cycles go out as I/O at 0x800000F8-FF
//  (paging_unit.sv idle_x87_io_req), as on a 386 without a 387. Here they land
//  on ports 0xF8-0xFF, which no device of the core decodes: writes are lost and
//  reads return FFFFFFFF, so the FNINIT/FNSTSW probe of the boot ROM finds no
//  FPU.
//
//  INTERRUPTS: the handshake of the PIC (interrupt_do / interrupt_vector /
//  interrupt_done) turned into the two INTA cycles of z486.
//  From z486_MiSTer (src/pic_inta_bridge.sv) with ONE change: the vector goes to
//  the CPU from the PIC live, in the cycle interrupt_done is high. townspic sets
//  the in-service bit in that cycle from the choice of that cycle (townspic.sv,
//  header and line 271), so the vector must be the one of that same cycle.
//  The bridge registered the vector one cycle before raising
//  interrupt_done: a request of higher priority arriving in between would have
//  been put in service while the CPU ran the other one.
//
//  SNOOP: one pulse per dword written by the DMA (snoop_do lasts the whole bus
//  cycle), and one per CPU write to page 0 or to the C0000-FFFFF window. Those
//  go around the data cache (z486_pkg towns_direct_page), so their writes
//  never patch the instruction cache, and code runs in both: page 0 holds
//  IO.SYS (its handler at 005E:01AE is linear 0x78E), and when RAM is mapped
//  in the window DOS puts drivers there. Code written into them must not meet
//  an older cached line.
//
//  ICACHE FLUSH on a CPU write to ports 0x404, 0x480 and 0x484, which switch
//  what the C0000-FFFFF window shows (memorymap: rviden, rbooten, rdicen,
//  rdicsel). The instruction cache holds that window too, and the BIOS runs
//  from the boot ROM that 0x480 turns on and off.
//
//  RESET: every output that opens a transaction (avm_read, avm_write,
//  avalon_io_read, avalon_io_write, interrupt_done) is low in every cycle
//  rst_n is low: they drop in the same cycle the reset falls. The
//  reset of z486 is synchronous: a request it opens on the edge the reset
//  falls would still be on the bus for that cycle. TOWNSMiSTer lowers cpurstn
//  only with no memory transaction open (busbusy idle) because a read
//  answered after the reset handed the restarted CPU the words of the old
//  address as its first BIOS instructions; a read opened in that cycle and
//  taken by the memory controller would bring it back. An INTA completed in that cycle
//  would put a level in service for a CPU that never saw the vector.
//
//  MICROCODE: TOWNSMiSTer builds the clean-room microcode rm486ucode into the
//  bitstream (UCODE_MIF and the two entry tables, UCODE_ONBOARD = 1) and the
//  CPU runs from it. A boot1.rom on the SD card, an image in the format of
//  rm486ucode.hex, replaces it: Main_MiSTer sends it when the core starts
//  (index 0x40, before boot.rom), ucode_hex_loader writes it into the control
//  store (ucode_rom), and the CPU is held in reset while it downloads. With
//  UCODE_ONBOARD = 0 the CPU stays in reset until a complete boot1.rom
//  arrived (ucode_ready): run_n below.
//============================================================================

module z486_towns #(
	// The clock of the CPU for the cpu_throttle, in THIRDS of a MHz: 200 =
	// 66.666667 MHz. The throttle's targets are in the same unit (100 = 33.33
	// MHz, 75 = 25, 60 = 20, 48 = 16), so every model speed is exact.
	parameter [7:0] CLOCK_RATE_MHZ = 8'd200,
	// The two entry tables of the decoder (which control store word every
	// instruction starts from). They are in the bitstream and must match the
	// control store image, also the one of a boot1.rom: TOWNSMiSTer gives
	// "rm486ucode_entry.hex" and "rm486ucode_group_entry.hex" (rtl/cpu/z486),
	// the tables of rm486ucode. The core does not use the defaults.
	parameter ENTRY_HEX = "pla_entry_rom.hex",
	parameter GROUP_HEX = "pla_group_entry.hex",
	// UCODE_HEX: the control store image in the bitstream. UCODE_ONBOARD = 1: the CPU runs from
	// it without boot1.rom; a boot1.rom on the SD still replaces it (the CPU is held in reset
	// while it downloads). UCODE_ONBOARD = 0: the CPU waits for a complete boot1.rom (see MICROCODE).
	parameter UCODE_HEX = "ucode.hex", parameter UCODE_MIF = "UNUSED",   // UCODE_MIF: the same image as .mif, the init_file of the M10K that Quartus builds
	parameter UCODE_ONBOARD = 1'b0
)(
	input               clk,
	input               rst_n,
	// Microcode image, the bytes of boot1.rom as they arrive (see MICROCODE)
	input               ucode_dl,        // download of index 0x40 in progress
	input               ucode_wr,        // one byte of it
	input        [7:0]  ucode_din,
	// Speed of the machine, from the OSD: 0 = full (66.67 MHz), 1 = 33.33,
	// 2 = 25, 3 = 20, 4 = 16 MHz. Only the issue rate of the CPU is throttled;
	// the bus, the caches and the peripherals run at the full clock whatever
	// the speed.
	input        [2:0]  cpu_speed_sel,

	input               interrupt_do,
	input        [7:0]  interrupt_vector,
	output              interrupt_done,

	input               snoop_do,
	input       [31:0]  snoop_address,

	output      [31:0]  avm_address,
	output      [31:0]  avm_writedata,
	output       [3:0]  avm_byteenable,
	output       [2:0]  avm_burstcount,
	output              avm_write,
	output              avm_read,
	input               avm_waitrequest,
	input               avm_readdatavalid,
	input       [31:0]  avm_readdata,

	output      [15:0]  avalon_io_address,
	output       [3:0]  avalon_io_byteenable,
	output              avalon_io_read,
	input               avalon_io_readdatavalid,
	input       [31:0]  avalon_io_readdata,
	output              avalon_io_write,
	output      [31:0]  avalon_io_writedata,
	input               avalon_io_waitrequest
);

//----------------------------------------------------------------------------
// The CPU
//----------------------------------------------------------------------------
wire [31:2]  z_addr;
wire  [3:0]  z_be;
wire  [7:0]  z_burst;
wire         z_line_read;
wire [31:0]  z_din;
wire [31:0]  z_dout;
wire         z_valid;
wire         z_ready;
wire         z_write;
wire         z_io;
wire         z_resp_valid;
wire         z_intr;
wire         z_inta;
wire [31:0]  z_snoop_addr;
wire         z_snoop_valid;
wire         z_icache_flush;

//----------------------------------------------------------------------------
// Reset of the CPU held 15 more cycles after rst_n rises, as z486_MiSTer does
// for its warm reset (src/system.sv, cpu_warm_reset_count <= 4'hf). The
// software reset of the machine (port 0x20, TOWNSMiSTer cpurstn) is 2 cycles
// long, while z486 was only ever run with longer ones (6 cycles in its own
// benches, 15 in z486_MiSTer): its reset is synchronous and several stages
// take their reset state from others (the microcode ROM loads address 0 only
// on a reset edge with its clock enable up, i.e. from the second one). The
// outputs stay gated by rst_n itself for the first cycle (see RESET).
//----------------------------------------------------------------------------
wire        ucode_we;
wire [11:0] ucode_waddr;
wire [39:0] ucode_wdata;
wire        ucode_ready;
ucode_hex_loader ucode_ld (
	.clk  (clk),
	.dl   (ucode_dl),
	.wr   (ucode_wr),
	.din  (ucode_din),
	.we   (ucode_we),
	.waddr(ucode_waddr),
	.wdata(ucode_wdata),
	.ready(ucode_ready)
);

wire       run_n = rst_n & (UCODE_ONBOARD ? !ucode_dl : ucode_ready);   // see MICROCODE in the header; UCODE_ONBOARD: run from the image in the bitstream, held only while a boot1.rom downloads
reg  [3:0] rst_cnt;
reg        z_rst_n;
always @(posedge clk) begin
	if(!run_n) begin
		rst_cnt <= 4'd15;
		z_rst_n <= 1'b0;
	end
	else if(rst_cnt != 4'd0) begin
		rst_cnt <= rst_cnt - 4'd1;
		z_rst_n <= 1'b0;
	end
	else
		z_rst_n <= 1'b1;
end

z486 #(
	.PROTECT_UMA_ROM   (0),
	.DCACHE_SET_BITS   (7),       // 8 KB
	.ICACHE_SET_BITS   (7),       // 8 KB
	.ENABLE_X87        (0),
	.ENABLE_DEVICE_MMIO(0),
	.CLOCK_RATE_MHZ    (CLOCK_RATE_MHZ),
	.ENTRY_HEX         (ENTRY_HEX),
	.GROUP_HEX         (GROUP_HEX),
	.UCODE_HEX         (UCODE_HEX), .UCODE_MIF (UCODE_MIF)
) cpu (
	.clk               (clk),
	.reset_n           (z_rst_n),
	.device_mmio_enable(1'b0),
	.device_mmio_base  (32'd0),
	.addr              (z_addr),
	.be                (z_be),
	.burstcount        (z_burst),
	.line_read         (z_line_read),
	.din               (z_din),
	.line_din          (128'd0),    // lines come back as four dwords
	.dout              (z_dout),
	.valid             (z_valid),
	.ready             (z_ready),
	.write             (z_write),
	.io                (z_io),
	.resp_valid        (z_resp_valid),
	.line_resp_valid   (1'b0),
	.intr              (z_intr),
	.nmi               (1'b0),       // tied low
	.inta              (z_inta),
	.snoop_addr        (z_snoop_addr),
	.snoop_valid       (z_snoop_valid),
	.icache_flush      (z_icache_flush),
	.ucode_ld_we       (ucode_we),
	.ucode_ld_waddr    (ucode_waddr),
	.ucode_ld_wdata    (ucode_wdata),
	.a20_enable        (1'b1),       // no A20 gate on this machine (cpu_a20en)
	.cpu_speed_sel     (cpu_speed_sel),
	.single_step       (1'b0),
	.dbg_CS            (),
	.dbg_EIP           (),
	.dbg_CS_base       (),
	.dbg_pe            (),
	.dbg_vm            (),
	.dbg_x87_state     (),
	.triple_fault_reset()
);

wire z_mem = z_valid && !z_io && !z_inta;
wire z_iop = z_valid &&  z_io;

//----------------------------------------------------------------------------
// Memory
//----------------------------------------------------------------------------
assign avm_address    = {z_addr, 2'b00};
assign avm_writedata  = z_dout;
assign avm_byteenable = z_be;
assign avm_burstcount = z_burst[2:0];    // 1 or 4
assign avm_read       = z_mem && !z_write && run_n;   // run_n: see RESET and MICROCODE in the header
assign avm_write      = z_mem &&  z_write && run_n;

//----------------------------------------------------------------------------
// I/O
// Address, byte enables and write data stay on the bus after the access, until
// the next one. z486 takes them away with the request: dout is zero from the
// cycle after the one the write is accepted in (memory.sv, dout follows
// ext_src_r), addr and be go to the next request.
// The core relies on the data staying there. iocont registers a write in the
// cycle it is accepted and raises its strobe io_wr in the following one; the
// write mask of the VRAM (vmaskreg, ports 0x458 and 0x45A/0x45B) takes its
// data straight from this bus (TOWNSMiSTer.sv, .wdat(cpu_iowdata)) in the
// cycle of that strobe. With the data gone it stored zero at every write: the
// index never 1, the low half of the mask 0000, the high half never written.
// From the first write of the boot ROM (FFFE23D9) the mask was FFFF0000 for
// good, and of every dword the CPU wrote into the native VRAM only the two
// high bytes got there: with 16-bit pixels, one pixel out of two.
//----------------------------------------------------------------------------
reg [15:2] io_addr_r;
reg  [3:0] io_be_r;
reg [31:0] io_wdata_r;
always @(posedge clk) begin
	if(!run_n) begin
		io_addr_r  <= 14'd0;
		io_be_r    <= 4'd0;
		io_wdata_r <= 32'd0;
	end
	else if(z_iop) begin
		io_addr_r <= z_addr[15:2];
		io_be_r   <= z_be;
		if(z_write) io_wdata_r <= z_dout;
	end
end

assign avalon_io_address    = {z_iop ? z_addr[15:2] : io_addr_r, 2'b00};
assign avalon_io_byteenable = z_iop ? z_be : io_be_r;
assign avalon_io_writedata  = (z_iop && z_write) ? z_dout : io_wdata_r;
assign avalon_io_read       = z_iop && !z_write && run_n;   // run_n: see RESET and MICROCODE in the header
assign avalon_io_write      = z_iop &&  z_write && run_n;

//----------------------------------------------------------------------------
// INTA (see the header: vector taken live in the interrupt_done cycle)
//----------------------------------------------------------------------------
localparam [1:0] S_IDLE = 2'd0, S_INTA1 = 2'd1, S_INTA2 = 2'd2;

reg  [1:0] inta_st;
reg        inta_responded;   // the CPU holds inta for two edges
reg        inta_ready;
reg        intr_r;
reg        done_r;

always @(posedge clk) begin
	if(!z_rst_n) begin
		inta_st        <= S_IDLE;
		inta_responded <= 1'b0;
		inta_ready     <= 1'b0;
		intr_r         <= 1'b0;
		done_r         <= 1'b0;
	end
	else begin
		inta_ready <= 1'b0;
		done_r     <= 1'b0;
		// INTR is low in the cycle after every acknowledge, as an 8259 drops INT
		// on INTA. z486 arms CINTLA between the two INTA
		// cycles (micro word 830h) and latches INTR again only after it has seen
		// it low (interrupt_controller.sv:44-62); townspic keeps int_o high across
		// the acknowledge when another request is pending, so without this cycle
		// the CPU took no interrupt any more. The SCSI driver of IO.SYS then
		// waited for ever in its bus-free loop (file 4B52-4B72), its next byte
		// interrupt never taken (seen in simulation). With one request INT drops
		// anyway one cycle later, while CINTLA still holds the latch: no change.
		intr_r     <= interrupt_do && !done_r;
		case(inta_st)
		S_IDLE: if(z_inta && !inta_responded) begin
			// first INTA cycle: accepted, no data
			inta_ready     <= 1'b1;
			inta_responded <= 1'b1;
			inta_st        <= S_INTA1;
		end
		S_INTA1: if(!z_inta) begin
			inta_responded <= 1'b0;
			inta_st        <= S_INTA2;
		end
		S_INTA2: if(z_inta && !inta_responded) begin
			// second INTA cycle: the vector, and the acknowledge to the PIC in
			// the same cycle
			inta_ready     <= 1'b1;
			done_r         <= 1'b1;
			inta_responded <= 1'b1;
			inta_st        <= S_IDLE;
		end
		default: inta_st <= S_IDLE;
		endcase
		if(!z_inta) inta_responded <= 1'b0;
	end
end

assign z_intr         = intr_r;
assign interrupt_done = done_r && run_n;   // run_n: see RESET and MICROCODE in the header

//----------------------------------------------------------------------------
// Answers to the CPU. For a read of memory the beats come after valid has
// dropped, so io and inta are low by then and the memory answer is selected.
//----------------------------------------------------------------------------
assign z_ready = z_inta ? inta_ready :
                 z_io   ? (z_write ? !avalon_io_waitrequest : avalon_io_readdatavalid) :
                          !avm_waitrequest;
assign z_resp_valid = z_inta ? inta_ready :
                      z_io   ? (!z_write && avalon_io_readdatavalid) :
                               avm_readdatavalid;
assign z_din = z_inta ? {24'd0, interrupt_vector} :
               z_io   ? avalon_io_readdata :
                        avm_readdata;

//----------------------------------------------------------------------------
// Snoop: DMA writes (one pulse per dword) and CPU writes to page 0 and to the
// window. Never both in one cycle: snoop_do is dmac_mwr & dmac_muse, and a CPU
// write is accepted only while the DMA does not hold the bus (TOWNSMiSTer:
// cpu_memwait = dmac_muse | mem_wait).
//----------------------------------------------------------------------------
reg        snoop_do_d;
reg [31:2] snoop_addr_d;
always @(posedge clk) begin
	snoop_do_d   <= snoop_do;
	snoop_addr_d <= snoop_address[31:2];
end
wire dma_snoop = snoop_do && (!snoop_do_d || snoop_address[31:2] != snoop_addr_d);

// the direct RAM of towns_direct_page: page 0 and the C0000-FFFFF window
wire cpu_win_write = z_mem && z_write && z_ready &&
                     (({z_addr, 2'b00} < 32'h00001000) ||
                      (({z_addr, 2'b00} >= 32'h000C0000) && ({z_addr, 2'b00} < 32'h00100000)));

assign z_snoop_valid = dma_snoop || cpu_win_write;
assign z_snoop_addr  = dma_snoop ? {snoop_address[31:2], 2'b00} : {z_addr, 2'b00};

//----------------------------------------------------------------------------
// Instruction cache flush on the memory-map ports
//----------------------------------------------------------------------------
wire [15:0] z_port = {z_addr[15:2], 2'b00};
assign z_icache_flush = z_iop && z_write && !avalon_io_waitrequest &&
                        (z_port == 16'h0404 || z_port == 16'h0480 || z_port == 16'h0484);

endmodule
