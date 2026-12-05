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
//  FM Towns CD-ROM controller (CDC)
//
//  Written on two references, both read directly:
//
//   1. Tsugaru, src/towns/cdrom/cdrom.cpp -- this module is
//      a transcription of TownsCDROM: the same state, the same commands, the
//      same status records, the same flags and the same interrupt.
//      Tsugaru gives every device ONE scheduled callback (vmbase.cpp:45,
//      scheduleTime; ScheduleDeviceCallBack replaces the pending one), and the
//      CD-ROM uses it for everything: the delayed execution of a command
//      (DELAYED_STATUS_IRQ_TIME), the end of a seek, and every step of a read.
//      Here that callback is sch_on/sch_tmr, and the two handlers are
//      DelayedCommandExecution and RunScheduledTask, in the same order and
//      with the same conditions.
//
//   2. The CD driver inside the boot ROM, disassembled at 0x1FD9A7-0x1FDE80.
//      It is the code that drives this block at boot, and it works by polling:
//      it reads 0x4C0 and waits for bit 7 (SIRQ) or bit 1 (queue not empty),
//      and NEVER enables the interrupts (the only value it writes to 0x4C0 is
//      80h). Its boot sequence (FC00:0BB9) is: up to eleven attempts of
//      function 03h (status, then SEEK 20h waiting for 00 and then 04) and
//      function 05h (status, then MODE1READ 22h of four sectors from LBA 0
//      into B000:0000), then the "IPL4" signature check.
//      Two of its waits have no way out: bit 4 (DTSF) going low after writing
//      0x4C6=10h (@1FDD03) and bit 1 after rewriting the DMA address
//      (@1FDB07). Everything else times out after at least 15 seconds
//      (50000 turns of the delay routine FC00:2ED2, which measures with the
//      free running counter of port 0x26).
//
//  Conventions:
//   - addr is the low nibble of the port: 0=0x4C0, 2=0x4C2, 4=0x4C4, 6=0x4C6.
//   - clk = system clock, rstn active low.
//============================================================================

module cdif #(
	parameter int CLKHZ = 66_666_667   // the system clock, Hz
)(
	input         cs,
	input   [3:0] addr,
	input         rd,
	input         wr,
	output  [7:0] rddat,
	input   [7:0] wrdat,
	output        doe,

	// DMA (channel 3): drq asks for a byte, dack confirms it (active high).
	output        drq,
	input         dack,
	// One pulse per byte written to memory by the channel (dma1ch ST_NEXT):
	// the sector ends on the pulse of its last byte, so DTSF goes low only
	// when that byte is in memory -- the boot ROM spins on DTSF and, as soon
	// as it drops, turns the DMA off and uses the buffer.
	input         dma_bdone,
	// DMAAvailable of Tsugaru (cdrom.cpp:1181): the channel exists (it is not
	// masked) and its current count is neither zero nor 0xFFFFFFFF.
	input         dma_avail,
	// Current count of channel 3: the sector is clamped to count+1 bytes, as
	// Tsugaru does before DeviceToMemory (cdrom.cpp:1324-1327).
	input  [15:0] cc,
	output        secend,      // SetDMATransferEnd for this sector

	output        irq,
	output  [7:0] drdat,       // byte towards the DMA

	// HPS interface (CD slot)
	input         mist_mounted,
	input  [63:0] mist_imgsize,
	output        mist_busyout,
	// mist_busyin: arbitration between the devices on the HPS interface. NOT
	// used: the top ties it to zero, every slot has its own channel.
	input         mist_busyin,

	// CD CHANNEL IN THE STANDARD MODE.
	// Sectors are not pulled with sd_rd/sd_lba: they are ASKED for through the
	// mailbox and arrive PUSHED by the ARM on the download channel, as in
	// NeoGeo CD, MegaCD and TurboGrafx16.
	output [48:0] cd_out,        // request: sector plus the handshake bit
	input  [48:0] cd_in,         // answer of the ARM
	output        cd_data_ready, // there is room for a sector in the ring
	// The ARM has read the request that is on cd_out right now (cd_hps_ext).
	// Until it has, anything it delivers was decided on the previous request
	// and does not belong to this read.
	input         cd_ack,
	input         cd_wr,         // data strobe (download index 252)
	input  [13:0] cd_addr,       // offset inside the sector
	input   [7:0] cd_dat,

	// TRACK TABLE from the ARM (download index 251).
	// The geometry of the disc cannot be taken from the image: it is in the
	// .cue or in the header of the .chd, which only the ARM can read.
	input         toc_wr,
	input  [8:0]  toc_addr,
	input  [7:0]  toc_dat,
	// CD-DA audio: one stereo sample at 44.1 kHz from the sectors in the ring
	output [15:0] cdda_L,
	output [15:0] cdda_R,
	output        cdda_on,      // CDDA is playing: the mixer takes the samples

	input         clk,
	input         rstn
);

//----------------------------------------------------------------------------
// Commands. The command byte carries two flags on top that are not part of the
// opcode: bit6 = interrupt request, bit5 = status request.
//----------------------------------------------------------------------------
localparam [7:0] OP_SEEK     = 8'h00;
localparam [7:0] OP_MD2READ  = 8'h01;
localparam [7:0] OP_MD1READ  = 8'h02;
localparam [7:0] OP_RAWREAD  = 8'h03;
localparam [7:0] OP_CDDAPLAY = 8'h04;
localparam [7:0] OP_TOCREAD  = 8'h05;
localparam [7:0] OP_SUBQREAD = 8'h06;
localparam [7:0] OP_UNKNOWN1 = 8'h1f;
localparam [7:0] OP_GETSTATE = 8'h80;
localparam [7:0] OP_CDDASET  = 8'h81;
localparam [7:0] OP_CDDASTOP = 8'h84;
localparam [7:0] OP_CDDAPAUS = 8'h85;
localparam [7:0] OP_CDDARES  = 8'h87;
localparam [7:0] OP_UNKNOWN3 = 8'h9f;

//----------------------------------------------------------------------------
// Times. The values of Tsugaru are in nanoseconds (cdrom.h:120-128); here they
// are cycles. Every one of them has its reference.
//----------------------------------------------------------------------------
// One clock, CLKHZ, and every time is the real one of the reference: at
// 66.666.667 Hz the values are 333333, 66666, 66666, 6666666, 6666666, 3333
// and 888888 cycles. (The core used to run at 25 or 33,333 MHz, with the step
// delays computed on the low clock so that turbo shortened them; the speed
// of the machine is now the cpu_throttle of the CPU, and the CD keeps its
// times whatever the CPU does.)
// The timers are 23 bits wide: the longest time, 100 ms, is 6.666.666 cycles
// and 2^23 is 8.388.608 (they were 32 bits).
localparam int TW = 23;
localparam [TW-1:0] T_SECTOR   = TW'(CLKHZ/200);   // DEFAULT_READ_SECTOR_TIME  5 ms
localparam [TW-1:0] T_NOTIFY   = TW'(CLKHZ/1000);  // NOTIFICATION_TIME         1 ms
localparam [TW-1:0] T_CHECKBK  = TW'(CLKHZ/1000);  // STATUS_CHECKBACK_TIME     1 ms
localparam [TW-1:0] T_SEEK     = TW'(CLKHZ/10);    // SEEK_TIME               100 ms
localparam [TW-1:0] T_LOSTDATA = TW'(CLKHZ/10);    // LOSTDATA_TIMEOUT        100 ms
localparam [TW-1:0] T_CMDDLY   = TW'(CLKHZ/20000); // DELAYED_STATUS_IRQ_TIME  50 us
localparam [TW-1:0] T_FRAME    = TW'(CLKHZ/75);    // CDDA_POLLING_INTERVAL  1 frame

//----------------------------------------------------------------------------
// State of the controller: TownsCDROM::State of Tsugaru, name by name.
//----------------------------------------------------------------------------
reg        f_DRY;                 // 0x4C0 bit0, ready to take a command
reg        f_SIRQ;                // bit7
reg        f_DEI;                 // bit6, DMA end
reg        f_STSF;                // bit5, software transfer
reg        f_DTSF;                // bit4, DMA transfer running
reg        ena_sirq, ena_dei;     // 0x4C0 W bit1 / bit0
reg        cd_irr;                // the interrupt request of the CD towards the
                                  // PIC. In Tsugaru it is the IRR bit of the
                                  // PIC, which only the device sets and clears
                                  // (pic.cpp:151-168: SetInterruptRequestBit
                                  // writes it, the acknowledge does not touch
                                  // it), so it belongs here.
reg        dma_tr, cpu_tr;        // DMATransfer / CPUTransfer (0x4C6 bit4/bit3)
reg        wait_dts;              // WaitForDTSSTS

// CD-DA STATE (CDDAState of Tsugaru, cdrom.h:170-178). The audio is not
// produced yet; what is here is the STATE, and the state is what the software
// reads: the second byte of a status says whether CDDA is playing or paused
// (StatusSecondByte, cdrom.cpp:1556-1586), and a game that starts a track
// waits for that byte to become 03 before it goes on.
// The position walks one frame every 1/75 s, which is the polling interval of
// the reference (cdrom.h:180), and the end of the track turns PLAYING into
// STOPPING and then ENDED (cdrom.cpp:114-130). With the repeat flag the
// position wraps instead, as the play pointer does there (1877-1880).
localparam [2:0] CDDA_IDLE     = 3'd0,
                 CDDA_PLAYING  = 3'd1,
                 CDDA_PAUSED   = 3'd2,
                 CDDA_STOPPING = 3'd3,
                 CDDA_ENDED    = 3'd4;
reg  [2:0] cdda_st;
// 20 bits, as every time a command can ask for (msf_frames gives at most
// 755040, see msf_frames.sv), and the positions never go past the end asked.
reg [19:0] cdda_pos, cdda_beg, cdda_end;   // frames
reg        cdda_rep;
reg [TW-1:0] cdda_tmr;
// CD-DA AUDIO. The reference sums the CD audio into the mixer with FM and PCM
// (sound.cpp:430-433, cdrom.cpp AddWaveForNumSamples): 2352-byte sectors,
// 588 stereo samples of 16 bits little endian each, 44100 a second. Here the
// sectors are the ones in the ring: the play command starts the ring at the
// first frame (as a read does), the ARM or cd_direct fills it, and this
// consumer takes one sample every 1/44100 s from the slot being read. When a
// sector is used up the slot is freed and the position advances by one frame,
// so the position the software reads and the audio heard are one thing; the
// 1/75 s timer used to advance it only while playing is gone. That timer is
// now the polling of the reference, UpdateCDDAStateInternal (114-128): at its
// ticks a range played to its end becomes STOPPING, and STOPPING ENDED.
// The sample tick is a 24-bit fractional accumulator: 44100 * 2^24 / clock,
// 11098 at 66.667 MHz (44099.5 Hz, -12 ppm; it was 29595 at 25 MHz). The
// product 44100 * 2^24 does not fit a 32-bit parameter, so it is factored:
// 44100 * 2^24 / f = (4410 * 2^16) / (f / 2560), 289013760 / 26041 = 11098.
localparam int    CDDA_INC_I = (4410 * 65536) / (CLKHZ / 2560);
localparam [23:0] CDDA_INC   = CDDA_INC_I[23:0];
reg [23:0] cdda_acc;
wire [24:0] cdda_sum = {1'b0, cdda_acc} + {1'b0, CDDA_INC};
reg  [2:0] cdda_fs;        // 0 idle, 1..5 the four bytes of a sample from the ring
reg [11:0] cdda_idx;       // byte of the sector where the next sample starts
reg  [7:0] cdda_b0, cdda_b1, cdda_b2;
reg [15:0] cdda_l, cdda_r;
// byte the fetch reads at this step: idx, idx+1, idx+2, idx+3
wire [11:0] cdda_baddr = cdda_idx + {10'd0, cdda_fs[1:0] - 2'd1};
assign cdda_L  = cdda_l;
assign cdda_R  = cdda_r;
assign cdda_on = (cdda_st == CDDA_PLAYING);
wire       cdda_playing = (cdda_st == CDDA_PLAYING) || (cdda_st == CDDA_STOPPING);
// A repeating range is being played (or is paused): the filler wraps from its
// last sector to its first one (deliveries of the ARM, below).
wire       cdda_loop = ((cdda_st == CDDA_PLAYING) || (cdda_st == CDDA_PAUSED)) &&
                       cdda_rep && (cdda_end > cdda_beg);
// StatusSecondByte (cdrom.cpp:1556-1586)
reg        present_img;           // image loaded (per-slot latch)
// Tray (lidClosed / lidLocked of Tsugaru). A command can open it on this
// machine; it is closed again by a reset, by ResetMPU and by loading a disc.
reg        lid_open, lid_locked;
// DiscLoadedAndLidClosed(): what every command calls "the disc is there"
wire       present = present_img && !lid_open;
// door state of 81h/02 08 (cdrom.cpp:1003-1011)
wire [7:0] door_st = lid_open ? 8'h01 : lid_locked ? 8'h02 : 8'h00;
wire [7:0] status_sb = !present                 ? 8'h09 :
                       (cdda_st == CDDA_PAUSED) ? 8'h01 :
                       cdda_playing             ? 8'h03 : 8'h00;

reg  [7:0] cmd;                   // command byte as it was written
reg        cmd_recv;              // cmdReceived
wire [7:0] cmd_op   = cmd & 8'h9f;
wire       cmd_irqf = cmd[6];
wire       cmd_staf = cmd[5];

reg  [7:0] parq [0:7];
reg  [3:0] nparam;

// THE ONE SCHEDULED CALLBACK of the device. dly_exec tells which of the two
// handlers runs: DelayedCommandExecution (the command, 50 us after it was
// completed) or RunScheduledTask (end of seek, step of a read).
reg        sch_on;
reg [TW-1:0] sch_tmr;
reg        dly_exec;

// Read position: readingSectorHSG and endSectorHSG of Tsugaru, already without
// the 150 sectors of lead-in, that is LBA.
reg [19:0] rd_lba, rd_end;         // 20 bits: see cdda_pos

// STATUS QUEUE, one 32-bit word per 4-byte record (records are always four
// bytes, so they are aligned by construction; the read side picks the byte with
// a four-way mux).
//
// HOW IT IS WRITTEN. The producers of this cycle (the scheduled event and the
// TOC emitter) do not write this memory: they say WHICH records they want, the
// records go into a deposit of eight words held in registers, and ONE record
// per cycle is poured from the deposit into the memory.
//
// It has to be one write port, and one that Quartus can turn into a block RAM.
// Writing the records straight in -- up to eight writes per cycle at a computed
// index, with data that is not a constant -- gives every one of the 64 words a
// mux over eight sources: the block went from 1673 to 8102 ALUTs and the design
// stopped fitting in the device. With one write and a registered read the array
// becomes an M10K and costs no logic at all.
//
// Pouring one record per cycle is not visible to the host: it needs tens of
// cycles to read one record, and a command answers with six at most.
reg [31:0] staqw [0:63];
// What is waiting to be poured: the CODE of the answer, how many records it has
// and which one comes next, plus the pair of the TOC emitter. Holding the code
// instead of the records means the table of the records (rsp_rec) exists once
// in the whole block instead of once per record.
reg  [4:0] pr_code;
reg  [2:0] pr_k;
reg  [3:0] pr_n;
reg [31:0] pr_t0, pr_t1;
reg  [1:0] pr_tn;
// REGISTERED read. The address cannot come from another always block: r is not
// a register, it is the working variable of the main block, and it becomes a
// register only at the end of it with staq_rd <= r. So the read sits in the
// main block, next to staq_rd <= r, where r is final. The memory then has one
// write port (the pouring) and one read port (r): simple dual-port, which is
// the shape an M10K makes natively.
reg [31:0] staq_word;
reg  [8:0] staq_wr, staq_rd;
wire       staq_ne = (staq_wr > staq_rd);

// Records of the status queue, by code. They are the PushStatusQueue calls of
// Tsugaru, grouped by the sequence each command answers with.
localparam [4:0] Q_NONE     = 5'd0,
                 Q_NOTRDY   = 5'd1,   // SetStatusDriveNotReady      00 09
                 Q_DCHG     = 5'd2,   // SetStatusDiscChanged        21 08
                 Q_OK       = 5'd3,   // SetStatusNoError            00 00
                 Q_RDNODISC = 5'd4,   // read with no disc           21 09
                 Q_PARAM    = 5'd5,   // SetStatusParameterError     21 01
                 Q_PLAY     = 5'd6,   // no error, CDDA playing      00 03
                 Q_9FERR    = 5'd7,   // 9Fh not understood          21 00
                 Q_PAUSE    = 5'd8,   // CDDA paused                 00 01, 12
                 Q_RESUME   = 5'd9,   // CDDA resumed                00 00, 13
                 Q_9FOK     = 5'd10,  // 9Fh of the Windows 95 driver
                 Q_STOP     = 5'd11,  // StopCDDA                    00, 11, 00 0D
                 Q_1F       = 5'd12,  // 1Fh with parameter 3        five records
                 Q_1FCHG    = 5'd13,  // the same after a disc change
                 Q_SUBQ     = 5'd14,  // SetStatusSubQRead           five records
                 Q_SEEKDONE = 5'd15,  // end of seek                 04
                 Q_DREADY   = 5'd16,  // SetStatusDataReady          22
                 Q_RDONE    = 5'd17,  // SetStatusReadDone           06
                 Q_LOST     = 5'd18,  // lost data                   21 0F
                 // tray commands of 81h (MX and later, cdrom.cpp:913-1028)
                 Q_OPEN     = 5'd19,  // open, CDDA not playing       00 09, 09 09
                 Q_CLOSEP   = 5'd20,  // close while CDDA plays       StopCDDA + 00 03
                 Q_DOORNR   = 5'd21,  // door state, not ready        00 09, 24
                 Q_DOORCHG  = 5'd22,  // door state, disc changed     21 08, 24
                 Q_DOOROK   = 5'd23,  // door state                   00 sb, 24
                 Q_OK0      = 5'd24;  // close, not playing           00 00

function automatic [31:0] rec4(input [7:0] d0, input [7:0] d1,
                               input [7:0] d2, input [7:0] d3);
	rec4 = {d3, d2, d1, d0};
endfunction

function automatic [3:0] rsp_len(input [4:0] c);
	case(c)
		Q_NONE:               rsp_len = 4'd0;
		Q_PAUSE, Q_RESUME,
		Q_9FOK, Q_OPEN,
		Q_DOORNR, Q_DOORCHG,
		Q_DOOROK:             rsp_len = 4'd2;
		Q_CLOSEP:             rsp_len = 4'd4;
		Q_STOP:               rsp_len = 4'd3;
		Q_1F, Q_SUBQ:         rsp_len = 4'd5;
		Q_1FCHG:              rsp_len = 4'd6;
		default:              rsp_len = 4'd1;
	endcase
endfunction

// sb is StatusSecondByte, door the door state of 81h/02 08, sq the answer of
// the subchannel Q read (sq_q): they are arguments because a function that
// reads a signal of the module is not what Quartus synthesises (it reported
// status_sb as never read and used zero).
function automatic [31:0] rsp_rec(input [4:0] c, input [2:0] k,
                                  input [7:0] sb, input [7:0] door,
                                  input [55:0] sq);
	begin
		rsp_rec = 32'd0;
		case(c)
		Q_NOTRDY:   rsp_rec = rec4(8'h00, 8'h09, 8'h00, 8'h00);
		Q_DCHG:     rsp_rec = rec4(8'h21, 8'h08, 8'h00, 8'h00);
		// SetStatusNoError pushes (0, StatusSecondByte(), 0, 0)
		Q_OK:       rsp_rec = rec4(8'h00, sb, 8'h00, 8'h00);
		Q_OK0:      rsp_rec = rec4(8'h00, 8'h00, 8'h00, 8'h00);
		Q_OPEN:     rsp_rec = (k == 3'd0) ? rec4(8'h00, 8'h09, 8'h00, 8'h00)
		                                  : rec4(8'h09, 8'h09, 8'h00, 8'h00);
		Q_CLOSEP:   case(k)
		            3'd0:    rsp_rec = rec4(8'h00, 8'h00, 8'h00, 8'h00);
		            3'd1:    rsp_rec = rec4(8'h11, 8'h00, 8'h00, 8'h00);
		            3'd2:    rsp_rec = rec4(8'h00, 8'h0d, 8'h00, 8'h00);
		            default: rsp_rec = rec4(8'h00, 8'h03, 8'h00, 8'h00);
		            endcase
		Q_DOORNR:   rsp_rec = (k == 3'd0) ? rec4(8'h00, 8'h09, 8'h00, 8'h00)
		                                  : rec4(8'h24, 8'h09, door, 8'h00);
		Q_DOORCHG:  rsp_rec = (k == 3'd0) ? rec4(8'h21, 8'h08, 8'h00, 8'h00)
		                                  : rec4(8'h24, sb, door, 8'h00);
		Q_DOOROK:   rsp_rec = (k == 3'd0) ? rec4(8'h00, sb, 8'h00, 8'h00)
		                                  : rec4(8'h24, sb, door, 8'h00);
		Q_RDNODISC: rsp_rec = rec4(8'h21, 8'h09, 8'h00, 8'h00);
		Q_PARAM:    rsp_rec = rec4(8'h21, 8'h01, 8'h00, 8'h00);
		Q_PLAY:     rsp_rec = rec4(8'h00, 8'h03, 8'h00, 8'h00);
		Q_9FERR:    rsp_rec = rec4(8'h21, 8'h00, 8'h00, 8'h00);
		Q_SEEKDONE: rsp_rec = rec4(8'h04, 8'h00, 8'h00, 8'h00);
		Q_DREADY:   rsp_rec = rec4(8'h22, 8'h00, 8'h00, 8'h00);
		Q_RDONE:    rsp_rec = rec4(8'h06, 8'h00, 8'h00, 8'h00);
		Q_LOST:     rsp_rec = rec4(8'h21, 8'h0f, 8'h00, 8'h00);
		Q_PAUSE:    rsp_rec = (k == 3'd0) ? rec4(8'h00, 8'h01, 8'h00, 8'h00)
		                                  : rec4(8'h12, 8'h00, 8'h00, 8'h00);
		Q_RESUME:   rsp_rec = (k == 3'd0) ? rec4(8'h00, 8'h00, 8'h00, 8'h00)
		                                  : rec4(8'h13, 8'h00, 8'h00, 8'h00);
		Q_9FOK:     rsp_rec = (k == 3'd0) ? rec4(8'h00, 8'h00, 8'h00, 8'h00)
		                                  : rec4(8'h1f, 8'h5f, 8'hfc, 8'h01);
		Q_STOP:     case(k)
		            3'd0:    rsp_rec = rec4(8'h00, 8'h00, 8'h00, 8'h00);
		            3'd1:    rsp_rec = rec4(8'h11, 8'h00, 8'h00, 8'h00);
		            default: rsp_rec = rec4(8'h00, 8'h0d, 8'h00, 8'h00);
		            endcase
		// 1Fh with parameter 3: the disc type byte is 41h because the disc has
		// a data track (21h without one), cdrom.cpp:826-848.
		Q_1F:       case(k)
		            3'd0:    rsp_rec = rec4(8'h00, 8'h00, 8'h00, 8'h00);
		            3'd1:    rsp_rec = rec4(8'h18, 8'h41, 8'h00, 8'h00);
		            3'd2:    rsp_rec = rec4(8'h19, 8'h00, 8'h00, 8'h00);
		            3'd3:    rsp_rec = rec4(8'h19, 8'h00, 8'h00, 8'h00);
		            default: rsp_rec = rec4(8'h20, 8'h00, 8'h00, 8'h00);
		            endcase
		Q_1FCHG:    case(k)
		            3'd0:    rsp_rec = rec4(8'h21, 8'h08, 8'h00, 8'h00);
		            3'd1:    rsp_rec = rec4(8'h00, 8'h00, 8'h00, 8'h00);
		            3'd2:    rsp_rec = rec4(8'h18, 8'h41, 8'h00, 8'h00);
		            3'd3:    rsp_rec = rec4(8'h19, 8'h00, 8'h00, 8'h00);
		            3'd4:    rsp_rec = rec4(8'h19, 8'h00, 8'h00, 8'h00);
		            default: rsp_rec = rec4(8'h20, 8'h00, 8'h00, 8'h00);
		            endcase
		// SetStatusSubQRead (cdrom.cpp:1482-1543): no error, then the track,
		// the time inside the track and the time on the disc, all in BCD, as
		// the calculation of sq_ph left them in sq_q.
		Q_SUBQ:     case(k)
		            3'd0:    rsp_rec = rec4(8'h00, 8'h00, 8'h00, 8'h00);
		            3'd1:    rsp_rec = rec4(8'h18, 8'h00, sq[55:48], 8'h00);
		            3'd2:    rsp_rec = rec4(8'h19, sq[47:40], sq[39:32], sq[31:24]);
		            3'd3:    rsp_rec = rec4(8'h19, 8'h00, sq[23:16], sq[15:8]);
		            default: rsp_rec = rec4(8'h20, sq[7:0], 8'h00, 8'h00);
		            endcase
		default: ;
		endcase
	end
endfunction


//----------------------------------------------------------------------------
// TRACK TABLE
//
// Format of the block the ARM sends (404 bytes, fixed, see
// arm/src/support/fmtowns/fmtowns.cpp):
//   0      first track (binary)
//   1      last track (binary)
//   2,3,4  lead-out m,s,f in BCD, lead-in included
//   5      valid
//   6,7    reserved
//   8+4*i  track i+1: ctrl, m, s, f   (ctrl 0x40 = data, 0x00 = audio)
//
// The tracks are in a memory of 99 32-bit words instead of 396 separate
// bytes: the emitter reads one per cycle, so one access only. The table is
// NOT cleared by rstn, like cd_size: a reset at the mount must not make the
// disk just inserted disappear.
//----------------------------------------------------------------------------
reg [31:0] toctrk [0:98];
reg  [7:0] toc_first, toc_last;   // in BCD: they go to the host as they are
reg  [7:0] toc_n;                 // the same number in BINARY, for counting
reg  [7:0] toc_lm, toc_ls, toc_lf;
reg        toc_valid;
reg [23:0] toc_acc;               // the three bytes of the track already arrived

// TOC emitter: the records do not all fit in the queue (42 tracks make 45
// records of 8 bytes = 360, the queue holds 252), so one is delivered at a
// time WHEN THERE IS ROOM, and the host takes them out as it goes. That is
// how the real drive works: the queue is a window, not a container.
reg        toc_emit;
reg  [7:0] toc_i;                 // 0=A0, 1=A1, 2=A2, 3+k = track k+1
reg  [7:0] toc_bcd;               // track number in BCD, counted by hand
reg        toc_wait;              // the wait cycle of the read (see below)

// REGISTERED read: an array of 99 words read combinationally becomes a
// 99:1 multiplexer of 32 bits. With the address registered the synthesiser
// makes a real memory.
//
// THE ADDRESS IS COMBINATIONAL ON toc_i, not a counter of its own. With a
// counter that advanced inside the emitter the address stayed one record
// behind whoever consumed it, because between "address presented" and "data
// available" there is one clock and the records came out one per cycle: every
// track from the second on would have carried the MSF of the one before. Tied
// to toc_i the address is right by construction and the wait cycle is enough
// dell'emettitore.
//
// SUBCHANNEL Q READ (command 06h, SetStatusSubQRead, cdrom.cpp:1482-1543).
// The answer is the track and the times of a position: while CDDA plays, the
// frame being played (never past the end of the range), otherwise the end of
// the last range played (CDDAEndTime). The track is the one the position is
// in (DiscTimeToTrackTime, discimg.cpp:1550-1563), taken from this table.
//
// Software waits on it. The CD BIOS of TownsOS (IO.SYS, INT 93h function 53h)
// reads it while CDDA plays, and Rayxanber plays a track up to the start of
// the next one and then loops until the track number changes (TITLE.EXP
// 0x1F24): the number becomes the next track when the playback reaches the
// end of the range. A constant "track 1" kept that loop going forever.
//
// The calculation is sequential and starts at the execution of the command:
// it walks the table one entry every three cycles (the read of toctrk is
// registered, and the start of the entry comes out of the ROMs of msf_t one
// clock after that), then turns the two times into minutes, seconds and
// frames by subtraction. At most about 530 cycles, against the 1250 of
// T_CMDDLY before any other command can execute: the records are in the
// queue before anything that follows them, as in the reference where they
// are pushed at once.
// 20 bits hold any time a command can ask for: BCD digits of up to 15 make at
// most 755040 frames.
localparam [3:0] SQ_IDLE = 4'd0, SQ_ADR = 4'd1, SQ_CMP = 4'd2, SQ_END  = 4'd3,
                 SQ_MIN  = 4'd4, SQ_SEC = 4'd5, SQ_OUT = 4'd6, SQ_DONE = 4'd7,
                 SQ_RD   = 4'd8;
reg  [3:0] sq_ph;
reg  [6:0] sq_i;             // entry of the table being compared
reg [19:0] sq_tf;            // the position, in frames with the lead-in
reg [19:0] sq_beg;           // start of the track found, same unit
reg  [6:0] sq_trk;           // track found, binary; 0 = none
reg [19:0] sq_rel, sq_abs;   // the two times, then what is left of them
reg  [7:0] sq_rm, sq_am;     // minutes counted
reg  [5:0] sq_rs, sq_as;     // seconds counted
reg [55:0] sq_q;             // BCD: track, rel m s f, abs m s f
// The scan owns the read address of the table: the TOC emitter is stopped by
// the execution of every command, so the two never run together.
wire       sq_scan  = (sq_ph == SQ_ADR) || (sq_ph == SQ_RD) || (sq_ph == SQ_CMP);
wire [6:0] toc_radr = sq_scan ? sq_i : ((toc_i >= 8'd3) ? (toc_i[6:0] - 7'd3) : 7'd0);
reg [31:0] toc_rdat;
always @(posedge clk) toc_rdat <= toctrk[toc_radr];

initial begin
	toc_first = 8'h01; toc_last = 8'h00; toc_n = 8'd0; toc_valid = 1'b0;
	toc_lm = 8'h00; toc_ls = 8'h00; toc_lf = 8'h00; toc_acc = 24'd0;
end

always @(posedge clk) begin
	if(toc_wr) begin
		case(toc_addr)
			9'd0: toc_first <= toc_dat;
			9'd1: toc_last  <= toc_dat;
			9'd2: toc_lm    <= toc_dat;
			9'd3: toc_ls    <= toc_dat;
			9'd4: toc_lf    <= toc_dat;
			9'd5: toc_valid <= (toc_dat != 8'd0);
			9'd6: toc_n     <= toc_dat;   // number of tracks in binary
			default: if(toc_addr >= 9'd8 && toc_addr < 9'd404) begin
				// the first three bytes accumulate, the fourth writes the word.
				// The index is (toc_addr-8)>>2, which is (toc_addr>>2)-2 because
				// 8 is a multiple of 4: so it stays on 7 bits, as many as an
				// array of 99 words wants.
				if(toc_addr[1:0] == 2'b11)
					toctrk[toc_addr[8:2] - 7'd2] <= {toc_dat, toc_acc};
				else
					toc_acc <= {toc_dat, toc_acc[23:8]};
			end
		endcase
	end
end

//----------------------------------------------------------------------------
// Access decoding. The pops consume ONE byte per read cycle: edge detect on
// the falling edge, never on the level.
//----------------------------------------------------------------------------
wire       ioacc = cs & rd;
reg        ioacc_d;
wire       pop_sta = ioacc_d & ~ioacc & (addr == 4'h2);
wire       pop_dat = ioacc_d & ~ioacc & (addr == 4'h4);

reg        wr_d;
wire       wpulse = (cs & wr) & ~wr_d;

//----------------------------------------------------------------------------
// RING OF SECTORS.
//
// In Tsugaru the sector is read from the image inside the callback, at no cost.
// Here it comes from the ARM, which is Linux and is not real time, so it is
// asked for in advance: the ARM pushes sectors into a ring of eight while the
// host is still using the previous one. It is the mechanism of the MiSTer CD
// cores (up to four buffers filled ahead for data, eight for CD-DA), and the
// ring keeps the delay of the ARM out of every window in which the host waits
// for something. Eight sectors are 107 ms of CD-DA: with four (53 ms) a pause
// of the ARM loop beyond 27-53 ms emptied the ring, and every 1/44100 s tick
// with the slot empty is lost (the audio holds its last sample and the
// position falls behind: crackle, late music).
//
// The ARM is told the first sector once, with cd_out and its handshake bit;
// from there it walks by itself, as it does for the other CD cores, and the
// flow control is cd_data_ready, which it reads before every delivery.
//----------------------------------------------------------------------------
localparam [13:0] SEC_LAST = 14'd2351;

reg [19:0] fetch_lba;             // next sector the ARM has to deliver (at most rd_end+1: cd_data_ready)
reg [48:0] cd_out_r;
assign cd_out = cd_out_r;

reg  [2:0] fill_slot;             // slot the ARM is filling
reg  [2:0] rd_slot;               // slot the host is consuming
reg  [7:0] slot_full;             // slots that hold a valid sector
// A delivery belongs to this read only if, when it started, the ARM had
// already read the current request (cd_ack). Without this: the ARM decides to
// send a sector, and while it is reading it from the card a new read command
// arrives; the sector it then pushes is the one of the PREVIOUS read, and the
// ring would take it as the first sector of the new one. Nothing would report
// an error: the host would simply get the wrong data.
reg        dlv_ok;
// Flow control: there is room only if the slot being filled is free, the ARM
// has acknowledged the request, and the sector is still inside the read.
assign cd_data_ready = cd_ack && !slot_full[fill_slot] && (fetch_lba <= rd_end);
// The sector the host needs is in. fill_slot and rd_slot both move by one and
// the filling stops on a full slot, so the order of the ring already
// guarantees that the reading slot holds exactly sector rd_lba.
wire       sec_ready = slot_full[rd_slot];

reg [11:0] byteidx;               // byte inside the sector being transferred
reg  [9:0] skip;                  // bytes to drop at the head of the raw sector
reg [11:0] last_l;                // last useful byte of the format
reg [11:0] xf_last;               // last byte to hand to the DMA (count clamp)

// DMA transfer of one sector. In Tsugaru it is one line inside the callback;
// here it is the byte by byte handshake with the DMAC.
localparam [1:0] XF_IDLE = 2'd0, XF_DRQ = 2'd1, XF_WAIT = 2'd2, XF_LAST = 2'd3;
reg  [1:0] xf;
reg        drq_r;
reg        secend_r;

//----------------------------------------------------------------------------
// Disk presence. The mount pulse also comes at EJECT, and at that instant the
// size is zero: that is how the two are told apart.
// Not cleared by rstn: the reset of the menu must not make the disk vanish.
//----------------------------------------------------------------------------
// SIZE OF ITS OWN SLOT, latched at the mount pulse.
//
// `mist_imgsize` is a bus SHARED by all the slots: it reflects the last image
// mounted on ANY slot, floppy and hard disk included. An earlier version of
// this module read it LIVE, and with the CD alone mounted it worked -- but
// mounting a floppy after removing the CD, the CD would have looked present
// again and the TOC would have been computed again on the size of the floppy.
// MiST8877 latches it per slot for the same reason (`imgsz[mi] <=
// mist_imgsize[31:0]` inside `if(mist_mounted[mi])`).
//
// The latch is NOT cleared by rstn: the reset of the OSD must not make the
// disk vanish. It is the part to keep of the earlier version -- losing the
// presence of the disk on a reset made every query answer "drive not ready",
// and it was why one launch started and the next did not.
//
// Eject still works: the top makes a mount with size zero, which clears the
// latch here.
reg [31:0] cd_size;
initial cd_size = 32'd0;
always @(posedge clk) if(mist_mounted) cd_size <= mist_imgsize[31:0];

initial present_img = 1'b0;
always @(posedge clk) present_img <= (cd_size != 32'd0);

// DISC CHANGED. Tsugaru sets it when an image is loaded at run time
// (LoadDiscImage, cdrom.cpp:575-587) and the first status command reports 21 08
// and clears it (1384-1398). A reset clears it (State::Reset, cdrom.cpp:102,
// called by PowerOn and by the machine Reset), and at start-up Tsugaru opens the
// disc without setting it and then resets (towns.cpp:170 and 365): a boot with
// the disc already in never sees 21 08. Here a mount always resets the core
// (FmTowns.sv, mount reset), so the flag is cleared by rstn like in Tsugaru.
// Before, it survived the reset and the first GETSTATE of the boot ROM got
// 21 08, which the ROM driver turns into a "media changed" error (@1FDD5B).
reg disc_chg, disc_chg_clr;
always @(posedge clk or negedge rstn) begin
	if(!rstn)                                      disc_chg <= 1'b0;
	else if(mist_mounted && mist_imgsize != 64'd0) disc_chg <= 1'b1;
	else if(disc_chg_clr)                          disc_chg <= 1'b0;
end

//----------------------------------------------------------------------------
// LEAD-OUT OF THE TOC, computed from the real size of the image.
//
// It was the constant 59:00:00, that is 265,350 sectors. On Splatterhouse the
// image is 649,857,600 bytes = 276,300 sectors of 2352, which in MSF is
// 61:26:00: the disk was declared shorter by almost a fifth, and whoever
// reads the TOC to know where the media ends received a false number.
// Tsugaru (SetStatusQueueForTOC) wants HSGtoMSF(numSectors + 150) in BCD.
//
// The computation is done once only, at the mount, with a sequential
// shift-subtract divider: 32 cycles per division, three divisions, plus the
// conversion to BCD. At the mount nothing is in flight, so the cost does not
// show.
//----------------------------------------------------------------------------
localparam [2:0] LO_IDLE = 3'd0, LO_D2352 = 3'd1, LO_D4500 = 3'd2,
                 LO_D75  = 3'd3, LO_BCD   = 3'd4, LO_DONE  = 3'd5;

reg  [2:0]  lo_st;
// Widths: what the values can reach, so every register holds the same value
// as at 32 bits. lo_div is 2352, 4500 or 75. lo_rem < lo_div <= 4500 before
// every step (13 bits; shifted in, at most 8999: 14 bits). lo_quo: a partial
// quotient is at most the final one, the largest (2^32-1)/2352 = 1826091,
// and lo_quo + 150 too, below 2^21. lo_min is the quotient by 4500: <= 405.
// Seconds and frames are lo_quo and lo_rem of the last division, unchanged
// until LO_BCD reads them.
reg [31:0]  lo_num;
reg [12:0]  lo_div, lo_rem;
reg [20:0]  lo_quo;
reg  [5:0]  lo_i;
reg  [8:0]  lo_min;                   // binary during the computation
reg [31:0]  lo_size_done;             // size being converted (taken at the start of the computation)
reg  [7:0]  lo_mb, lo_sb, lo_fb;      // result in BCD
reg  [1:0]  lo_bcdsel;

// binary->BCD conversion for values < 100, by subtractions: at most 9 rounds
function automatic [7:0] to_bcd(input [31:0] v);
	reg [3:0] hi;
	reg [7:0] lo;
	begin
		if(v >= 32'd90)      begin hi = 4'd9; lo = v[7:0] - 8'd90; end
		else if(v >= 32'd80) begin hi = 4'd8; lo = v[7:0] - 8'd80; end
		else if(v >= 32'd70) begin hi = 4'd7; lo = v[7:0] - 8'd70; end
		else if(v >= 32'd60) begin hi = 4'd6; lo = v[7:0] - 8'd60; end
		else if(v >= 32'd50) begin hi = 4'd5; lo = v[7:0] - 8'd50; end
		else if(v >= 32'd40) begin hi = 4'd4; lo = v[7:0] - 8'd40; end
		else if(v >= 32'd30) begin hi = 4'd3; lo = v[7:0] - 8'd30; end
		else if(v >= 32'd20) begin hi = 4'd2; lo = v[7:0] - 8'd20; end
		else if(v >= 32'd10) begin hi = 4'd1; lo = v[7:0] - 8'd10; end
		else                 begin hi = 4'd0; lo = v[7:0];         end
		to_bcd = {hi, lo[3:0]};
	end
endfunction

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		lo_st  <= LO_IDLE;
			lo_mb  <= 8'h3b; lo_sb <= 8'h00; lo_fb <= 8'h00;  // 59:00:00 until it is known
		lo_num <= 32'd0; lo_div <= 13'd0; lo_quo <= 21'd0; lo_rem <= 13'd0;
		lo_i   <= 6'd0;
		lo_min <= 9'd0;
		lo_bcdsel <= 2'd0;
		lo_size_done <= 32'd0;
	end
	else begin
		case(lo_st)
		LO_IDLE: begin
			// `cd_size` is looked at, that is the size LATCHED FROM ITS OWN
			// SLOT, not the shared bus: otherwise mounting a floppy after the
			// CD would compute the lead-out of the CD again on the size of the
			// floppy. The EDGE of mist_mounted is not waited for -- that pulse
			// can fall while the core is still in reset and get lost, and the
			// lead-out would stay at the fallback value. It is compared instead
			// with the one already converted: it covers the mount during the
			// reset and the change of disk, and does not compute again forever.
			if(present && (cd_size != 32'd0)
			   && (cd_size != lo_size_done)) begin
				lo_size_done <= cd_size;   // read only in LO_IDLE: the value LO_BCD stored before
				lo_num <= cd_size;
				lo_div <= 13'd2352;
				lo_quo <= 21'd0;
				lo_rem <= 13'd0;
				lo_i   <= 6'd32;
				lo_st  <= LO_D2352;
			end
		end

		LO_D2352, LO_D4500, LO_D75: begin
			if(lo_i != 6'd0) begin
				// one division step: remainder = remainder<<1 | bit, then subtract
				if({lo_rem, lo_num[31]} >= {1'b0, lo_div}) begin
					lo_rem <= 13'({lo_rem, lo_num[31]} - {1'b0, lo_div});
					lo_quo <= {lo_quo[19:0], 1'b1};
				end
				else begin
					lo_rem <= {lo_rem[11:0], lo_num[31]};
					lo_quo <= {lo_quo[19:0], 1'b0};
				end
				lo_num <= {lo_num[30:0], 1'b0};
				lo_i   <= lo_i - 6'd1;
			end
			else begin
				case(lo_st)
				LO_D2352: begin
// total sectors -> +150 -> divided by 4500 (minutes)
					lo_num <= {11'd0, lo_quo + 21'd150};
					lo_div <= 13'd4500;
					lo_quo <= 21'd0;
					lo_rem <= 13'd0;
					lo_i   <= 6'd32;
					lo_st  <= LO_D4500;
				end
				LO_D4500: begin
					lo_min <= lo_quo[8:0];
					lo_num <= {19'd0, lo_rem};      // remainder -> seconds
					lo_div <= 13'd75;
					lo_quo <= 21'd0;
					lo_rem <= 13'd0;
					lo_i   <= 6'd32;
					lo_st  <= LO_D75;
				end
				default: begin
					// seconds = lo_quo, frames = lo_rem: LO_BCD reads them as they are
					lo_st  <= LO_BCD;
				end
				endcase
			end
		end

		LO_BCD: begin
			// the minutes saturate at 99: beyond that, two-digit BCD does not
			// exist and a meaningless byte would come out. A CD never gets
			// there (80 full minutes make 69:41), but a wrong image does.
			lo_mb <= (lo_min > 9'd99) ? 8'h99 : to_bcd({23'd0, lo_min});
			lo_sb <= to_bcd({11'd0, lo_quo});   // seconds, < 60
			lo_fb <= to_bcd({19'd0, lo_rem});   // frames, < 75
			lo_st <= LO_IDLE;
		end

		default: lo_st <= LO_IDLE;
		endcase
	end
end

//----------------------------------------------------------------------------
// Register read (IOReadByte, cdrom.cpp:304-408)
//----------------------------------------------------------------------------
wire [7:0] mstatus = {f_SIRQ, f_DEI, f_STSF, f_DTSF, 2'b00, staq_ne, f_DRY};

// ONE read of the sector buffer. The two outputs (port 0x4C4 for the CPU and
// drdat for the DMA) read the SAME address, byteidx: written as two separate
// expressions the synthesiser duplicated the memory.
wire [7:0] sec_rdata;

// An empty status queue and 0x4C4 without a CPU transfer read FFh, as Tsugaru
// (the two cases fall through to the "return 0xff" at the end of IOReadByte).
assign rddat = (addr == 4'h0) ? mstatus              :
               (addr == 4'h2) ? (!staq_ne ? 8'hff :
                                 staq_rd[1:0] == 2'd0 ? staq_word[7:0]   :
                                 staq_rd[1:0] == 2'd1 ? staq_word[15:8]  :
                                 staq_rd[1:0] == 2'd2 ? staq_word[23:16] :
                                                        staq_word[31:24]) :
               (addr == 4'h4) ? (f_STSF ? sec_rdata : 8'hff) : 8'hff;
assign doe   = ioacc;
assign drdat = sec_rdata;
assign drq   = drq_r;
assign secend       = secend_r;
assign mist_busyout = sch_on || (xf != XF_IDLE);

// Interrupt towards the PIC. It is the request latch of the CD: it goes up
// where Tsugaru calls SetInterruptRequestBit(TOWNSIRQ_CDROM,true) and it goes
// down only on a write of 0x4C0 that leaves both SIRQ and DEI low
// (cdrom.cpp:196-212). The PIC of this machine is programmed level triggered
// by the ROM (ICW1=19h), and in level mode a PIC looks at the line, so the
// line must stay up while the request stands.
assign irq = cd_irr;

//----------------------------------------------------------------------------
// Sector format by opcode: offset and length inside the sector that comes
// from the HPS.
//   MODE1 (0x02): 2048 bytes from +16
//   MODE2 (0x01): 2336 bytes from +16
//   RAW   (0x03): 2340 bytes from +12
// THE CUTS ARE THOSE OF discimg.cpp, VERIFIED ON TWO INDEPENDENT SOURCES.
//   Tsugaru src/discimg/discimg.h:58-60
//       MODE1_BYTES_PER_SECTOR=2048  MODE2_BYTES_PER_SECTOR=2336
//       RAW_BYTES_PER_SECTOR  =2340
//   and the bodies in discimg.cpp: MODE1 skips 16 and copies 2048; MODE2 skips
//   16 and copies 2336; RAW skips 12 and copies 2340. In all three offset +
//   length makes exactly 2352.
//
// Here there were offset 0 / 2352 for RAW and offset 4 / 2336 for MODE2, with
// a note saying: "twelve bytes fewer than those programmed leave the DMA
// count without an end". That note was WRONG, and the number that disproves
// it comes from the CD driver of TownsOS read from the disk image (IO.SYS,
// path of the RAWREAD command 63h):
//       @4451  mov byte [3C],63h
//       @442E  mov ax,0923h ; call 497B   -> out 0A2h/0A3h = DMA count
// 0x0923 = 2339, that is 2340 bytes programmed, not 2352. Delivering 2352
// gave TWELVE TOO MANY against the count; with 2340 the count closes exactly.
// For comparison, the same driver programs 0x07FF = 2048 bytes for MODE1READ
// 62h (@43D6), which is the 16/2048 cut already right.
wire  [4:0] fmt_off  = (cmd_op == OP_RAWREAD) ? 5'd12 : (cmd_op == OP_MD2READ) ? 5'd16   : 5'd16;
wire [11:0] fmt_last = (cmd_op == OP_RAWREAD) ? 12'd2339 : (cmd_op == OP_MD2READ) ? 12'd2335 : 12'd2047;

// MSF in BCD -> LBA, with the 150 lead-in sectors.
function automatic [31:0] msf2lba(input [7:0] m, input [7:0] s, input [7:0] f);
	reg [31:0] v;
	begin
		v = (({28'd0,m[7:4]}*32'd10 + {28'd0,m[3:0]}) * 32'd60 + ({28'd0,s[7:4]}*32'd10 + {28'd0,s[3:0]})) * 32'd75 + ({28'd0,f[7:4]}*32'd10 + {28'd0,f[3:0]});
		msf2lba = (v >= 150) ? (v - 150) : 32'd0;
	end
endfunction
function automatic [31:0] msf2f(input [7:0] m, input [7:0] s, input [7:0] f);
	msf2f = (({28'd0,m[7:4]}*32'd10 + {28'd0,m[3:0]}) * 32'd60 + ({28'd0,s[7:4]}*32'd10 + {28'd0,s[3:0]})) * 32'd75 + ({28'd0,f[7:4]}*32'd10 + {28'd0,f[3:0]});
endfunction

//----------------------------------------------------------------------------
// SECTOR BUFFER FILL.
// The sector arrives PUSHED by the ARM on the download channel with an index of
// our own (252), so the bytes are ours by construction, and hps_io zeroes
// ioctl_addr at every opening (sys/hps_io.sv:663-676): the address is already
// the offset inside the sector.
//
// dlv_ok is the "this delivery is ours" marker: it is taken at the byte with
// address zero, which is the first of a delivery, and only if the ARM had
// already read the current request. A delivery that was in flight when a new
// read started, or one decided before it, is dropped whole.
//----------------------------------------------------------------------------
wire        fill_en  = !slot_full[fill_slot];
wire [11:0] fill_abs = cd_addr[11:0];
wire [12:0] fill_idx = {1'b0, fill_abs} - {3'b000, skip};
// dlv_ok is registered at the byte with address zero, so on that very byte it
// still holds the value of the previous delivery (zero: cleared at its end and
// by ring_start). The decision it is taking is the one to use for byte zero
// itself. Before, byte zero was never written: harmless for data (skip = 16
// drops it), but for CD-DA (skip = 0) it is the low byte of the first left
// sample, which kept the stale byte left in the slot: a click on every
// sector, 75 a second, under the music.
wire        dlv_now  = (cd_addr == 14'd0) ? (cd_ack && fill_en) : dlv_ok;
wire        fill_ok  = cd_wr && fill_en && dlv_now &&
                       (fill_abs >= {2'b00, skip}) && (fill_idx <= {1'b0, last_l});

// WRITE INTO THE SECTOR BUFFER with address, data and write enable REGISTERED:
// a memory addressed by an expression is at the limit of what can be inferred,
// and when the synthesiser gives up it becomes 2352x8 flip-flops, as the
// other CD cores avoid too. The clock of delay it costs does not matter: the
// host reads the buffer only after the delivery is over.
reg [14:0] sec_waddr;             // {slot, offset}: eight slots of 4096
reg  [7:0] sec_wdata;
reg        sec_wr;

always @(posedge clk) begin
	sec_wr    <= fill_ok;
	// Address = slot plus offset inside the sector. Slots are aligned to 4096
	// instead of 2352 so that the address is a concatenation and not a
	// multiplication: it costs 6,6 KB more of block RAM on a device that has
	// 5570 Kbit, and it takes a multiplier out of the write path.
	sec_waddr <= {fill_slot, fill_idx[11:0]};
	sec_wdata <= cd_dat;
end

// Sector buffer RAM INSTANTIATED, not inferred from an array: it is the dpram
// of the PSX core (rtl/lib/dpram.v), that is a wrapper on altsyncram. Write on
// port A with everything registered, read on port B; the read address is
// registered inside (address_reg_b = CLOCK1), so the data comes one clock
// after byteidx changes -- and between two bytes of the DMA handshake there are
// always at least three clocks.
// 15 address bits = eight slots of 4096 cells: the ring of sectors.
dpram #(.addr_width(15), .data_width(8)) secbuf (
	.clock_a(clk),   .clken_a(1'b1), .address_a(sec_waddr),        .data_a(sec_wdata),
	.wren_a(sec_wr), .q_a(),
	// port B: the audio fetch while it runs (the host transfers are idle while
	// CDDA plays: a read command stops CDDA first, cdrom.cpp:709), the host
	// transfer otherwise
	.clock_b(clk),   .clken_b(1'b1), .address_b((cdda_fs != 3'd0) ? {rd_slot,cdda_baddr} : {rd_slot,byteidx}), .data_b(8'h00),
	.wren_b(1'b0),   .q_b(sec_rdata));

//============================================================================
// Body: the state machine of TownsCDROM.
//
// ORDER INSIDE THE CYCLE. Tsugaru runs the CPU and the device callbacks one
// after the other, so every cycle here is one of those orders, chosen where it
// matters:
//   - the clearing of SIRQ and DEI by a write of 0x4C0 comes FIRST, so a status
//     raised by an event of this same cycle is not thrown away;
//   - everything else of the ports comes AFTER the event: a command written now
//     replaces the scheduled callback (that is what ExecuteCDROMCommand does),
//     a byte read now comes from the queue as it was before the event.
//============================================================================
integer i, k;

// Working variables of the cycle (blocking, like the pointers of the queue)
reg        fire;
reg        sirq_c, dei_c, irr_c, dtsf_c;
reg        ev_exec, par_clr, par_keep;
reg        q_clr, rst_q, t_push;
reg  [4:0] q_code;
reg [31:0] t_rec0, t_rec1;
reg        xf_start, xf_abort;
reg        sch_set;
reg [TW-1:0] sch_val;
reg  [8:0] w, r;
reg  [3:0] np, pn;
reg  [2:0] pk;
reg  [1:0] ptn;
reg  [4:0] pcode;
reg [31:0] pt0, pt1;
reg  [7:0] ntrk;
reg        dchg_rep;

// Start of a read: the ring is emptied and the ARM is told the first sector.
// The handshake bit changes state, and the ARM counts those changes.
task automatic ring_start(input [19:0] lba);
	begin
		fetch_lba       <= lba;
		slot_full       <= 8'h00;
		fill_slot       <= 3'd0;
		rd_slot         <= 3'd0;
		dlv_ok          <= 1'b0;
		cd_out_r[31:0]  <= {12'd0, lba};
		cd_out_r[47:32] <= 16'd0;
		cd_out_r[48]    <= ~cd_out_r[48];
	end
endtask

// Start and end of the read range, in frames, as the command asked for them.
// msf_frames is msf2f with its products in M10K ROMs: the value comes one
// clock after parq, and the command runs T_CMDDLY (50 us) after its last
// parameter.
wire [31:0] msf_beg, msf_end;
msf_frames msf_b (.clk(clk), .m(parq[0]), .s(parq[1]), .f(parq[2]), .frames(msf_beg));
msf_frames msf_e (.clk(clk), .m(parq[3]), .s(parq[4]), .f(parq[5]), .frames(msf_end));

// The sector being read is still on the disc. The lead-out of the track table
// is where the disc ends, and the ARM works it out for every format it opens
// (.img, .cue, .chd), so it is the right measure here.
//
// IT MATTERS BECAUSE OF THE ARM: asked for a sector past the end of the image
// it stops delivering (fmtowns_poll: "drv_lba >= toc.end -> drv_play = 0"), and
// this side would wait for a sector that will never come, with DTSF high and
// the boot ROM spinning on it with no way out. Tsugaru reads past the end and
// gets an empty vector, so it transfers no byte and goes on to the next sector;
// that is what happens here too.
// (msf_frames: one clock after toc_lm/ls/lf, which arrive as bytes 2-4 of the
// table, before toc_valid in byte 5.)
wire [31:0] lead_lba;
msf_frames msf_l (.clk(clk), .m(toc_lm), .s(toc_ls), .f(toc_lf), .frames(lead_lba));
wire        rd_inrange = toc_valid ? (({12'd0, rd_lba} + 32'd150) < lead_lba) : 1'b1;

// Start of the table entry the subchannel Q scan is comparing, and the
// lead-out that closes the last track: the one of the ARM or, without its
// table, the one computed from the size of the image (the TOC read then gives
// one data track from 00:02:00). Both in frames with the lead-in.
// sq_tbeg comes out of the ROMs of msf_t one clock after toc_rdat (the scan
// has a state for it, SQ_RD): in logic, msf2f from the output register of
// the table to sq_beg was the longest path of the core, two DSP blocks and
// the shift-and-add of the BCD digits between two registers. The lead-out
// from the image size (lo_*) is set once, at the mount.
wire [31:0] sq_tbeg;
msf_frames msf_t (.clk(clk), .m(toc_rdat[15:8]), .s(toc_rdat[23:16]), .f(toc_rdat[31:24]), .frames(sq_tbeg));
wire [31:0] lo_frames;
msf_frames msf_o (.clk(clk), .m(lo_mb), .s(lo_sb), .f(lo_fb), .frames(lo_frames));
wire [31:0] sq_lead = toc_valid ? lead_lba : lo_frames;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		f_DRY<=1'b1; f_SIRQ<=1'b0; f_DEI<=1'b0; f_STSF<=1'b0; f_DTSF<=1'b0;
		ena_sirq<=1'b0; ena_dei<=1'b0; cd_irr<=1'b0;
		dma_tr<=1'b0; cpu_tr<=1'b0; wait_dts<=1'b0;
		lid_open<=1'b0; lid_locked<=1'b0;
		// CDDAEndTime starts at 00:02:00 without the lead-in (State::Reset,
		// cdrom.cpp:104): it is what the subchannel Q reports before any play.
		cdda_st<=CDDA_IDLE; cdda_pos<=20'd0; cdda_beg<=20'd0; cdda_end<=20'd150;
		sq_ph<=SQ_IDLE; sq_i<=7'd0; sq_tf<=20'd0; sq_beg<=20'd0; sq_trk<=7'd0;
		sq_rel<=20'd0; sq_abs<=20'd0; sq_rm<=8'd0; sq_am<=8'd0; sq_rs<=6'd0; sq_as<=6'd0;
		sq_q<=56'd0;
		cdda_rep<=1'b0; cdda_tmr<='0;
		cdda_acc<=24'd0; cdda_fs<=3'd0; cdda_idx<=12'd0;
		cdda_b0<=8'h00; cdda_b1<=8'h00; cdda_b2<=8'h00; cdda_l<=16'h0000; cdda_r<=16'h0000;
		cmd<=8'h00; cmd_recv<=1'b0; nparam<=4'd0;
		for(i=0;i<8;i=i+1) parq[i] <= 8'h00;
		sch_on<=1'b0; sch_tmr<='0; dly_exec<=1'b0;
		rd_lba<=20'd0; rd_end<=20'd0;
		staq_wr<=9'd0; staq_rd<=9'd0; staq_word<=32'd0;
		pr_code<=Q_NONE; pr_k<=3'd0; pr_n<=4'd0;
		pr_t0<=32'd0; pr_t1<=32'd0; pr_tn<=2'd0;
		toc_emit<=1'b0; toc_i<=8'd0; toc_wait<=1'b0; toc_bcd<=8'h01;
		fetch_lba<=20'd0; fill_slot<=3'd0; rd_slot<=3'd0; slot_full<=8'h00;
		dlv_ok<=1'b0;
		byteidx<=12'd0; skip<=10'd16; last_l<=12'd2047; xf_last<=12'd2047;
		xf<=XF_IDLE; drq_r<=1'b0; secend_r<=1'b0;
		ioacc_d<=1'b0; wr_d<=1'b0;
		disc_chg_clr<=1'b0;
	end
	else begin
		ioacc_d  <= ioacc;
		wr_d     <= cs & wr;
		secend_r <= 1'b0;

		w = staq_wr;  r = staq_rd;
		q_clr = 1'b0; q_code = Q_NONE; rst_q = 1'b0;
		t_push = 1'b0; t_rec0 = 32'd0; t_rec1 = 32'd0;
		ev_exec = 1'b0; par_clr = 1'b0; par_keep = 1'b0;
		xf_start = 1'b0; xf_abort = 1'b0;
		sch_set = 1'b0; sch_val = '0;
		dchg_rep = 1'b0;
		fire   = sch_on && (sch_tmr == '0);
		sirq_c = f_SIRQ; dei_c = f_DEI; irr_c = cd_irr; dtsf_c = f_DTSF;

		//====================================================================
		// 0x4C0 write, the part that clears (cdrom.cpp:196-212)
		//====================================================================
		if(wpulse && addr == 4'h0) begin
			if(wrdat[7]) sirq_c = 1'b0;
			if(wrdat[6]) dei_c  = 1'b0;
			if((wrdat[7] || wrdat[6]) && !sirq_c && !dei_c) irr_c = 1'b0;
			f_SIRQ <= sirq_c;
			f_DEI  <= dei_c;
			cd_irr <= irr_c;
		end

		//====================================================================
		// Sectors pushed by the ARM. It comes before the events so that the
		// start of a read, which empties the ring, always wins over a delivery
		// that was still in flight.
		//====================================================================
		if(cd_wr) begin
			if(cd_addr == 14'd0) dlv_ok <= cd_ack && fill_en;
			else if(cd_addr == SEC_LAST && dlv_ok && fill_en) begin
				slot_full[fill_slot] <= 1'b1;
				fill_slot <= fill_slot + 3'd1;
				dlv_ok    <= 1'b0;
				// CD-DA WITH REPEAT: the sector after the last one of the range
				// is its first one. The ring is no longer emptied at the end of
				// the range: the filler goes on from cdda_beg (a new request to
				// the ARM, which repositions on it, fmtowns_poll), so when the
				// consumer wraps the beginning is already in the ring, as the
				// play pointer of the reference wraps on a wave that is all
				// there (cdrom.cpp:1969-1971). Before, the ring was restarted at
				// the wrap and 5-7 ms of audio were lost at every pass of a
				// looping piece. rd_end is cdda_end - 1 (OP_CDDAPLAY). The
				// request drops cd_ack until the ARM has read it, so no sector
				// of the old position can enter (dlv_now at byte zero).
				if(cdda_loop && fetch_lba == rd_end) begin
					fetch_lba       <= cdda_beg;
					cd_out_r[31:0]  <= {12'd0, cdda_beg};
					cd_out_r[47:32] <= 16'd0;
					cd_out_r[48]    <= ~cd_out_r[48];
				end
				else fetch_lba <= fetch_lba + 20'd1;
			end
		end

		//====================================================================
		// CD-DA polling, UpdateCDDAStateInternal (cdrom.cpp:114-128), every
		// frame (1/75 s): a range played to its end becomes STOPPING, and
		// STOPPING becomes ENDED at the next tick. Both at the tick, as there:
		// from the moment the range is used up until ENDED, the second byte of
		// the status stays 03 and the subchannel Q gives the end of the range,
		// for one to two frames. Software polls for that: when a range stops
		// where the next track begins, it is the only moment the number of the
		// next track is read (Rayxanber, TITLE.EXP 0x1F24). Before, STOPPING
		// came at once and ENDED at a timer running on its own, so the window
		// lasted anything from one cycle to one frame.
		// With the repeat flag a range never ends (the consumer wraps), unless it
		// is empty (CDDAWaveSize == 0 -> STOPPING). The position is moved by the
		// audio consumer below, not by this timer.
		//====================================================================
		if(cdda_tmr != '0) cdda_tmr <= cdda_tmr - 1'd1;
		else begin
			cdda_tmr <= T_FRAME;
			if(cdda_st == CDDA_PLAYING && cdda_pos >= cdda_end &&
			   !(cdda_rep && cdda_end > cdda_beg)) cdda_st <= CDDA_STOPPING;
			else if(cdda_st == CDDA_STOPPING)     cdda_st <= CDDA_ENDED;
		end

		//====================================================================
		// CD-DA audio consumer (AddWaveForNumSamples): one sample per tick from
		// the slot being read, four bytes L lo, L hi, R lo, R hi. The RAM has
		// the read address registered, so the byte addressed in one step is on
		// sec_rdata in the next. A tick with the slot still empty is lost: the
		// audio and the position both wait for the sector (the ring holds eight
		// sectors, 107 ms). At the end of the range the position is at
		// cdda_end: with the repeat flag it goes back to the beginning and the
		// reading goes on in the ring, which the filler has already gone on
		// filling from cdda_beg (the play pointer wraps, AddWaveForNumSamples);
		// otherwise nothing is added any more, the output is silence, and the
		// polling above stops the play.
		//====================================================================
		cdda_acc <= cdda_sum[23:0];
		if(cdda_st != CDDA_PLAYING) cdda_fs <= 3'd0;
		else begin
			case(cdda_fs)
			3'd0: begin
				if(cdda_pos >= cdda_end) begin
					if(cdda_rep && cdda_end > cdda_beg) begin
						cdda_pos <= cdda_beg;
						cdda_idx <= 12'd0;
					end
					else begin cdda_l <= 16'h0000; cdda_r <= 16'h0000; end
				end
				else if(cdda_sum[24] && sec_ready) cdda_fs <= 3'd1;
			end
			3'd1: cdda_fs <= 3'd2;                              // idx   addressed
			3'd2: begin cdda_b0 <= sec_rdata; cdda_fs <= 3'd3; end   // idx   read, idx+1 addressed
			3'd3: begin cdda_b1 <= sec_rdata; cdda_fs <= 3'd4; end   // idx+1 read, idx+2 addressed
			3'd4: begin cdda_b2 <= sec_rdata; cdda_fs <= 3'd5; end   // idx+2 read, idx+3 addressed
			3'd5: begin
				cdda_l  <= {cdda_b1, cdda_b0};
				cdda_r  <= {sec_rdata, cdda_b2};
				cdda_fs <= 3'd0;
				if(cdda_idx == 12'd2348) begin
					// sector used up: the slot goes back to the filler, one frame on
					cdda_idx <= 12'd0;
					slot_full[rd_slot] <= 1'b0;
					rd_slot  <= rd_slot + 3'd1;
					cdda_pos <= cdda_pos + 20'd1;
				end
				else cdda_idx <= cdda_idx + 12'd4;
			end
			default: cdda_fs <= 3'd0;
			endcase
		end

		//====================================================================
		// THE SCHEDULED CALLBACK OF THE DEVICE
		//====================================================================
		if(fire) begin
			sch_on <= 1'b0;

			if(dly_exec) begin
				//------------------------------------------------------------
				// DelayedCommandExecution (cdrom.cpp:672-1074)
				//------------------------------------------------------------
				ev_exec  = 1'b1;
				dly_exec <= 1'b0;
				f_DRY    <= 1'b1;
				toc_emit <= 1'b0;

				case(cmd_op)
				OP_SEEK: begin
					// 685-703: the queue is cleared and the 04 follows after
					// the seek time.
					sch_set = 1'b1; sch_val = T_SEEK;
					q_clr = 1'b1;
					if(cmd_staf) begin
						if(!present)      q_code = Q_NOTRDY;
						else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1; end
						else begin
							q_code = Q_OK;
							if(cmd_irqf) begin cd_irr <= 1'b1; f_SIRQ <= 1'b1; end
						end
					end
				end

				OP_MD1READ, OP_MD2READ, OP_RAWREAD: begin
					// 704-735 and BeginReadSector (1076-1122). With no disc the
					// command itself fails (21 09); out of range is a parameter
					// error (21 01); neither raises SIRQ.
					cdda_st <= CDDA_IDLE;   // 709
					if(!present) q_code = Q_RDNODISC;
					else if(msf_beg > msf_end || msf_beg < 32'd150) begin
						q_code = Q_PARAM;
						rd_lba <= 20'd0; rd_end <= 20'd0;
					end
					else begin
						rd_lba   <= msf_beg[19:0] - 20'd150;
						rd_end   <= msf_end[19:0] - 20'd150;
						skip     <= {5'd0, fmt_off};
						last_l   <= fmt_last;
						q_code   = Q_OK;
						if(ena_sirq) begin f_SIRQ <= 1'b1; cd_irr <= 1'b1; end
						f_DRY    <= 1'b0;
						f_DTSF   <= 1'b0; dtsf_c = 1'b0;
						wait_dts <= 1'b0;
						byteidx  <= 12'd0;
						ring_start(msf_beg[19:0] - 20'd150);
						sch_set  = 1'b1; sch_val = T_SECTOR;
					end
				end

				OP_CDDAPLAY: begin
					// 736-784: the queue is cleared and the second byte is 03,
					// because CDDA is playing from now on (StatusSecondByte,
					// 1574-1581).
					q_clr = 1'b1;
					f_DRY <= 1'b1;
					if(present) begin
						// 751-770: the times of the command minus the two seconds of
						// lead-in, and the repeat flag is the seventh parameter.
						cdda_beg <= (msf_beg >= 32'd150) ? (msf_beg[19:0] - 20'd150) : 20'd0;
						cdda_pos <= (msf_beg >= 32'd150) ? (msf_beg[19:0] - 20'd150) : 20'd0;
						cdda_end <= (msf_end >= 32'd150) ? (msf_end[19:0] - 20'd150) : 20'd0;
						cdda_rep <= (parq[6] == 8'h01);
						cdda_st  <= CDDA_PLAYING;
						// The audio comes from the ring: it is started at the first frame
						// and filled up to the last one of the range (the wave of the
						// reference covers [begin, end), discimg.cpp GetWave), whole
						// 2352-byte sectors, nothing skipped.
						skip     <= 10'd0;
						last_l   <= 12'd2351;
						rd_end   <= (msf_end >= 32'd151) ? (msf_end[19:0] - 20'd151) : 20'd0;
						cdda_idx <= 12'd0;
						cdda_fs  <= 3'd0;
						ring_start((msf_beg >= 32'd150) ? (msf_beg[19:0] - 20'd150) : 20'd0);
					end
					if(cmd_staf) begin
						if(!present)      q_code = Q_NOTRDY;
						else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1; end
						else              q_code = Q_PLAY;
						f_SIRQ <= 1'b1;
						if(cmd_irqf && ena_sirq) cd_irr <= 1'b1;
					end
				end

				OP_TOCREAD: begin
					// 785-802. Drive not ready or disc changed end the command
					// without the TOC and without SIRQ, and they do not clear
					// the command either (the switch returns before it).
					q_clr = 1'b1;
					if(cmd_staf && !present) begin q_code = Q_NOTRDY; par_keep = 1'b1; end
					else if(cmd_staf && disc_chg) begin
						q_code = Q_DCHG; dchg_rep = 1'b1; par_keep = 1'b1;
					end
					else begin
						if(cmd_staf) q_code = Q_OK;
						toc_emit <= 1'b1;
						toc_i    <= 8'd0;
						toc_wait <= 1'b0;
						toc_bcd  <= 8'h01;
						// SetSIRQ_IRR: the queue always holds the TOC here
						if(cmd_irqf) begin
							f_SIRQ <= 1'b1;
							if(ena_sirq) cd_irr <= 1'b1;
						end
					end
				end

				OP_SUBQREAD: begin
					// 803-808 and SetStatusSubQRead (1482-1543): five records,
					// no SIRQ. They are made by the calculation of sq_ph from the
					// position of this moment: the frame being played, never past
					// the end of the range, while CDDA plays; the end of the last
					// range otherwise.
					if(cmd_staf) begin
						if(!present)      q_code = Q_NOTRDY;
						else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1; end
						else begin
							sq_tf  <= ((cdda_st == CDDA_PLAYING && cdda_pos < cdda_end) ?
							           cdda_pos[19:0] : cdda_end[19:0]) + 20'd150;
							sq_i   <= 7'd0;
							// without the table of the ARM the disc is the one data
							// track the TOC read reports, from 00:02:00
							sq_trk <= toc_valid ? 7'd0 : 7'd1;
							sq_beg <= toc_valid ? 20'd0 : 20'd150;
							sq_ph  <= (toc_valid && toc_n != 8'd0) ? SQ_ADR : SQ_END;
						end
					end
				end

				OP_UNKNOWN1: begin
					// 809-863
					if(cmd_staf) begin
						if(parq[0] == 8'h03) begin
							if(!present) begin q_code = Q_NOTRDY; par_keep = 1'b1; end
							else begin
								if(disc_chg) begin q_code = Q_1FCHG; dchg_rep = 1'b1; end
								else            q_code = Q_1F;
								if(cmd_irqf) begin
									f_SIRQ <= 1'b1;
									if(ena_sirq) cd_irr <= 1'b1;
								end
							end
						end
						else if(!present) begin q_code = Q_NOTRDY; par_keep = 1'b1; end
						else if(disc_chg) begin
							q_code = Q_DCHG; dchg_rep = 1'b1; par_keep = 1'b1;
						end
						else begin
							q_code = Q_OK;
							if(cmd_irqf) begin
								f_SIRQ <= 1'b1;
								if(ena_sirq) cd_irr <= 1'b1;
							end
						end
					end
				end

				OP_UNKNOWN3: begin
					// 864-881: the CD driver of Windows 95 sends 5F FC 5F FC
					// and expects two messages; anything else gets an error.
					if(parq[1] == 8'h5f && parq[2] == 8'hfc &&
					   parq[3] == 8'h5f && parq[4] == 8'hfc) q_code = Q_9FOK;
					else                                     q_code = Q_9FERR;
				end

				OP_GETSTATE: begin
					// SETSTATE, 882-912
					if(cmd_staf) begin
						if(cdda_st == CDDA_ENDED) cdda_st <= CDDA_IDLE;   // 887-905
						if(!present)      q_code = Q_NOTRDY;
						else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1; end
						else              q_code = Q_OK;
						if(cmd_irqf) begin
							f_SIRQ <= 1'b1;
							if(ena_sirq) cd_irr <= 1'b1;
						end
					end
				end

				OP_CDDASET: begin
					// 913-1028. On a machine that opens and closes the tray from
					// a command (MX and later: CanOpenCloseFromCommand) parameter
					// 02 xx drives the tray;
					// anything else only returns the status, with no interrupt.
					if(cmd_staf) begin
						if(parq[0] == 8'h02 && (parq[1] == 8'h00 || parq[1] == 8'h01)) begin
							// unlock / lock (938-958): No Error, as it is
							q_code = Q_OK;
							lid_locked <= parq[1][0];
							if(cmd_irqf) begin cd_irr <= 1'b1; f_SIRQ <= 1'b1; end
						end
						else if(parq[0] == 8'h02 && parq[1] == 8'h02) begin
							// open (959-973): OpenLid stops CDDA first, and StopCDDA
							// clears the queue and sets its own three records
							if(cdda_playing) begin
								q_clr = 1'b1; q_code = Q_STOP; cdda_st <= CDDA_ENDED;
							end
							else q_code = Q_OPEN;
							lid_open <= 1'b1;
							if(cmd_irqf) begin cd_irr <= 1'b1; f_SIRQ <= 1'b1; end
						end
						else if(parq[0] == 8'h02 && parq[1] == 8'h04) begin
							// close (974-1001): the reference does not close the lid
							// here, it only answers
							if(lid_open)          q_code = Q_NOTRDY;
							else if(cdda_playing) begin
								q_clr = 1'b1; q_code = Q_CLOSEP; cdda_st <= CDDA_ENDED;
							end
							else                  q_code = Q_OK0;
							if(cmd_irqf) begin cd_irr <= 1'b1; f_SIRQ <= 1'b1; end
						end
						else if(parq[0] == 8'h02 && parq[1] == 8'h08) begin
							// door state (1002-1020)
							if(!present)      q_code = Q_DOORNR;
							else if(disc_chg) begin q_code = Q_DOORCHG; dchg_rep = 1'b1; end
							else              q_code = Q_DOOROK;
							if(cmd_irqf) begin cd_irr <= 1'b1; f_SIRQ <= 1'b1; end
						end
						else begin
							// 1024-1027
							if(!present)      q_code = Q_NOTRDY;
							else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1; end
							else              q_code = Q_OK;
						end
					end
				end

				OP_CDDASTOP: begin
					// 1029-1038 -> StopCDDA (1588-1603).
					q_clr = 1'b1;
					if(!present)      begin q_code = Q_NOTRDY; cdda_st <= CDDA_IDLE; end
					else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1;
					                        cdda_st <= CDDA_IDLE; end
					else              begin q_code = Q_STOP; cdda_st <= CDDA_ENDED; end
				end

				OP_CDDAPAUS: begin
					// 1039-1052: the state changes even without the status bit
					// ("Fix for ChaseHQ" in the reference).
					cdda_st <= CDDA_PAUSED;
					if(cmd_staf) begin
						if(!present)      q_code = Q_NOTRDY;
						else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1; end
						else              q_code = Q_PAUSE;
					end
				end

				OP_CDDARES: begin
					// 1056-1069
					if(cdda_st == CDDA_PAUSED) cdda_st <= CDDA_PLAYING;
					if(cmd_staf) begin
						if(!present)      q_code = Q_NOTRDY;
						else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1; end
						else              q_code = Q_RESUME;
					end
				end

				// 0x86 and anything else: the switch of Tsugaru has no default,
				// so nothing is queued.
				default: ;
				endcase

				// End of DelayedCommandExecution (1072-1073). The paths that
				// return early keep the command and its parameters.
				if(!par_keep) begin
					cmd_recv <= 1'b0;
					nparam   <= 4'd0;
					par_clr  = 1'b1;
				end
			end
			else begin
				//------------------------------------------------------------
				// RunScheduledTask (cdrom.cpp:1124-1376)
				//------------------------------------------------------------
				case(cmd_op)
				OP_SEEK: begin
					// 1162-1170
					if(cmd_staf) begin
						q_code = Q_SEEKDONE;
						if(cmd_irqf) begin cd_irr <= 1'b1; f_SIRQ <= 1'b1; end
					end
				end

				OP_MD1READ, OP_MD2READ, OP_RAWREAD: begin
					if(rd_lba <= rd_end) begin
						if(wait_dts) begin
							// THE READ IS NOT ABORTED HERE ANY MORE. Tsugaru
							// (cdrom.cpp:1186-1243) ends the command when the
							// CPU has not armed the transfer within
							// LOSTDATA_TIMEOUT, and its own comment says the
							// value is a guess put in for one program that
							// aborts a read on purpose ("Tentatively 100ms. I
							// don't think the CDC had a large FIFO buffer back
							// in 1989. The real time-out should have been much
							// shorter", cdrom.h:126).
							// The Databook describes no such thing for the CD
							// controller: LOST DATA there is a bit of the
							// floppy controller status, not of the CD. And on
							// this machine the CPU is slower and its speed
							// changes with the SDRAM, so a legitimate read
							// could lose the race and come back as an error.
							// We keep waiting for DTS, and look again later.
							sch_set = 1'b1; sch_val = T_LOSTDATA;
						end
						else if(!dma_avail || !dma_tr) begin
							// 1242-1303: Data Ready. It is held back while the
							// interrupt of the previous sector has not been
							// consumed (1250-1267).
							if(irr_c && dei_c) begin
								sch_set = 1'b1; sch_val = T_CHECKBK;
							end
							else if(w > 9'd252 || {1'b0, pr_k} < pr_n ||
							        (!sec_ready && rd_inrange)) begin
								// The sector is not in the ring yet, or the
								// queue has no room for the record. Neither
								// wait exists in Tsugaru, where the sector is
								// read from the image at no cost and the queue
								// has no limit; here we look again next cycle.
								sch_set = 1'b1; sch_val = '0;
							end
							else begin
								q_code   = Q_DREADY;
								if(cmd_staf && cmd_irqf && ena_sirq) cd_irr <= 1'b1;
								f_SIRQ   <= 1'b1;
								f_DEI    <= 1'b0;
								f_DTSF   <= 1'b0; dtsf_c = 1'b0;
								wait_dts <= 1'b1;
								byteidx  <= 12'd0;
								sch_set  = 1'b1; sch_val = T_LOSTDATA;
							end
						end
						else if(dtsf_c) begin
							// 1305-1347: the sector goes to memory. In Tsugaru
							// that is one call; here it is the handshake with
							// the DMAC, and its end does the rest.
							// The sector has to be in the ring: it is, because
							// it is announced only when it is there, but a host
							// that arms the transfer without waiting for the
							// announcement would otherwise be handed the bytes
							// of the sector before.
							if(sec_ready) xf_start = 1'b1;
							else if(!rd_inrange) begin
								// Past the end of the disc: no byte is
								// transferred and the read walks on, which is
								// what Tsugaru does with an empty sector.
								secend_r <= 1'b1;
								rd_lba   <= rd_lba + 20'd1;
								dma_tr   <= 1'b0;
								f_DTSF   <= 1'b0; dtsf_c = 1'b0;
								f_DEI    <= 1'b1;
								if(ena_dei) cd_irr <= 1'b1;
								sch_set = 1'b1; sch_val = T_NOTIFY;
							end
							else begin sch_set = 1'b1; sch_val = '0; end
						end
						// Otherwise nothing, and nothing is scheduled: it is
						// what Tsugaru does when DTS was written while the DMA
						// was not available.
					end
					else begin
						// 1350-1371: no more sectors.
						f_DRY  <= 1'b1;
						q_clr  = 1'b1;
						q_code = Q_RDONE;
						f_DTSF <= 1'b0; dtsf_c = 1'b0;
						if(cmd_staf) begin
							f_SIRQ <= 1'b1;
							if(cmd_irqf && ena_sirq) cd_irr <= 1'b1;
						end
						else f_SIRQ <= 1'b0;
					end
				end

				OP_CDDASTOP: begin
					// 1372-1375 -> StopCDDA
					q_clr = 1'b1;
					if(!present)      begin q_code = Q_NOTRDY; cdda_st <= CDDA_IDLE; end
					else if(disc_chg) begin q_code = Q_DCHG; dchg_rep = 1'b1;
					                        cdda_st <= CDDA_IDLE; end
					else              begin q_code = Q_STOP; cdda_st <= CDDA_ENDED; end
				end

				default: ;
				endcase
			end
		end

		//====================================================================
		// DMA transfer of one sector, byte by byte
		//====================================================================
		case(xf)
		XF_IDLE: if(xf_start) begin
			byteidx <= 12'd0;
			// The sector is clamped to the bytes the channel still has
			// (cdrom.cpp:1324-1327: data.resize(currentCount+1)).
			xf_last <= (cc < {4'd0, last_l}) ? cc[11:0] : last_l;
			xf      <= XF_DRQ;
		end

		XF_DRQ: begin
			drq_r <= 1'b1;
			xf    <= XF_WAIT;
		end

		XF_WAIT: if(dack) begin
			drq_r <= 1'b0;
			if(byteidx >= xf_last) xf <= XF_LAST;
			else begin
				byteidx <= byteidx + 12'd1;
				xf      <= XF_DRQ;
			end
		end

		// The last byte is not in memory when its dack comes: the channel still
		// has to go through its write. DTSF drops on the pulse that says the
		// byte is written, because the boot ROM turns the DMA off and uses the
		// buffer as soon as it sees DTSF low (@1FDD0B).
		XF_LAST: if(dma_bdone) begin
			secend_r  <= 1'b1;               // SetDMATransferEnd for this sector
			rd_lba    <= rd_lba + 20'd1;
			slot_full[rd_slot] <= 1'b0;
			rd_slot   <= rd_slot + 3'd1;
			dma_tr    <= 1'b0;
			f_DTSF    <= 1'b0; dtsf_c = 1'b0;
			f_DEI     <= 1'b1;
			if(ena_dei) cd_irr <= 1'b1;
			sch_set   = 1'b1; sch_val = T_NOTIFY;
			xf        <= XF_IDLE;
		end

		default: xf <= XF_IDLE;
		endcase

		//====================================================================
		// Port writes
		//====================================================================
		if(wpulse) begin
			case(addr)
			4'h0: begin
				ena_sirq <= wrdat[1];
				ena_dei  <= wrdat[0];
				if(wrdat[2]) begin
					// ResetMPU (cdrom.cpp:124-150). It touches neither the
					// scheduled callback nor the interrupt request.
					f_SIRQ <= 1'b0; f_DEI <= 1'b0; f_STSF <= 1'b0;
					f_DTSF <= 1'b0; dtsf_c = 1'b0;
					f_DRY  <= 1'b1;
					cmd_recv <= 1'b0;
					nparam   <= 4'd0;
					for(i=0;i<8;i=i+1) parq[i] <= 8'h00;
					rd_lba <= 20'd0; rd_end <= 20'd0;
					dma_tr <= 1'b0; cpu_tr <= 1'b0;
					lid_open <= 1'b0; lid_locked <= 1'b0;
					rst_q  = 1'b1;
					toc_emit <= 1'b0;
					xf_abort = 1'b1;
					byteidx  <= 12'd0;
					ring_start(20'd0);
				end
			end

			4'h2: begin
				// A command written while SIRQ still stands keeps the two top
				// flags of the previous one (222-227, "For Fractal Engine").
				cmd      <= f_SIRQ ? (wrdat | (cmd & 8'h60)) : wrdat;
				cmd_recv <= 1'b1;
				// ExecuteCDROMCommand runs with eight parameters in the queue,
				// or right away for TOCREAD (294-302, "Puzznic").
				if((par_clr ? 4'd0 : nparam) >= 4'd8 ||
				   (wrdat & 8'h9f) == OP_TOCREAD) begin
					f_DRY    <= 1'b0;
					dly_exec <= 1'b1;
					sch_set  = 1'b1; sch_val = T_CMDDLY;
					xf_abort = 1'b1;
				end
			end

			4'h4: begin
				// Parameter queue of eight; when it is full it shifts
				// (242-256).
				np = par_clr ? 4'd0 : nparam;
				if(np >= 4'd8) begin
					for(i=0;i<7;i=i+1) parq[i] <= parq[i+1];
					parq[7] <= wrdat;
					np = 4'd8;
				end
				else begin
					parq[np[2:0]] <= wrdat;
					np = np + 4'd1;
					nparam <= np;
				end
				if((par_clr ? 1'b0 : cmd_recv) &&
				   (np >= 4'd8 || cmd_op == OP_TOCREAD)) begin
					f_DRY    <= 1'b0;
					dly_exec <= 1'b1;
					sch_set  = 1'b1; sch_val = T_CMDDLY;
					xf_abort = 1'b1;
				end
			end

			4'h6: begin
				// 255-285. The two flags are assigned, not accumulated, and
				// DTSF goes up only if the DMA channel is available and DTSF is
				// not up already; the transfer is then scheduled.
				dma_tr <= wrdat[4];
				cpu_tr <= wrdat[3];
				if(wrdat[4]) begin
					wait_dts <= 1'b0;
					if(dma_avail && !dtsf_c) begin
						f_DTSF  <= 1'b1;
						sch_set = 1'b1; sch_val = T_SECTOR;
					end
				end
				else if(wrdat[3]) begin
					wait_dts <= 1'b0;
					f_STSF   <= 1'b1;
				end
			end

			default: ;
			endcase
		end

		//====================================================================
		// Port reads that consume something
		//====================================================================
		if(pop_sta && !q_clr && !rst_q && (r < w)) begin
			if(r + 9'd1 >= w) begin r = 9'd0; w = 9'd0; end
			else begin
				r = r + 9'd1;
				// SetSIRQ_IRR at every whole record consumed, if the command
				// asked for the interrupt (328-333 and 1605-1613).
				if((((w - r) % 9'd4) == 9'd0) && (w > r) && cmd_irqf) begin
					f_SIRQ <= 1'b1;
					if(ena_sirq) cd_irr <= 1'b1;
				end
			end
		end

		if(pop_dat && f_STSF) begin
			// CPU transfer: one byte per read of 0x4C4 (342-380). At the last
			// byte the sector is done: DEI goes up, without an interrupt.
			if(byteidx >= last_l) begin
				rd_lba   <= rd_lba + 20'd1;
				slot_full[rd_slot] <= 1'b0;
				rd_slot  <= rd_slot + 3'd1;
				cpu_tr   <= 1'b0;
				f_STSF   <= 1'b0;
				f_DEI    <= 1'b1;
				byteidx  <= 12'd0;
				sch_set  = 1'b1; sch_val = T_NOTIFY;
			end
			else byteidx <= byteidx + 12'd1;
		end

		if(xf_abort) begin
			xf    <= XF_IDLE;
			drq_r <= 1'b0;
		end

		//====================================================================
		// SUBCHANNEL Q: the calculation started by 06h (see sq_ph). A reset of
		// the MPU drops it, as it drops the queue its records would go into.
		//====================================================================
		if(rst_q) sq_ph <= SQ_IDLE;
		else begin
			case(sq_ph)
			// the address of entry sq_i is on the table now, its word is on
			// toc_rdat at the next cycle, and its start in frames (sq_tbeg)
			// at the one after
			SQ_ADR: sq_ph <= SQ_RD;
			SQ_RD:  sq_ph <= SQ_CMP;
			SQ_CMP: begin
				// sq_tbeg = start of track sq_i+1 (toc_rdat = {f, s, m, ctrl}
				// of it one cycle ago). The tracks come in
				// ascending order and each ends where the next begins, so the last
				// one starting at or before the position is the one it is in.
				if(sq_tbeg <= {12'd0, sq_tf}) begin
					sq_trk <= sq_i + 7'd1;
					sq_beg <= sq_tbeg[19:0];
				end
				if({1'b0, sq_i} + 8'd1 >= toc_n || sq_i >= 7'd98) sq_ph <= SQ_END;
				else begin
					sq_i  <= sq_i + 7'd1;
					sq_ph <= SQ_ADR;
				end
			end
			SQ_END: begin
				// The last track ends at the lead-out. Outside every track the
				// reference leaves the track undefined and the time at zero: here
				// track 0.
				if(sq_trk != 7'd0 && {12'd0, sq_tf} < sq_lead) sq_rel <= sq_tf - sq_beg;
				else begin sq_trk <= 7'd0; sq_rel <= 20'd0; end
				// the time on the disc is the position plus two seconds
				// (discTime += twoSec): sq_tf has them already
				sq_abs <= sq_tf;
				sq_rm  <= 8'd0; sq_rs <= 6'd0;
				sq_am  <= 8'd0; sq_as <= 6'd0;
				sq_ph  <= SQ_MIN;
			end
			// minutes, then seconds, by subtraction; what is left is the frames
			SQ_MIN: begin
				if(sq_rel >= 20'd4500) begin sq_rel <= sq_rel - 20'd4500; sq_rm <= sq_rm + 8'd1; end
				if(sq_abs >= 20'd4500) begin sq_abs <= sq_abs - 20'd4500; sq_am <= sq_am + 8'd1; end
				if(sq_rel < 20'd4500 && sq_abs < 20'd4500) sq_ph <= SQ_SEC;
			end
			SQ_SEC: begin
				if(sq_rel >= 20'd75) begin sq_rel <= sq_rel - 20'd75; sq_rs <= sq_rs + 6'd1; end
				if(sq_abs >= 20'd75) begin sq_abs <= sq_abs - 20'd75; sq_as <= sq_as + 6'd1; end
				if(sq_rel < 20'd75 && sq_abs < 20'd75) sq_ph <= SQ_OUT;
			end
			SQ_OUT: begin
				// minutes past 99 have no two-digit BCD: saturated, as the
				// lead-out above (only a range asked with bad BCD gets there)
				sq_q  <= {to_bcd({25'd0, sq_trk}),
				          (sq_rm > 8'd99) ? 8'h99 : to_bcd({24'd0, sq_rm}),
				          to_bcd({26'd0, sq_rs}), to_bcd({12'd0, sq_rel}),
				          (sq_am > 8'd99) ? 8'h99 : to_bcd({24'd0, sq_am}),
				          to_bcd({26'd0, sq_as}), to_bcd({12'd0, sq_abs})};
				sq_ph <= SQ_DONE;
			end
			// the records go into the queue as the answer of this cycle; if an
			// event has one already, at the next cycle
			SQ_DONE: if(q_code == Q_NONE) begin
				q_code = Q_SUBQ;
				sq_ph  <= SQ_IDLE;
			end
			default: ;
			endcase
		end

		//====================================================================
		// THE STATUS QUEUE OF THIS CYCLE
		// The records of the event go in first, then those of the TOC emitter,
		// and the memory is written once, here.
		//====================================================================
		if(rst_q) begin w = 9'd0; r = 9'd0; end
		if(q_clr) begin w = 9'd0; r = 9'd0; end
		// clearing the queue drops what was still waiting to be poured
		pk    = (rst_q || q_clr) ? 3'd0 : pr_k;
		pn    = (rst_q || q_clr) ? 4'd0 : pr_n;
		ptn   = (rst_q || q_clr) ? 2'd0 : pr_tn;
		pcode = pr_code;
		pt0   = pr_t0;
		pt1   = pr_t1;

		// The answer of this cycle's event takes the place of what was pouring:
		// two answers cannot overlap, the events are milliseconds apart.
		if(!rst_q && q_code != Q_NONE) begin
			pcode = q_code;
			pk    = 3'd0;
			pn    = rsp_len(q_code);
		end

		// TOC emitter (SetStatusQueueForTOC, 1428-1481). Tsugaru pushes the
		// whole TOC in one go; here the queue holds 64 records and a disc can
		// have 99 tracks, so it goes out one pair per cycle, as fast as the
		// host empties it -- and the host needs tens of cycles per record, so
		// it can never catch up and see a TOC that looks finished.
		ntrk = present ? (toc_valid ? toc_n : 8'd1) : 8'd0;
		if(toc_emit && !ev_exec && !rst_q && (w <= 9'd244) && (ptn == 2'd0)) begin
			// ONE CYCLE OF WAIT before every track record: the table is in a
			// memory with the address registered, so the data comes one clock
			// after the address, which is combinational on toc_i.
			if(toc_i >= 8'd3 && toc_valid && present && !toc_wait) toc_wait <= 1'b1;
			else begin
				toc_wait <= 1'b0;
				t_push = 1'b1;
				case(toc_i)
				8'd0: begin
					t_rec0 = rec4(8'h16, 8'h00, 8'ha0, 8'h00);
					t_rec1 = rec4(8'h17, 8'h01, 8'h00, 8'h00);
				end
				8'd1: begin
					t_rec0 = rec4(8'h16, 8'h00, 8'ha1, 8'h00);
					t_rec1 = rec4(8'h17, present ? (toc_valid ? toc_last : 8'h01)
					                             : 8'h00, 8'h00, 8'h00);
				end
				8'd2: begin
					t_rec0 = rec4(8'h16, 8'h00, 8'ha2, 8'h00);
					if(!present)       t_rec1 = rec4(8'h17, 8'h00, 8'h02, 8'h00);
					else if(toc_valid) t_rec1 = rec4(8'h17, toc_lm, toc_ls, toc_lf);
					else               t_rec1 = rec4(8'h17, lo_mb,  lo_sb,  lo_fb);
				end
				default: begin
					if(toc_valid) begin
						// toc_rdat = {f, s, m, ctrl} of track toc_i-3
						t_rec0 = rec4(8'h16, toc_rdat[7:0], toc_bcd, 8'h00);
						t_rec1 = rec4(8'h17, toc_rdat[15:8], toc_rdat[23:16],
						              toc_rdat[31:24]);
					end
					else begin
						// no table: one data track starting at LBA 0
						t_rec0 = rec4(8'h16, 8'h40, 8'h01, 8'h00);
						t_rec1 = rec4(8'h17, 8'h00, 8'h02, 8'h00);
					end
					if(toc_bcd[3:0] == 4'd9) toc_bcd <= {toc_bcd[7:4] + 4'd1, 4'd0};
					else                     toc_bcd <= toc_bcd + 8'd1;
				end
				endcase

				if(toc_i >= (8'd2 + ntrk)) toc_emit <= 1'b0;
				else                       toc_i    <= toc_i + 8'd1;
			end
		end

		if(t_push) begin
			pt0 = t_rec0;
			pt1 = t_rec1;
			ptn = 2'd2;
		end

		// ONE record goes into the queue, and this is the only write of that
		// memory: the answer of a command first, the pair of the TOC after.
		if(w <= 9'd252) begin
			if({1'b0, pk} < pn) begin
				staqw[w[7:2]] <= rsp_rec(pcode, pk, status_sb, door_st, sq_q);
				w  = w + 9'd4;
				pk = pk + 3'd1;
			end
			else if(ptn != 2'd0) begin
				staqw[w[7:2]] <= (ptn == 2'd2) ? pt0 : pt1;
				w   = w + 9'd4;
				ptn = ptn - 2'd1;
			end
		end

		pr_code <= pcode;
		pr_k    <= pk;
		pr_n    <= pn;
		pr_t0   <= pt0;
		pr_t1   <= pt1;
		pr_tn   <= ptn;

		staq_wr <= w;
		staq_rd <= r;
		// same edge and same r as staq_rd: word and pointer stay aligned, and
		// the byte is picked with staq_rd[1:0]
		staq_word <= staqw[r[7:2]];

		//====================================================================
		// The one scheduled callback
		//====================================================================
		if(sch_set) begin
			sch_on  <= 1'b1;
			sch_tmr <= sch_val;
		end
		else if(!fire && sch_on && sch_tmr != '0) sch_tmr <= sch_tmr - 1'd1;

		disc_chg_clr <= dchg_rep;   // clears disc_chg once it has been reported
	end
end

endmodule
