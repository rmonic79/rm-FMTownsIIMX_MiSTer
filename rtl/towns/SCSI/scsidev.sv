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
//  SCSI device (hard disk) on the target side: arbitration, selection,
//  command/data/status/message phases, and the commands of the disk.
//
//  From the original VHDL, ports IDENTICAL name by name.
//
//  ----------------------------------------------------------------------
//  FOUND READING IT, all verified.
//
//  1) THE TIMEOUT IS INERT. The top instantiates with
//         scsidev #(.clkfreq(SCFREQ), .toutlen(0), .sectwid(9)) HDD_S
//     that is toutlen = 0. Every use of toutcnt is inside a "toutlen>0", so
//     the count never runs and the timeout branch never fires: this device
//     has NO timeout. The machine stays where it stops until RST arrives.
//     Kept identical.
//
//  2) THE `case` IS OUTSIDE THE TIMEOUT BRANCH. In the original the timeout
//     assigns state<=st_idle and RIGHT AFTER the case of the current state
//     can assign state again: in VHDL the last assignment wins, so the case
//     cancels the timeout. With toutlen=0 it does not show, but if a real
//     timeout were set one day it would matter. Kept identical.
//
//  3) READ CAPACITY(16), command 0x9E: FIXED.
//     The last-LBA field is EIGHT bytes and this sequence put out SEVEN,
//     skipping sects(39 downto 32):
//         0x1E -> sects(47:40)
//         0x1D -> sects(31:24)      <-- skipped 39:32
//     From there on everything was shifted by one byte and the block length
//     came out of place too. Now:
//         0x20..0x19 -> sects 63:56 .. 7:0   (eight bytes)
//         0x18..0x15 -> sectsize 31:24 .. 7:0
//     Command 0x25 (READ CAPACITY 10) is instead RIGHT and matches the
//     reference: scsi.cpp:1480-1493 returns numLBA on four bytes and the
//     block length on four, exactly as here -- including returning the NUMBER
//     of sectors and not the last LBA. The reference does not implement the
//     16-byte one at all.
//
//  4) FIXED: TEST UNIT READY without a disk answered status = 0xFF, which is
//     NOT a SCSI status code -- the valid codes are listed in scsi.h:194-202
//     and 0xFF is not there. Now it answers ST_CHECK_CONDITION = 0x02, which
//     is what the reference does (scsi.cpp:683-686). The same for the error
//     branch of FORMAT. There are no sense keys here: an initiator that asks
//     REQUEST SENSE after the CHECK CONDITION receives zeros.
//
//  5) Unrecognised commands fall on "status <= 0x00" (GOOD) without data. For
//     REZERO and PREVENT REMOVAL it is what the reference also does
//     (scsi.cpp:670-675, "let it return STATUSCODE_GOOD"), but for MODE SENSE
//     (0x1A) the reference enters the DATA phase (scsi.cpp:699-701) while
//     here only the status is answered: an initiator waiting for data does
//     not receive it.
//
//  6) The FORMAT branch compares capacity(63 downto 9) with a 9 WRITTEN BY
//     HAND instead of sectwid. They coincide because the top passes 9, but if
//     the parameter changed the comparison would stay on 512 bytes.
//  ----------------------------------------------------------------------
//============================================================================

module scsidev #(
	parameter int clkfreq = 10000,   // kHz
	parameter int toutlen = 100,     // msec (0 = nessun timeout)
	parameter int sectwid = 9        // 2**n bytes per sector
)
(
	input       [7:0] IDAT,
	output reg  [7:0] ODAT,
	input             SEL,
	input             BSYI,
	output reg        BSYO,
	output reg        REQ,
	input             ACK,
	output reg        IO,
	output reg        CD,
	output reg        MSG,
	input             ATN,
	input             RST,

	input       [2:0] idsel,

	output      [2:0] unit,
	input      [63:0] capacity,
	output     [31:0] lba,
	output reg        rdreq,
	output reg        wrreq,
	output reg        syncreq,
	output [sectwid-1:0] sectaddr,
	input       [7:0] rddat,
	output reg  [7:0] wrdat,
	input             sectbusy,

	input             clk,
	input             rstn
);

// SCSI status codes (scsi.h:194-202).
localparam [7:0] ST_GOOD            = 8'h00;
localparam [7:0] ST_CHECK_CONDITION = 8'h02;

typedef enum logic [4:0] {
	ST_IDLE,
	ST_ARBC,
	ST_SEL,
	ST_MSGCO,  ST_MSGCOW,  ST_MSGCOW2,
	ST_CMD,    ST_CMDN,    ST_CMDNW,
	ST_MSGCI,  ST_MSGCIW,  ST_MSGCIW2,
	ST_PREPAR,
	ST_ARBD,   ST_ARBD2,
	ST_BWAIT,
	ST_RESEL,
	ST_MSGDI,  ST_MSGDIW,  ST_MSGDIW2,
	ST_DATA,   ST_DATAW,   ST_DATAW2,
	ST_STATUS, ST_STATUSW, ST_STATUSW2,
	ST_MSGDO,  ST_MSGDOW,  ST_MSGDOW2,
	ST_END,
	ST_FREE
} state_t;
state_t state;

localparam int TOUTVAL = clkfreq * toutlen;

// The CDB is not kept whole: its bytes go where they are used, as they arrive
// (see "CDB decoding" below).
reg  [7:0] cmd_r;       // byte 0
reg  [2:0] unit_r;      // byte 1, bits 7:5
reg [31:0] lba_r;       // the LBA bytes, in their place for this command length
reg [31:0] sect_r;      // the length bytes, likewise
reg        ssel, sack, sbusy;
reg [sectwid-1:0] bytecount;
reg [31:0] sectcount;
reg  [7:0] status;
reg  [7:0] message;
reg [31:0] lbab;
reg  [2:0] inid;
reg        watn;
reg  [7:0] msgco;
reg  [3:0] cmdnum;
reg [31:0] toutcnt;
reg  [1:0] swait;

wire [7:0] inqdata;

//----------------------------------------------------------------------------
// Sampling of the asynchronous inputs of the bus.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		ssel  <= 1'b0;
		sack  <= 1'b0;
		sbusy <= 1'b0;
	end
	else begin
		ssel  <= SEL;
		sack  <= ACK;
		sbusy <= BSYI;
	end
end

//----------------------------------------------------------------------------
// Geometry: number of sectors and sector size taken from capacity.
//----------------------------------------------------------------------------
wire [63:0] sects    = {{sectwid{1'b0}}, capacity[63:sectwid]};
wire [31:0] sectsize = 32'd1 << sectwid;
wire [sectwid-1:0] sect1 = {{(sectwid-1){1'b0}}, 1'b1};
wire [sectwid-1:0] sectf = {sectwid{1'b1}};

//----------------------------------------------------------------------------
// CDB decoding. The length comes from the group (bits 7:5), as in the SCSI
// standard: group 0 = 6 bytes, 1 and 2 = 10, 5 = 12, 4 = 16. `cmdlen` is the
// INDEX of the last byte, not the number of bytes.
//----------------------------------------------------------------------------
wire [7:0] command = cmd_r;

wire [3:0] cmdlen =
	(command[7:5] == 3'b000) ? 4'd5  :
	(command[7:5] == 3'b001) ? 4'd9  :
	(command[7:5] == 3'b010) ? 4'd9  :
	(command[7:5] == 3'b100) ? 4'd15 :
	(command[7:5] == 3'b101) ? 4'd11 :
	(command == 8'hc2)       ? 4'd5  : 4'd0;

assign unit = unit_r;

// LBA and length of the CDB (p = the CDB bytes):
//   lbac    = cmdlen 5: {8'h00, 3'b000, p1[4:0], p2, p3}   9, 11: {p2, p3, p4, p5}   15: {p6, p7, p8, p9}   else 0
//   sectnum = cmdlen 5: {24'h000000, p4}   9: {16'h0000, p7, p8}   11: {p6, p7, p8, p9}   15: {p10, p11, p12, p13}   else 0
// Each byte is written into its place when it arrives (cdb_byte below); both
// are cleared with the CDB and at its byte 0, so the other bytes are zero as
// they were. They are read at the end of the CDB and in the data phase.
wire [31:0] lbac    = lba_r;
wire [31:0] sectnum = sect_r;

task automatic cdb_byte(input [3:0] k, input [7:0] d);
	if(k == 4'd0) begin
		cmd_r  <= d;
		lba_r  <= 32'd0;
		sect_r <= 32'd0;
	end
	if(k == 4'd1) unit_r <= d[7:5];
	case(cmdlen)
	4'd5: case(k)
		4'd1: lba_r[20:16] <= d[4:0];
		4'd2: lba_r[15:8]  <= d;
		4'd3: lba_r[7:0]   <= d;
		4'd4: sect_r[7:0]  <= d;
		default: ;
		endcase
	4'd9: case(k)
		4'd2: lba_r[31:24] <= d;
		4'd3: lba_r[23:16] <= d;
		4'd4: lba_r[15:8]  <= d;
		4'd5: lba_r[7:0]   <= d;
		4'd7: sect_r[15:8] <= d;
		4'd8: sect_r[7:0]  <= d;
		default: ;
		endcase
	4'd11: case(k)
		4'd2: lba_r[31:24]  <= d;
		4'd3: lba_r[23:16]  <= d;
		4'd4: lba_r[15:8]   <= d;
		4'd5: lba_r[7:0]    <= d;
		4'd6: sect_r[31:24] <= d;
		4'd7: sect_r[23:16] <= d;
		4'd8: sect_r[15:8]  <= d;
		4'd9: sect_r[7:0]   <= d;
		default: ;
		endcase
	4'd15: case(k)
		4'd6:  lba_r[31:24]  <= d;
		4'd7:  lba_r[23:16]  <= d;
		4'd8:  lba_r[15:8]   <= d;
		4'd9:  lba_r[7:0]    <= d;
		4'd10: sect_r[31:24] <= d;
		4'd11: sect_r[23:16] <= d;
		4'd12: sect_r[15:8]  <= d;
		4'd13: sect_r[7:0]   <= d;
		default: ;
		endcase
	default: ;
	endcase
endtask

task automatic cdb_clear;
	cmd_r  <= 8'h00;
	unit_r <= 3'd0;
	lba_r  <= 32'd0;
	sect_r <= 32'd0;
endtask

integer i;

always @(posedge clk or negedge rstn) begin : main
	// Work variables: in the original they were `variable`, that is they take effect at once.
	reg [3:0] selid;
	if(!rstn) begin
		state     <= ST_IDLE;
		bytecount <= {sectwid{1'b0}};
		ODAT      <= 8'h00;
		BSYO      <= 1'b0;
		REQ       <= 1'b0;
		IO        <= 1'b0;
		CD        <= 1'b0;
		MSG       <= 1'b0;
		sectcount <= 32'd0;
		message   <= 8'h00;
		status    <= 8'h00;
		lbab      <= 32'd0;
		wrreq     <= 1'b0;
		rdreq     <= 1'b0;
		syncreq   <= 1'b0;
		swait      = 2'd0;
		inid      <= 3'd0;
		watn      <= 1'b0;
		cmdnum    <= 4'd0;
		toutcnt   <= 32'd0;
		msgco     <= 8'h00;
		wrdat     <= 8'h00;
		cdb_clear;
	end
	else begin
		wrreq   <= 1'b0;
		rdreq   <= 1'b0;
		syncreq <= 1'b0;

		if(RST) begin
			bytecount <= {sectwid{1'b0}};
			ODAT      <= 8'h00;
			BSYO      <= 1'b0;
			REQ       <= 1'b0;
			IO        <= 1'b0;
			CD        <= 1'b0;
			MSG       <= 1'b0;
			sectcount <= 32'd0;
			message   <= 8'h00;
			status    <= 8'h00;
			lbab      <= 32'd0;
			wrreq     <= 1'b0;
			rdreq     <= 1'b0;
			syncreq   <= 1'b0;
			swait      = 2'd0;
			inid      <= 3'd0;
			watn      <= 1'b0;
			cmdnum    <= 4'd0;
		end
		else if(swait > 0) begin
			swait = swait - 2'd1;
		end
		else begin
			// TIMEOUT. With toutlen = 0 (as it is instantiated) this branch
			// never fires and toutcnt does not run: no timeout.
			if((toutcnt == 32'd0) && (state != ST_IDLE) && (state != ST_PREPAR) && (toutlen > 0)) begin
				state <= ST_IDLE;
				BSYO  <= 1'b0;
				REQ   <= 1'b0;
				IO    <= 1'b0;
				CD    <= 1'b0;
				MSG   <= 1'b0;
				ODAT  <= 8'h00;
				cdb_clear;
			end
			else begin
				if(toutlen > 0) toutcnt <= toutcnt - 32'd1;
			end

			// NOTE: the case is OUTSIDE the branch above, as in the original.
			// If the current state assigns `state`, it wins and the timeout is
			// cancelled in the same cycle.
			case(state)
				ST_IDLE: begin
					if(ssel) begin
						selid = 4'd8;
						for(i=7;i>=0;i=i-1) begin
							if(IDAT[i] && (idsel == i[2:0])) selid = i[3:0];
							if(IDAT[i] && (idsel != i[2:0])) inid <= i[2:0];
						end
						if(selid != 4'd8) begin
							BSYO    <= 1'b1;
							watn    <= ATN;
							state   <= ST_SEL;
							toutcnt <= TOUTVAL[31:0];
						end
						else BSYO <= 1'b0;
					end
				end

				ST_SEL: begin
					if(!ssel) begin
						CD    <= 1'b1;
						msgco <= 8'h00;
						state <= watn ? ST_MSGCO : ST_CMD;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_MSGCO: begin
					MSG     <= 1'b1;
					REQ     <= 1'b1;
					state   <= ST_MSGCOW;
					toutcnt <= TOUTVAL[31:0];
				end

				ST_MSGCOW: begin
					if(sack) begin
						msgco   <= IDAT;
						REQ     <= 1'b0;
						MSG     <= 1'b0;
						state   <= ST_MSGCOW2;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_MSGCOW2: begin
					if(!sack) begin
						state   <= ST_CMD;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_CMD: begin
					REQ    <= 1'b1;
					cmdnum <= 4'd0;
					cdb_clear;
					state   <= ST_CMDN;
					toutcnt <= TOUTVAL[31:0];
				end

				ST_CMDN: begin
					if(sack) begin
						cdb_byte(cmdnum, IDAT);
						REQ           <= 1'b0;
						state         <= ST_CMDNW;
						toutcnt       <= TOUTVAL[31:0];
					end
				end

				ST_CMDNW: begin
					if(sack) ;
					else if(cmdnum == cmdlen) begin
						// The CDB is complete. The sector buffer may still be writing
						// the last sector of the previous WRITE to the image (the
						// syncreq of ST_END), and scsibuf takes rdreq/wrreq only when
						// idle: a request sent now was lost, and the READ got the
						// sector of the WRITE, the WRITE lost its first byte. Wait for
						// it here, as a disk takes its time over a command: bus free
						// and selection stay as they were.
						if(!sectbusy) begin
							sectcount <= sectnum;
							lbab      <= lbac;
							CD        <= 1'b0;
							case(command)
								8'h00: begin	// test unit ready
									status  <= (capacity == 64'd0) ? ST_CHECK_CONDITION : ST_GOOD;
									state   <= ST_STATUS;
									toutcnt <= TOUTVAL[31:0];
								end
								8'h01: begin	// rezero unit
									status  <= 8'h00;
									state   <= ST_STATUS;
									toutcnt <= TOUTVAL[31:0];
								end
								8'h03: begin	// request sense
									IO        <= 1'b1;
									bytecount <= {{(sectwid-4){1'b0}}, 4'b0100};
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								8'h04: begin	// format drive
									// the 9 is written by hand instead of
									// sectwid: see note 6 at the head of the
									// file. The zero extend is what
									// std_logic_unsigned did in the original
									// with operands of different widths.
									status  <= (capacity[63:9] > {23'd0, lbab}) ? ST_GOOD : ST_CHECK_CONDITION;
									state   <= ST_STATUS;
									toutcnt <= TOUTVAL[31:0];
								end
								8'h08, 8'h28, 8'h88: begin	// read
									IO        <= 1'b1;
									bytecount <= {sectwid{1'b0}};
									rdreq     <= 1'b1;
									if(msgco[7:6] == 2'b11) begin
										MSG     <= 1'b1;
										IO      <= 1'b1;
										ODAT    <= 8'h04;	// disconnect
										state   <= ST_MSGCI;
										toutcnt <= TOUTVAL[31:0];
									end
									else begin
										swait    = 2'd2;
										state   <= ST_DATA;
										toutcnt <= TOUTVAL[31:0];
									end
								end
								8'h0a, 8'h2a, 8'h8a: begin	// write
									ODAT      <= 8'h00;
									IO        <= 1'b0;
									bytecount <= {sectwid{1'b0}};
									swait      = 2'd2;
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								8'h12: begin	// inquiry
									IO        <= 1'b1;
									bytecount <= {sectwid{1'b0}};
									swait      = 2'd2;
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								8'hc2: begin	// read config
									ODAT      <= 8'h00;
									IO        <= 1'b0;
									bytecount <= {{(sectwid-4){1'b0}}, 4'b1010};
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								8'h25: begin	// read capacity (10)
									IO        <= 1'b1;
									bytecount <= {{(sectwid-4){1'b0}}, 4'b1000};
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								8'h9e: begin	// read capacity (16)
									IO        <= 1'b1;
									bytecount <= {{(sectwid-6){1'b0}}, 6'b100000};
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								default: begin
									status  <= 8'h00;
									state   <= ST_STATUS;
									toutcnt <= TOUTVAL[31:0];
								end
							endcase
						end
					end
					else begin
						REQ    <= 1'b1;
						cmdnum <= cmdnum + 4'd1;
						state  <= ST_CMDN;
					end
				end

				ST_MSGCI: begin
					REQ     <= 1'b1;
					state   <= ST_MSGCIW;
					toutcnt <= TOUTVAL[31:0];
				end

				ST_MSGCIW: begin
					if(sack) begin
						REQ     <= 1'b0;
						state   <= ST_MSGCIW2;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_MSGCIW2: begin
					if(!sack) begin
						BSYO  <= 1'b0;
						IO    <= 1'b0;
						CD    <= 1'b0;
						MSG   <= 1'b0;
						ODAT  <= 8'h00;
						state <= ST_PREPAR;
					end
				end

				ST_PREPAR: begin
					if(!sectbusy) begin
						BSYO        <= 1'b1;
						swait        = 2'd3;
						ODAT        <= 8'h00;
						ODAT[idsel] <= 1'b1;
						state       <= ST_ARBD;
						toutcnt     <= TOUTVAL[31:0];
					end
				end

				ST_ARBD: begin
					if(ssel) begin
						BSYO  <= 1'b0;
						selid = 4'd8;
						for(i=0;i<8;i=i+1) if(IDAT[i]) selid = i[3:0];
						if(selid == {1'b0, idsel}) begin
							state      <= ST_ARBD2;
							toutcnt    <= TOUTVAL[31:0];
							IO         <= 1'b1;
							ODAT       <= 8'h00;
							ODAT[inid] <= 1'b1;
							swait       = 2'd3;
						end
						else begin
							state   <= ST_BWAIT;
							toutcnt <= TOUTVAL[31:0];
						end
					end
				end

				ST_BWAIT: begin
					if(!ssel && !sbusy) begin
						BSYO        <= 1'b1;
						swait        = 2'd3;
						ODAT[idsel] <= 1'b1;
						state       <= ST_ARBD;
						toutcnt     <= TOUTVAL[31:0];
					end
				end

				ST_ARBD2: begin
					BSYO    <= 1'b1;
					state   <= ST_RESEL;
					toutcnt <= TOUTVAL[31:0];
				end

				ST_RESEL: begin
					if(!ssel) begin
						CD      <= 1'b1;
						MSG     <= 1'b1;
						ODAT    <= 8'h00;
						REQ     <= 1'b1;
						state   <= ST_MSGDI;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_MSGDI: begin
					if(sack) begin
						REQ     <= 1'b0;
						CD      <= 1'b0;
						MSG     <= 1'b0;
						state   <= ST_DATA;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_DATA: begin
					if(!sack) begin
						case(command)
							8'h03: begin
								ODAT    <= 8'h00;
								REQ     <= 1'b1;
								state   <= ST_DATAW;
								toutcnt <= TOUTVAL[31:0];
							end
							8'h08, 8'h28, 8'h88: begin
								if(!sectbusy) begin
									ODAT    <= rddat;
									REQ     <= 1'b1;
									state   <= ST_DATAW;
									toutcnt <= TOUTVAL[31:0];
								end
							end
							8'h0a, 8'h2a, 8'h8a: begin
								REQ     <= 1'b1;
								state   <= ST_DATAW;
								toutcnt <= TOUTVAL[31:0];
							end
							8'h12: begin
								ODAT    <= inqdata;
								REQ     <= 1'b1;
								state   <= ST_DATAW;
								toutcnt <= TOUTVAL[31:0];
							end
							8'h25: begin
								case(bytecount[3:0])
									4'h8: ODAT <= sects[31:24];
									4'h7: ODAT <= sects[23:16];
									4'h6: ODAT <= sects[15:8];
									4'h5: ODAT <= sects[7:0];
									4'h4: ODAT <= sectsize[31:24];
									4'h3: ODAT <= sectsize[23:16];
									4'h2: ODAT <= sectsize[15:8];
									4'h1: ODAT <= sectsize[7:0];
									default: ODAT <= 8'h00;
								endcase
								REQ     <= 1'b1;
								state   <= ST_DATAW;
								toutcnt <= TOUTVAL[31:0];
							end
							8'h9e: begin
										// EIGHT bytes of last LBA, then FOUR of
								// block length. See note 3.
								case(bytecount[7:0])
									8'h20: ODAT <= sects[63:56];
									8'h1f: ODAT <= sects[55:48];
									8'h1e: ODAT <= sects[47:40];
									8'h1d: ODAT <= sects[39:32];
									8'h1c: ODAT <= sects[31:24];
									8'h1b: ODAT <= sects[23:16];
									8'h1a: ODAT <= sects[15:8];
									8'h19: ODAT <= sects[7:0];
									8'h18: ODAT <= sectsize[31:24];
									8'h17: ODAT <= sectsize[23:16];
									8'h16: ODAT <= sectsize[15:8];
									8'h15: ODAT <= sectsize[7:0];
									default: ODAT <= 8'h00;
								endcase
								REQ     <= 1'b1;
								state   <= ST_DATAW;
								toutcnt <= TOUTVAL[31:0];
							end
							8'hc2: begin
								REQ   <= 1'b1;
								state <= ST_DATAW;
							end
							default: state <= ST_IDLE;
						endcase
					end
				end

				ST_DATAW: begin
					if(sack) begin
						REQ <= 1'b0;
						case(command)
							8'h03, 8'h25, 8'h9e: begin
								if(bytecount > sect1) begin
									bytecount <= bytecount - {{(sectwid-1){1'b0}}, 1'b1};
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								else begin
									status  <= 8'h00;
									state   <= ST_STATUS;
									toutcnt <= TOUTVAL[31:0];
								end
							end
							8'h08, 8'h28, 8'h88: begin
								if(bytecount != sectf) begin
									bytecount <= bytecount + {{(sectwid-1){1'b0}}, 1'b1};
									rdreq     <= 1'b1;
									swait      = 2'd2;
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								else begin
									if(sectcount > 32'd1) begin
										sectcount <= sectcount - 32'd1;
										lbab      <= lbab + 32'd1;
										bytecount <= {sectwid{1'b0}};
										rdreq     <= 1'b1;
										swait      = 2'd2;
										state     <= ST_DATA;
									end
									else begin
										status  <= 8'h00;
										state   <= ST_STATUS;
										toutcnt <= TOUTVAL[31:0];
									end
								end
							end
							8'h0a, 8'h2a, 8'h8a: begin
								wrdat   <= IDAT;
								wrreq   <= 1'b1;
								swait    = 2'd2;
								state   <= ST_DATAW2;
								toutcnt <= TOUTVAL[31:0];
							end
							8'h12: begin
								if(bytecount[8:0] != sectnum[8:0]) begin
									bytecount <= bytecount + {{(sectwid-1){1'b0}}, 1'b1};
									swait      = 2'd2;
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								else begin
									status  <= 8'h00;
									state   <= ST_STATUS;
									toutcnt <= TOUTVAL[31:0];
								end
							end
							8'hc2: begin
								if(bytecount > sect1) begin
									bytecount <= bytecount - {{(sectwid-1){1'b0}}, 1'b1};
									state     <= ST_DATA;
									toutcnt   <= TOUTVAL[31:0];
								end
								else begin
									status  <= 8'h00;
									state   <= ST_STATUS;
									toutcnt <= TOUTVAL[31:0];
								end
							end
							default: state <= ST_IDLE;
						endcase
					end
				end

				ST_DATAW2: begin
					if(!sectbusy) begin
						if(bytecount != sectf) begin
							bytecount <= bytecount + {{(sectwid-1){1'b0}}, 1'b1};
							state     <= ST_DATA;
							toutcnt   <= TOUTVAL[31:0];
						end
						else begin
							if(sectcount > 32'd1) begin
								sectcount <= sectcount - 32'd1;
								lbab      <= lbab + 32'd1;
								bytecount <= {sectwid{1'b0}};
								state     <= ST_DATA;
								toutcnt   <= TOUTVAL[31:0];
							end
							else begin
								status  <= 8'h00;
								state   <= ST_STATUS;
								toutcnt <= TOUTVAL[31:0];
							end
						end
					end
				end

				ST_STATUS: begin
					if(!sack) begin
						IO      <= 1'b1;
						CD      <= 1'b1;
						ODAT    <= status;
						state   <= ST_STATUSW;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_STATUSW: begin
					REQ     <= 1'b1;
					state   <= ST_STATUSW2;
					toutcnt <= TOUTVAL[31:0];
				end

				ST_STATUSW2: begin
					if(sack) begin
						REQ     <= 1'b0;
						message <= 8'h00;
						state   <= ST_MSGDO;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_MSGDO: begin
					if(!sack) begin
						ODAT    <= message;
						MSG     <= 1'b1;
						state   <= ST_MSGDOW;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_MSGDOW: begin
					REQ     <= 1'b1;
					state   <= ST_MSGDOW2;
					toutcnt <= TOUTVAL[31:0];
				end

				ST_MSGDOW2: begin
					if(sack) begin
						REQ     <= 1'b0;
						state   <= ST_END;
						toutcnt <= TOUTVAL[31:0];
					end
				end

				ST_END: begin
					if(!sack) begin
						ODAT    <= 8'h00;
						IO      <= 1'b0;
						CD      <= 1'b0;
						MSG     <= 1'b0;
						state   <= ST_FREE;
						toutcnt <= TOUTVAL[31:0];
						syncreq <= 1'b1;
						swait    = 2'd2;
					end
				end

				ST_FREE: begin
					BSYO  <= 1'b0;
					state <= ST_IDLE;
				end

				default: state <= ST_IDLE;
			endcase
		end
	end
end

assign lba      = lbab;
assign sectaddr = bytecount;

INQUIRYDATA inq (bytecount[7:0], inqdata, clk);

endmodule
