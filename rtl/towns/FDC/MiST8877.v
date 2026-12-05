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
// MiST8877 (Verilog-2005) -- MB8877 floppy controller (WD1793 compatible)
// with the media served by the HPS of MiSTer.
//
// From the original VHDL, ports identical name by name and in the same order.
// In the top: drives=2, sysfreq=SCFREQ (66667 kHz), chgext=2000 ms (default).
//
// Reads two formats:
//   RAW  (.hdm/.bin): linear offset, addr = (((C*2)+H)*spt + (R-1))*bps
//   D88            : the track table and the sector headers are walked
// The raw images are recognised by their exact size, and a file of the 1232K
// class with filler after the sectors by its header (see raw_mode below).
//
// HPS interface: one 512-byte sector at a time in `mistram`, with deferred
// write (`wrote`) and read again when the sector changes.
//
// Two library modules are INLINED instead of instantiated: `sftgen` (1 ms
// tick) and `signexts` (extension of the mount pulse) had an `integer` port
// in the original. The logic is the same, ten lines each. `CRCGENN` and
// `mistram` stay instantiated.
//============================================================================

module MiST8877 #(
	parameter drives  = 2,
	parameter sysfreq = 20000,	// kHz
	parameter chgext  = 2000	// ms
)(
	input                     cs,
	input               [1:0] addr,
	input                     rd,
	input                     wr,
	output              [7:0] rdat,
	input               [7:0] wdat,
	output                    doe,
	output reg                drq,
	output reg          [7:0] drdat,
	input               [7:0] dwdat,
	input                     dack,
	input                     dtc,	// terminal count of the DMA
	output reg                int,

	input  [drives-1:0]       dsel,
	input                     head,
	input  [drives-1:0]       motor,
	output                    dready,
	output                    dskchg,

	input                     seekwait,
	input                     txwait,
	// Drive mode, latched by fdcont at 0x20C: HISPD and MODE-B
	input                     hispd,
	input                     modeb,

	input  [drives-1:0]       mist_mounted,
	input  [drives-1:0]       mist_readonly,
	input             [63:0]  mist_imgsize,
	output reg        [31:0]  mist_lba,
	output reg [drives-1:0]   mist_rd,
	output reg [drives-1:0]   mist_wr,
	input                     mist_ack,
	input              [8:0]  mist_buffaddr,
	input              [7:0]  mist_buffdout,
	output             [7:0]  mist_buffdin,
	input                     mist_buffwr,

	output reg                mist_busyout,
	input                     mist_busyin,

	input                     clk,
	input                     rstn
);

//----------------------------------------------------------------------------
// Commands (the 4 high bits of the command register)
//----------------------------------------------------------------------------
localparam [3:0] CMD_RECARIB  = 4'b0000,
                 CMD_SEEK     = 4'b0001,
                 CMD_STEP     = 4'b0010,
                 CMD_STEPIN   = 4'b0100,
                 CMD_STEPINR  = 4'b0101,
                 CMD_STEPOUT  = 4'b0110,
                 CMD_STEPOUTR = 4'b0111,
                 CMD_RDDATA   = 4'b1000,
                 CMD_RDDATAM  = 4'b1001,
                 CMD_WRDATA   = 4'b1010,
                 CMD_WRDATAM  = 4'b1011,
                 CMD_RDADDR   = 4'b1100,
                 CMD_FINT     = 4'b1101,
                 CMD_RDTRK    = 4'b1110,
                 CMD_WRTRK    = 4'b1111;

//----------------------------------------------------------------------------
// States of the command machine
//----------------------------------------------------------------------------
localparam [6:0]
	ST_IDLE=7'd0,  ST_RAWCALC=7'd1,  ST_RAWCALC2=7'd2, ST_READTYPE=7'd3,
	ST_READTBL0=7'd4, ST_READTBL1=7'd5, ST_READTBL2=7'd6, ST_READTBL3=7'd7,
	ST_READWPROT=7'd8, ST_READSECTS=7'd9, ST_READSIZE0=7'd10, ST_READSIZE1=7'd11,
	ST_SEARCHSECT=7'd12, ST_READHEAD=7'd13, ST_READDELETED=7'd14, ST_READSTATUS=7'd15,
	ST_READ=7'd16, ST_WRITE=7'd17, ST_READWAIT=7'd18, ST_WRITEWAIT=7'd19,
	ST_CRCI0=7'd20, ST_CRCI1=7'd21, ST_CRCI2=7'd22, ST_CRCI3=7'd23,
	ST_READC=7'd24, ST_WRITEC=7'd25, ST_CRCC=7'd26,
	ST_READH=7'd27, ST_WRITEH=7'd28, ST_CRCH=7'd29,
	ST_READR=7'd30, ST_WRITER=7'd31, ST_CRCR=7'd32,
	ST_READN=7'd33, ST_WRITEN=7'd34, ST_CRCN=7'd35,
	ST_WRCRCI0=7'd36, ST_WAITCRCI0=7'd37, ST_WRCRCI1=7'd38,
	ST_SYNC=7'd39,
	ST_DATA0=7'd40, ST_DATA0X=7'd41, ST_DATA0W=7'd42,
	ST_DATA1=7'd43, ST_DATA1W=7'd44, ST_DATA2=7'd45, ST_DATA2W=7'd46,
	ST_DATA3=7'd47, ST_DATA3W=7'd48,
	ST_DATIC=7'd49, ST_DATICW=7'd50, ST_DATIH=7'd51, ST_DATIHW=7'd52,
	ST_DATIR=7'd53, ST_DATIRW=7'd54, ST_DATIN=7'd55, ST_DATINW=7'd56,
	ST_DATICRC=7'd57, ST_DATICRCW=7'd58,
	ST_DATDI0=7'd59, ST_DATDI0X=7'd60, ST_DATDI0W=7'd61,
	ST_DATDI1=7'd62, ST_DATDI1W=7'd63;
localparam [6:0]
	ST_DATDI2=7'd64, ST_DATDI2W=7'd65, ST_DATDI3=7'd66, ST_DATDI3W=7'd67,
	ST_DATDAT=7'd68, ST_DATDATW=7'd69, ST_DATDCRC=7'd70, ST_DATDCRCW=7'd71,
	ST_READCYL=7'd72,
	ST_HDRCHK0=7'd73, ST_HDRCHK1=7'd74, ST_HDRCHK2=7'd75, ST_HDRCHK3=7'd76,
	ST_HDRCHK4=7'd77;

localparam [2:0] RS_IDLE=3'd0, RS_READCHK=3'd1, RS_WRITECHK=3'd2,
                 RS_READ=3'd3, RS_READ2=3'd4, RS_WRITE=3'd5, RS_WRITE2=3'd6,
                 RS_DONE=3'd7;

//----------------------------------------------------------------------------
// Visible registers and status
//----------------------------------------------------------------------------
reg  [7:0] CR, CRproc, TR, SCR, DR;
reg        S_DRQ, S_NRDYr, S_WPROT, S_HLOAD, S_SEEKERR, S_CRCERR;
reg        S_RTYPE, S_LOSTDATA, S_INDEX, S_WFAULT, S_RECNF;
reg  [3:0] intsel;
reg        stepdir;
reg  [7:0] seekdelta;	// DR - TR when SEEK is written (two's complement)
reg        proc_bgn, proc_done, doseek;
reg        sectinc, DRwr;
reg  [7:0] DRwdat;
reg        lREADY;

reg  [7:0] CURTRACK [0:drives-1];
reg [drives-1:0] indiskb;
reg [drives-1:0] dskchgv;
reg [drives-1:0] nodext;
reg [31:0] imgsz [0:drives-1];
// Per slot, cleared at the mount: hdrchk = the header of an image of padded
// 1232K size has been looked at (ST_HDRCHK0..4), padraw = it is not a D88,
// so the image is read as a raw 1232K one.
reg [drives-1:0] hdrchk, padraw;

integer si, sj;
reg [$clog2(drives)-1:0] selunit;
reg [$clog2(drives)-1:0] curunit, imgunit;

reg [31:0] curlba;
reg  [7:0] cursect, numsects, sectcount, sectstatus;
reg  [7:0] amrc;        // next sector for READ ADDRESS: the reference's addrMarkReadCount
reg        raw_hdr;     // READ ADDRESS on a RAW image: the ID comes from these, not from the file
reg  [7:0] hdrC, hdrH, hdrR, hdrN;
reg        wrote, round, sectdeleted;
reg [31:0] trackpos, secthead, imgaddr;
reg [15:0] sectsize, datcount;
reg  [7:0] datn;
reg  [7:0] imgwdat;
reg        imgrd, imgwr, imgsync, imgdone;
reg  [2:0] ramstate, rampend;
reg        ramwr;
reg [15:0] tracklen, tlencount;
reg        crcwr, crcclr;
reg  [7:0] crcwdat;
reg        dtc_lat;
reg [16:0] wd_cnt;
reg        datwr, datrd;
reg  [7:0] datwdat;
reg  [6:0] state;
reg [23:0] idx_cnt;
// Index pulse in clocks: 166 ms of period and 2 ms high, from the clock in kHz
// (11066722 and 133334 at 66667 kHz; they were 4150000 and 50000 at 25 MHz,
// written for that clock alone). 24 bits hold 16.7 million.
localparam IDX_PERIOD = sysfreq * 166;
localparam IDX_HIGH   = sysfreq * 2;

wire [7:0] ramrdat;
wire [7:0] imgrdat = ramrdat;
wire [8:0] ramaddr = imgaddr[8:0];
wire [7:0] ramwdat = imgwdat;
wire [15:0] crcdat;
wire        crcbusy;

wire idx_hole = (indisk[selunit] && idx_cnt < IDX_HIGH[23:0]);
wire [drives-1:0] indisk;

//----------------------------------------------------------------------------
// Recognition of the RAW image, from the size LATCHED PER SLOT.
// `mist_imgsize` is a SHARED bus: it reflects the last image mounted on any
// slot, so it cannot be read live -- it is latched at the mount of its own
// slot. The sizes are EXACT and not ranges: a real .D88 (1281968 = 0x138FB0)
// would fall inside a wide range and would be read as RAW, that is as garbage.
//----------------------------------------------------------------------------
// A raw 1232K image followed by filler. The boot disks of the CD games
// circulate as .bin files: 1232 sectors of 1024 bytes in a row, as a .hdm, and
// a tail (Samurai Spirits: 1,281,280 bytes, the last 19,712 all E5). A file
// larger than 1232K and still of the 1232K media class (below 1,331,200, the
// bound of `media` below) is looked at once, at its first read or write
// command after the mount, in bytes 1Bh..1Fh (ST_HDRCHK0..4): it is a D88 by
// MAME's rule (d88_dsk.cpp:420-422: the size field at 1Ch is the file size or
// half of it, and the media byte at 1Bh is 00, 10, 20, 30 or 40), otherwise a
// raw 1232K image whose tail is never read. A real 2HD D88 (1,281,968) passes
// the rule; the exact sizes above are read as before, without the check.
//----------------------------------------------------------------------------
wire [31:0] cursize = imgsz[selunit];
wire padrange = (cursize > 32'd1261568) && (cursize < 32'd1331200);
wire geo1232  = (cursize == 32'h00134000) || padraw[selunit];
wire raw_mode = geo1232                   || (cursize == 32'h00168000)
             || (cursize == 32'h000B4000) || (cursize == 32'h000A0000)
             || (cursize == 32'h00050000);
wire [11:0] raw_bps = geo1232                   ? 12'h400 :	// 1024, 2HD 1232K
                      (cursize == 32'h00050000) ? 12'h100 :	//  256, 2D 320K
                                                  12'h200;	//  512
wire  [7:0] raw_spt = geo1232                   ? 8'h08 :	//  8, 2HD 1232K
                      (cursize == 32'h00168000) ? 8'h12 :	// 18, 2HD 1440K
                      (cursize == 32'h000B4000) ? 8'h09 :	//  9, 2DD 720K
                      (cursize == 32'h000A0000) ? 8'h08 :	//  8, 2DD 640K
                                                  8'h10;	// 16, 2D 320K

//----------------------------------------------------------------------------
// MEDIA TYPE AND DRIVE MODE (Tsugaru diskdrive.cpp:100-165 and
// fdc.cpp:134-150).
//
// The type comes from the SIZE: the reference adds up the length of all the
// sectors of the disk and then decides by thresholds; the size of the file is
// that sum plus the headers (about six per cent), and the thresholds are wide
// enough not to change the outcome.
//
// WHY IT IS NEEDED: a 2D disk (the .D77 of the old games: 40 cylinders, 16
// sectors of 256 bytes) in a 2DD/2HD drive is read with TWO head steps per
// cylinder. Tsugaru says it in one line -- "if(MEDIA_2D==mediaType)
// trackPos/=2;" -- and without that line the wrong track is always looked
// for: the disk never answers. And before that, if type and mode do not
// match, the reference answers RECORD NOT FOUND without even looking at the
// image.
//----------------------------------------------------------------------------
localparam [2:0] MED_UNK = 3'd0, MED_2D = 3'd1, MED_2DD = 3'd2,
                 MED_2HD12 = 3'd3, MED_2HD14 = 3'd4;

wire [2:0] media = (cursize == 32'd0)       ? MED_UNK   :
                   (cursize <  32'd614400)  ? MED_2D    :   //  < 600K
                   (cursize <  32'd778240)  ? MED_2DD   :   //  640K e 720K
                   (cursize <  32'd1024000) ? MED_UNK   :
                   (cursize <  32'd1331200) ? MED_2HD12 :   // 1232K
                   (cursize <  32'd1433600) ? MED_UNK   :
                   (cursize <  32'd1536000) ? MED_2HD14 : MED_UNK;

// GetDriveMode (diskdrive.cpp:1311-1332)
wire [2:0] drvmode = (hispd && modeb) ? MED_2HD14 :
                     hispd            ? MED_2HD12 : MED_2DD;

// CheckMediaTypeAndDriveModeCompatible: a 2D is read as a 2DD, and the drive
// does not tell 640K from 720K (diskdrive.h:281-301).
wire [2:0] media_n  = (media == MED_2D) ? MED_2DD : media;
wire       media_ok = (media_n == drvmode);
// ...ForFormat: a 1232K can be formatted as 1440K and the other way round (307-330)
wire       media_okf = media_ok ||
                       ((media_n == MED_2HD12 || media_n == MED_2HD14) &&
                        (drvmode == MED_2HD12 || drvmode == MED_2HD14));

// Track used to search inside the image: on a 2D it is half the physical
// one, because the drive makes two steps per cylinder.
wire [7:0] eff_track = (media == MED_2D) ? {1'b0, CURTRACK[selunit][7:1]}
                                         : CURTRACK[selunit];

wire S_TRK0 = (CURTRACK[selunit] == 8'h00);
// DriveReady of Tsugaru (diskdrive.cpp:1346-1361) needs a drive SELECTED
// (driveSelectBit != 0) with a disk in it. With no drive selected selunit
// falls back to 0 (see below), and a disk in drive 0 made the FDC answer
// "ready" where the reference answers "not ready".
wire drvsel = (dsel != {drives{1'b0}});
wire READY  = (drvsel && indisk[selunit] && motor[selunit]);
// S_NRDY = disk present only, WITHOUT the motor (Tsugaru diskdrive.cpp
// DriveReady): the motor is for FREADY of 0x208. Tied to the motor, the BIOS
// read "not ready" before the spin-up and aborted.
wire S_NRDY = ~(drvsel && indisk[selunit]);
wire S_BUSY = (state != ST_IDLE);
wire S_BUSYm = (CR[7:4] == CMD_FINT) ? 1'b0 : S_BUSY;

wire [1:0] CMDTYPE = ~CR[7]                    ? 2'b00 :
                     (CR[7:6] == 2'b10)        ? 2'b01 :
                     (CR[7:4] == CMD_FINT)     ? 2'b11 : 2'b10;

wire [7:0] CRST = (CR[7:4] == CMD_FINT && !S_BUSY) ? CR :
                  (CR[7:4] == CMD_FINT)            ? CRproc : CR;

wire [7:0] STR =
	(CRST[7:5] == CMD_RDDATA[3:1]) ? {S_NRDY, 1'b0, S_RTYPE, S_RECNF, S_CRCERR, S_LOSTDATA, S_DRQ, S_BUSYm} :
	(CRST[7:5] == CMD_WRDATA[3:1]) ? {S_NRDY, S_WPROT, S_WFAULT, S_RECNF, S_CRCERR, S_LOSTDATA, S_DRQ, S_BUSYm} :
	(CRST[7:4] == CMD_RDADDR)      ? {S_NRDY, 2'b00, S_RECNF, S_CRCERR, S_LOSTDATA, S_DRQ, S_BUSYm} :
	// Force Interrupt, and 0FEH of the System ROM which the reference reports the
	// same way (MakeUpStatus(0xD0)): bit 5 is drive ready there, not head load
	(CRST[7:4] == CMD_FINT || CR == 8'hFE) ? {S_NRDY, S_WPROT, ~S_NRDY, 2'b00, S_TRK0, (S_INDEX | idx_hole), S_BUSYm} :
	(CRST[7:4] == CMD_RDTRK)       ? {S_NRDY, 4'b0000, S_LOSTDATA, S_DRQ, S_BUSYm} :
	(CRST[7:4] == CMD_WRTRK)       ? {S_NRDY, S_WPROT, S_WFAULT, 2'b00, S_LOSTDATA, S_DRQ, S_BUSYm} :
	                                 {S_NRDY, S_WPROT, S_HLOAD, S_SEEKERR, S_CRCERR, S_TRK0, (S_INDEX | idx_hole), S_BUSYm};

assign rdat   = (addr == 2'b00) ? STR :
                (addr == 2'b01) ? TR  :
                (addr == 2'b10) ? SCR :
                (addr == 2'b11) ? DR  : 8'h00;
assign doe    = (cs && rd);
assign dready = READY;
assign dskchg = dskchgv[selunit];

// selected drive: in the original the loop went from drives-1 down to 0
// assigning every time, so the LAST iteration won, that is the LOWEST index.
always @* begin
	selunit = 0;
	for(si = drives-1; si >= 0; si = si - 1)
		if(dsel[si]) selunit = si[$clog2(drives)-1:0];
end

wire [7:0] nxtsect = ((cursect + 8'd1) < numsects) ? (cursect + 8'd1) : 8'h00;
// READ ADDRESS: the sector at amrc, from the start of the track when amrc is past
// the end (diskdrive.cpp:341-344); on a RAW image the IDs are C = track, H, R = 1..spt
wire [7:0] amrc_eff  = (amrc < numsects) ? amrc : 8'h00;
wire [7:0] amrc_effr = (amrc < raw_spt)  ? amrc : 8'h00;
wire [7:0] raw_n     = (raw_bps == 12'h400) ? 8'd3 : (raw_bps == 12'h200) ? 8'd2 : 8'd1;
wire [7:0] hdrCb = raw_hdr ? hdrC : imgrdat;
wire [7:0] hdrHb = raw_hdr ? hdrH : imgrdat;
wire [7:0] hdrRb = raw_hdr ? hdrR : imgrdat;
wire [7:0] hdrNb = raw_hdr ? hdrN : imgrdat;
// D88 sector status (d77.h): 0xB0 data CRC error, 0xF0 record not found
wire sect_crc = (sectstatus == 8'hB0);
wire sect_rnf = (sectstatus == 8'hF0);

wire [15:0] datlen = (datn == 8'h00) ? 16'h0080 : (datn == 8'h01) ? 16'h0100 :
                     (datn == 8'h02) ? 16'h0200 : (datn == 8'h03) ? 16'h0400 :
                     (datn == 8'h04) ? 16'h0800 : (datn == 8'h05) ? 16'h1000 :
                     (datn == 8'h06) ? 16'h2000 : (datn == 8'h07) ? 16'h4000 :
                     (datn == 8'h08) ? 16'h8000 : 16'h0000;

//----------------------------------------------------------------------------
// 1 ms tick (it was the module `sftgen`, inlined)
//----------------------------------------------------------------------------
reg [$clog2(sysfreq):0] mscount;
reg                     mssft;
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin mscount <= 0; mssft <= 1'b0; end
	else if(mscount > 1) begin mscount <= mscount - 1'b1; mssft <= 1'b0; end
	else begin mssft <= 1'b1; mscount <= sysfreq[$clog2(sysfreq):0] - 1'b1; end
end

//----------------------------------------------------------------------------
// Extension of the mount pulse (it was `signexts`, inlined): the disk stays
// "changed" for chgext milliseconds after the mount.
//----------------------------------------------------------------------------
reg [$clog2(chgext):0] nodcount [0:drives-1];
integer ni;
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		for(ni=0; ni<drives; ni=ni+1) begin nodcount[ni] <= 0; nodext[ni] <= 1'b0; end
	end
	else begin
		for(ni=0; ni<drives; ni=ni+1) begin
			if(mist_mounted[ni]) begin
				nodcount[ni] <= chgext[$clog2(chgext):0] - 1'b1;
				nodext[ni]   <= 1'b1;
			end
			else if(mssft) begin
				if(nodcount[ni] > 0) nodcount[ni] <= nodcount[ni] - 1'b1;
				else                 nodext[ni]   <= 1'b0;
			end
		end
	end
end

genvar gi;
generate
	for(gi=0; gi<drives; gi=gi+1) begin : dischi
		assign indisk[gi] = indiskb[gi] & ~nodext[gi];
	end
endgenerate

//----------------------------------------------------------------------------
// Periodic index pulse (~166 ms period, ~2 ms high). The BIOS and the games
// wait for the index in the Type-I / Force-Interrupt state: without a
// periodic pulse that wait would never end.
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) idx_cnt <= 24'd0;
	else      idx_cnt <= (idx_cnt >= IDX_PERIOD[23:0]) ? 24'd0 : (idx_cnt + 24'd1);
end

//----------------------------------------------------------------------------
// Command/track/sector/data registers and interrupt
//----------------------------------------------------------------------------
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		CR      <= 8'h00;
		TR      <= 8'h00;
		SCR     <= 8'h01;	// Tsugaru diskdrive.cpp: _sectorReg=1 at reset
		DR      <= 8'h00;
		int     <= 1'b0;
		intsel  <= 4'h0;
		stepdir <= 1'b0;
		seekdelta <= 8'h00;
		proc_bgn<= 1'b0;
		doseek  <= 1'b0;
		lREADY  <= 1'b0;
	end
	else begin
		proc_bgn <= 1'b0;
		doseek   <= 1'b0;

		if(cs && wr) begin
			case(addr)
			2'b00: begin
				CR <= wdat;
				// 0FEH from the System ROM is not a command of the MB8877: as in the
				// reference (DiskDrive::SendCommand) nothing runs and no interrupt is
				// raised. Before, it ran as a WRITE TRACK with bit 3 set, which ended
				// at once and raised the interrupt, 126 times during a boot.
				if(wdat != 8'hFE) case(wdat[7:4])
				CMD_RECARIB: begin TR <= 8'h00; stepdir <= 1'b1; proc_bgn <= 1'b1; doseek <= 1'b1; end
				CMD_SEEK: begin
					if(TR < DR)      stepdir <= 1'b0;
					else if(TR > DR) stepdir <= 1'b1;
					// the head moves by DR - TR, not to DR (see ST_IDLE)
					seekdelta <= DR - TR;
					TR <= DR; doseek <= 1'b1; proc_bgn <= 1'b1;
				end
				CMD_STEP:    begin proc_bgn <= 1'b1; doseek <= 1'b1; end
				CMD_STEPIN:  begin stepdir <= 1'b0; doseek <= 1'b1; proc_bgn <= 1'b1; end
				CMD_STEPOUT: begin stepdir <= 1'b1; doseek <= 1'b1; proc_bgn <= 1'b1; end
				4'b0011:     TR <= stepdir ? (TR - 8'd1) : (TR + 8'd1);
				CMD_STEPINR: begin stepdir <= 1'b0; TR <= TR + 8'd1; proc_bgn <= 1'b1; end
				CMD_STEPOUTR:begin stepdir <= 1'b1; TR <= TR - 8'd1; proc_bgn <= 1'b1; end
				CMD_FINT:    intsel <= wdat[3:0];
				default:
					// the command starts if the disk is there; the motor is NOT
					// needed, because the BIOS can send READ before the spin-up
					if(indisk[selunit]) proc_bgn <= 1'b1;
				endcase
			end
			2'b01: TR  <= wdat;
			2'b10: SCR <= wdat;
			2'b11: DR  <= wdat;
			endcase
		end

		if(sectinc) SCR <= SCR + 8'd1;
		if(DRwr)    DR  <= DRwdat;

		// INT clears ONLY on an access to the status/command register 0x200
		// (Tsugaru fdc.cpp:573 and :629). Before, it cleared on any read of
		// the FDC, at any address: spurious clears.
		if(proc_done) int <= 1'b1;
		else if(cs && (rd || wr) && addr == 2'b00) int <= 1'b0;

		if(intsel[0] && !lREADY &&  READY) int <= 1'b1;
		if(intsel[1] &&  lREADY && !READY) int <= 1'b1;
		if(intsel[2] && S_INDEX)           int <= 1'b1;
		// Immediate Force-Interrupt: NOT raised again during the access to
		// 0x200, where the clear takes precedence, otherwise the clear would be
		// cancelled in the same cycle.
		if(intsel[3] && !(cs && (rd || wr) && addr == 2'b00)) int <= 1'b1;

		lREADY <= READY;
	end
end

//----------------------------------------------------------------------------
// Handshake of the data register, to the CPU and to the DMA
//----------------------------------------------------------------------------
reg lwr, lrd;
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		lwr <= 1'b0; lrd <= 1'b0;
		datwr <= 1'b0; datrd <= 1'b0; datwdat <= 8'h00;
	end
	else begin
		datwr <= 1'b0;
		datrd <= 1'b0;

		if(cs && wr && addr == 2'b11) begin
			if(!lwr) begin datwdat <= wdat; datwr <= 1'b1; end
			lwr <= 1'b1;
		end
		else lwr <= 1'b0;

		// DEFECT FIXED. The original wrote "lrd:='0'" in THIS branch, and in
		// the whole file lrd was NEVER set to '1': the elsif branch was dead
		// and datrd fired only from the DMA path. Reads of the data register
		// not through DMA never consumed a byte. The intent was an edge
		// detector -- armed on the access, fired on the release.
		if(cs && rd && addr == 2'b11) lrd <= 1'b1;
		else if(lrd) begin datrd <= 1'b1; lrd <= 1'b0; end

		if(dack) begin datwdat <= dwdat; datwr <= 1'b1; datrd <= 1'b1; end
	end
end

//----------------------------------------------------------------------------
// Disk presence and disk changed. The size is LATCHED per slot at the mount:
// `mist_imgsize` is a bus shared by all the slots.
//----------------------------------------------------------------------------
integer mi;
always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		for(mi=0; mi<drives; mi=mi+1) begin
			indiskb[mi] <= 1'b0;
			dskchgv[mi] <= 1'b0;
			imgsz[mi]   <= 32'd0;
		end
	end
	else begin
		for(mi=0; mi<drives; mi=mi+1) begin
			if(mist_mounted[mi]) begin
				dskchgv[mi] <= 1'b1;
				imgsz[mi]   <= mist_imgsize[31:0];
				indiskb[mi] <= (mist_imgsize != 64'd0);
			end
		end
		if(doseek) dskchgv[selunit] <= 1'b0;
		// DSKCHG clears at EVERY write of the command register 0x200, as
		// Tsugaru fdc.cpp:572. Clearing it only on seek, the BIOS saw "disk
		// changed" and did not go on with the boot after the non-seek commands.
		if(cs && wr && addr == 2'b00) dskchgv[selunit] <= 1'b0;
	end
end

//----------------------------------------------------------------------------
// Sector buffer, shared with the HPS
//----------------------------------------------------------------------------
mistram imgram (
	.address_a(ramaddr), .address_b(mist_buffaddr), .clock(clk),
	.data_a(ramwdat),    .data_b(mist_buffdout),
	// only this module's own HPS transfer writes the buffer: sd_buff_wr is
	// shared by all hps_io slots (sys/sd_card.sv:93 uses sd_ack & sd_buff_wr).
	// Before, an HDD read from the HPS overwrote the cached floppy sector.
	.wren_a(ramwr),      .wren_b(mist_buffwr & mist_ack),
	.q_a(ramrdat),       .q_b(mist_buffdin));

//----------------------------------------------------------------------------
// Command machine
//----------------------------------------------------------------------------
reg [31:0] tmpaddr;
reg [16:0] linsect;

// physical track after SEEK: current track plus the signed DR - TR
wire signed [9:0] seek_sum = $signed({2'b00, CURTRACK[selunit]}) + $signed({{2{seekdelta[7]}}, seekdelta});

// The image address is always a base plus an offset: the command machine sets
// them (blocking, every activation, never read before) and one adder makes it.
// sh_next: the header of the next sector, after this one's data and CRC.
reg  [31:0] ia_b, ia_o;
reg         ia_ld;
wire [31:0] sh_next = secthead + {16'd0, sectsize} + 32'h10;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		ia_ld = 1'b0; ia_b = 32'd0; ia_o = 32'd0;
		S_DRQ <= 1'b0; S_WPROT <= 1'b0; S_HLOAD <= 1'b0; S_SEEKERR <= 1'b0;
		S_CRCERR <= 1'b0; S_RTYPE <= 1'b0; S_LOSTDATA <= 1'b0; S_INDEX <= 1'b0;
		S_WFAULT <= 1'b0; S_RECNF <= 1'b0;
		tmpaddr <= 32'd0; imgwdat <= 8'h00; drq <= 1'b0; DRwdat <= 8'h00;
		datcount <= 16'd0; imgunit <= 0;
		for(sj=0; sj<drives; sj=sj+1) CURTRACK[sj] <= 8'h00;
		round <= 1'b0; imgaddr <= 32'd0; cursect <= 8'h00;
		crcwdat <= 8'h00; crcwr <= 1'b0; crcclr <= 1'b0; CRproc <= 8'h00;
		tracklen <= 16'd0; tlencount <= 16'd0; secthead <= 32'd0; datn <= 8'h00;
		dtc_lat <= 1'b0; state <= ST_IDLE;
		proc_done <= 1'b0; sectinc <= 1'b0; DRwr <= 1'b0;
		imgrd <= 1'b0; imgwr <= 1'b0; imgsync <= 1'b0; drdat <= 8'h00;
		numsects <= 8'h00; sectcount <= 8'h00; sectsize <= 16'd0;
		amrc <= 8'h00; raw_hdr <= 1'b0; hdrC <= 8'h00; hdrH <= 8'h00; hdrR <= 8'h00; hdrN <= 8'h00;
		sectdeleted <= 1'b0; sectstatus <= 8'h00; trackpos <= 32'd0;
		wd_cnt <= 17'd0; linsect <= 17'd0;
		hdrchk <= {drives{1'b0}}; padraw <= {drives{1'b0}};
	end
	else begin
		// imgaddr: base and offset of this clock (none: unchanged), one adder below
		ia_ld = 1'b0; ia_b = 32'd0; ia_o = 32'd0;
		proc_done <= 1'b0;
		// Every command written to the command register starts with the error
		// flags cleared: Tsugaru DiskDrive::SendCommand (diskdrive.cpp:996-1167),
		// which TownsFDC::SendCommand calls (fdc.cpp:36-38). Before, S_RECNF and
		// S_LOSTDATA stayed set until reset, and S_RTYPE was cleared only by reads.
		// Force Interrupt on a busy controller is the exception: Tsugaru keeps the
		// status of the interrupted command ("Other bits stays the same",
		// diskdrive.cpp:1149-1156), which here is CRproc plus these flags.
		if(cs && wr && addr == 2'b00 && wdat != 8'hFE && !(wdat[7:4] == CMD_FINT && S_BUSY)) begin
			S_RTYPE <= 1'b0; S_RECNF <= 1'b0; S_CRCERR <= 1'b0;
			S_LOSTDATA <= 1'b0; S_WFAULT <= 1'b0;
		end
		// The terminal count of the DMA arrives in a cycle different from
		// dack, so it is latched. It clears when a new command starts.
		if(dtc)      dtc_lat <= 1'b1;
		if(proc_bgn) dtc_lat <= 1'b0;
		imgrd   <= 1'b0;
		imgwr   <= 1'b0;
		imgsync <= 1'b0;
		sectinc <= 1'b0;
		DRwr    <= 1'b0;
		S_INDEX <= 1'b0;
		crcwr   <= 1'b0;
		crcclr  <= 1'b0;

		if(CR[7:4] == CMD_WRTRK && tlencount > tracklen) begin
			imgsync <= 1'b1; drq <= 1'b0; S_DRQ <= 1'b0;
			state <= ST_SYNC;
		end
		// Force Interrupt: in the original the comparison was 'CR=CMD_FINT',
		// eight bits against four, and it never fired -- the abort of a hung
		// command did not work and the FDC stayed with BUSY high.
		else if(CR[7:4] == CMD_FINT && state != ST_IDLE && state != ST_SYNC) begin
			imgsync <= 1'b1; drq <= 1'b0; S_DRQ <= 1'b0;
			state <= ST_SYNC;
		end
		else begin
			case(state)
			//-------------------------------------------------------------
			ST_IDLE: if(proc_bgn) begin
				CRproc <= CR;
				raw_hdr <= 1'b0;
				case(CR[7:4])
				CMD_RECARIB: begin
					CURTRACK[selunit] <= 8'h00; proc_done <= 1'b1;
					S_HLOAD <= 1'b0; S_CRCERR <= 1'b0; S_SEEKERR <= 1'b0;
				end
				// Type I: the head moves by DR - TR on SEEK (Tsugaru fdc.cpp:85-87,
				// MAME wd_fdc.cpp:412 and 455-457 step until the track register
				// reaches DR), one track on STEP, and stops at the physical limits
				// 0..85 with no error: neither reference raises a seek error there
				// (Tsugaru never sets it, MAME only when verify finds no ID). Before,
				// SEEK jumped to DR and the limits raised SEEK ERROR.
				CMD_SEEK: begin
					CURTRACK[selunit] <= (seek_sum[9])         ? 8'h00 :
					                     (seek_sum > 10'sd85)  ? 8'h55 : seek_sum[7:0];
					S_SEEKERR <= 1'b0;
					proc_done <= 1'b1; S_HLOAD <= 1'b0; S_CRCERR <= 1'b0;
				end
				CMD_STEP, 4'b0011: begin
					if(!stepdir) begin
						if(CURTRACK[selunit] < 8'h55) CURTRACK[selunit] <= CURTRACK[selunit] + 8'd1;
					end
					else begin
						if(CURTRACK[selunit] != 8'h00) CURTRACK[selunit] <= CURTRACK[selunit] - 8'd1;
					end
					S_SEEKERR <= 1'b0;
					proc_done <= 1'b1; S_HLOAD <= 1'b0; S_CRCERR <= 1'b0;
				end
				CMD_STEPIN, CMD_STEPINR: begin
					if(CURTRACK[selunit] < 8'h55) CURTRACK[selunit] <= CURTRACK[selunit] + 8'd1;
					S_SEEKERR <= 1'b0;
					proc_done <= 1'b1; S_HLOAD <= 1'b0; S_CRCERR <= 1'b0;
				end
				CMD_STEPOUT, CMD_STEPOUTR: begin
					if(CURTRACK[selunit] != 8'h00) CURTRACK[selunit] <= CURTRACK[selunit] - 8'd1;
					S_SEEKERR <= 1'b0;
					proc_done <= 1'b1; S_HLOAD <= 1'b0; S_CRCERR <= 1'b0;
				end
				CMD_RDDATA, CMD_RDDATAM, CMD_WRDATA, CMD_WRDATAM, CMD_RDADDR: begin
					imgunit  <= selunit;
					S_CRCERR <= 1'b0;
					if(CR[7:4] == CMD_RDDATA || CR[7:4] == CMD_RDDATAM) S_RTYPE <= 1'b0;
					// Media type and drive mode incompatible: RECORD NOT
					// FOUND without touching the image (fdc.cpp:255-259 and 271-274).
					if(!media_ok) begin
						S_RECNF <= 1'b1;
						proc_done <= 1'b1; state <= ST_IDLE;
					end
					// padded 1232K size, first command since the mount: D88 or raw
					// is decided from bytes 1Bh..1Fh (ST_HDRCHK0..4)
					else if(padrange && !hdrchk[selunit]) begin
						ia_ld = 1'b1; ia_b = 32'd0; ia_o = 32'h0000001b;
						imgrd   <= 1'b1;
						state   <= ST_HDRCHK0;
					end
					else if(raw_mode) state <= ST_RAWCALC;
					else begin
						ia_ld = 1'b1; ia_b = 32'd0; ia_o = 32'h00000020 + {21'd0, eff_track, head, 2'b00};
						imgrd   <= 1'b1;
						state   <= ST_READTBL0;
					end
				end
				CMD_WRTRK: begin
					if(!media_okf) begin
						S_RECNF <= 1'b1;
						proc_done <= 1'b1;
					end
					else if(!CR[3]) begin
						imgunit  <= selunit;
						ia_ld = 1'b1; ia_b = 32'd0; ia_o = 32'h0000001b;
						imgrd    <= 1'b1;
						state    <= ST_READTYPE;
						S_CRCERR <= 1'b0;
					end
					else proc_done <= 1'b1;
				end
				default: proc_done <= 1'b1;
				endcase
			end

			//------------- RAW path: linear offset, no D88 -------------
			ST_RAWCALC: begin
				linsect  <= {eff_track, head} * raw_spt + {9'd0, SCR} - 17'd1;
				sectsize <= {4'h0, raw_bps};
				numsects <= raw_spt;
				round    <= 1'b0;
				// A RAW image has sector IDs C = physical track and R = 1..spt
				// (Tsugaru builds them that way when it loads a RAW file). A read
				// finds the sector only if C matches the track register and R is
				// in range, as the D88 path below (Tsugaru diskdrive.cpp:215-218,
				// MAME wd_fdc.cpp:543). Before, any TR and any R read some block.
				if(CR[7:5] == 3'b100 &&
				   (TR != CURTRACK[selunit] || SCR == 8'h00 || SCR > raw_spt)) begin
					S_RECNF <= 1'b1; S_INDEX <= 1'b1;
					proc_done <= 1'b1; state <= ST_IDLE;
				end
				else state <= ST_RAWCALC2;
			end
			ST_RAWCALC2: begin
				ia_ld = 1'b1; ia_b = {15'd0, linsect} * {20'd0, raw_bps}; ia_o = 32'd0;
				datcount <= 16'h0001;
				sectstatus <= 8'h00;
				S_WPROT  <= mist_readonly[selunit];
				case(CR[7:5])
				3'b100: begin
					// the sector found is R: the next READ ADDRESS starts after it
					amrc <= (SCR < raw_spt) ? SCR : 8'h00;
					imgrd <= 1'b1; state <= ST_READ;
				end
				3'b101: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_WRITE; end
				default:
					if(CR[7:4] == CMD_RDADDR) begin
						// READ ADDRESS on a RAW image: the ID of the sector at the rotation
						// position, C = track of the image, H = side, R = 1..spt, N of the
						// format, with its CRC. Before, RAW images answered nothing.
						raw_hdr <= 1'b1;
						hdrC <= eff_track; hdrH <= {7'd0, head}; hdrR <= amrc_effr + 8'd1; hdrN <= raw_n;
						amrc <= amrc_effr + 8'd1;
						crcclr <= 1'b1; crcwdat <= 8'ha1; crcwr <= 1'b1;
						state  <= ST_CRCI0;
					end
					else begin proc_done <= 1'b1; state <= ST_IDLE; end
				endcase
			end

			//---------- header of an image of padded 1232K size ----------------
			// Bytes 1Bh..1Fh, one per state as the track table below: 1Bh into
			// tmpaddr[31:24], the size field 1Ch..1Eh into tmpaddr[23:0], 1Fh
			// read in ST_HDRCHK4. MAME's rule (d88_dsk.cpp:420-422) decides.
			ST_HDRCHK0: if(imgdone) begin
				tmpaddr[31:24] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_HDRCHK1;
			end
			ST_HDRCHK1: if(imgdone) begin
				tmpaddr[7:0] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_HDRCHK2;
			end
			ST_HDRCHK2: if(imgdone) begin
				tmpaddr[15:8] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_HDRCHK3;
			end
			ST_HDRCHK3: if(imgdone) begin
				tmpaddr[23:16] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_HDRCHK4;
			end
			ST_HDRCHK4: if(imgdone) begin
				hdrchk[imgunit] <= 1'b1;
				if((({imgrdat, tmpaddr[23:0]} == cursize) ||
				    ({imgrdat, tmpaddr[23:0]} == {1'b0, cursize[31:1]})) &&
				   tmpaddr[27:24] == 4'h0 && tmpaddr[31:28] <= 4'h4) begin
					// D88: the track table, as the command start does
					ia_ld = 1'b1; ia_b = 32'd0; ia_o = 32'h00000020 + {21'd0, eff_track, head, 2'b00};
					imgrd <= 1'b1;
					state <= ST_READTBL0;
				end
				else begin
					// raw 1232K: raw_mode and geo1232 hold from the next clock
					padraw[imgunit] <= 1'b1;
					state <= ST_RAWCALC;
				end
			end

			//----------------------- parser D88 --------------------------------
			ST_READTYPE: if(imgdone) begin
				case(imgrdat)
				8'h20:   tracklen <= 16'd10416;
				8'h30:   tracklen <= 16'd12500;
				default: tracklen <= 16'd6250;
				endcase
				ia_ld = 1'b1; ia_b = 32'd0; ia_o = 32'h00000020 + {21'd0, eff_track, head, 2'b00};
				imgrd   <= 1'b1;
				state   <= ST_READTBL0;
			end
			ST_READTBL0: if(imgdone) begin
				tmpaddr[7:0] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_READTBL1;
			end
			ST_READTBL1: if(imgdone) begin
				tmpaddr[15:8] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_READTBL2;
			end
			ST_READTBL2: if(imgdone) begin
				tmpaddr[23:16] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_READTBL3;
			end
			ST_READTBL3: if(imgdone) begin
				tmpaddr[31:24] <= imgrdat; ia_ld = 1'b1; ia_b = 32'd0; ia_o = 32'h0000001a; imgrd <= 1'b1;
				state <= ST_READWPROT;
			end
			ST_READWPROT: if(imgdone) begin
				S_WPROT  <= (imgrdat == 8'h10);
				trackpos <= tmpaddr;
				secthead <= tmpaddr;
				ia_ld = 1'b1; ia_b = tmpaddr; ia_o = 32'd4;
				imgrd    <= 1'b1;
				state    <= ST_READSECTS;
			end
			ST_READSECTS: if(imgdone) begin
				numsects  <= imgrdat;
				sectcount <= 8'h00;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'he;
				imgrd     <= 1'b1;
				round     <= 1'b0;
				state     <= ST_READSIZE0;
			end
			ST_READSIZE0: if(imgdone) begin
				sectsize[7:0] <= imgrdat; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1; imgrd <= 1'b1;
				state <= ST_READSIZE1;
			end
			ST_READSIZE1: if(imgdone) begin
				sectsize[15:8] <= imgrdat;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd2;
				imgrd   <= 1'b1;
				case(CR[7:4])
				CMD_WRTRK:
					if(S_WPROT) begin proc_done <= 1'b1; state <= ST_IDLE; end
					else begin drq <= 1'b1; S_DRQ <= 1'b1; tlencount <= 16'd0; state <= ST_DATA0; end
				CMD_WRDATA, CMD_WRDATAM:
					if(S_WPROT) begin proc_done <= 1'b1; state <= ST_IDLE; end
					else state <= ST_SEARCHSECT;
				default: state <= ST_SEARCHSECT;
				endcase
			end
			ST_SEARCHSECT: if(imgdone) begin
				if(imgrdat == SCR && CR[7:5] == 3'b100) begin
					// read: R matches, now C must match the track register
					ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd0; imgrd <= 1'b1;
					state   <= ST_READCYL;
					cursect <= sectcount;
				end
				else if(imgrdat == SCR && CR[7:5] == 3'b101) begin
					// write: R only, as before (Tsugaru finds the sector to write by
					// R, fdc.cpp:289; MAME also compares C: the references differ,
					// so puu's behaviour stays)
					ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd1; imgrd <= 1'b1;
					state   <= ST_READHEAD;
					cursect <= sectcount;
				end
				else if(CR[7:4] == CMD_RDADDR && sectcount == amrc_eff) begin
					// the sector at the rotation position (diskdrive.cpp:327-379); the
					// walk below goes on to it. Before, always the first of the track.
					crcclr <= 1'b1; crcwdat <= 8'ha1; crcwr <= 1'b1;
					state  <= ST_CRCI0;
					amrc   <= amrc_eff + 8'd1;
				end
				else begin
					if((sectcount + 8'd1) < numsects) begin
						sectcount <= sectcount + 8'd1;
						ia_ld = 1'b1; ia_b = sh_next; ia_o = 32'he;
						secthead  <= sh_next;
						imgrd     <= 1'b1;
						state     <= ST_READSIZE0;
					end
					else if(!round) begin
						round    <= 1'b1;
						ia_ld = 1'b1; ia_b = trackpos; ia_o = 32'h0e;
						secthead <= trackpos;
						imgrd    <= 1'b1;
						state    <= ST_READSIZE0;
					end
					else if(dtc_lat) begin
					// track exhausted but the DMA has already finished: clean close,
						// no false RECORD NOT FOUND
						proc_done <= 1'b1; state <= ST_IDLE;
					end
					else begin
						S_RECNF <= 1'b1; S_INDEX <= 1'b1;
						proc_done <= 1'b1; state <= ST_IDLE;
					end
				end
			end
			// Read: the sector ID's C must match the track register, in both
			// references (Tsugaru diskdrive.cpp:215-218 d77Sector.C()==C with C =
			// track register, fdc.cpp:191-193; MAME wd_fdc.cpp:543). Before, only
			// R was compared. On a mismatch the search goes on to the next sector.
			ST_READCYL: if(imgdone) begin
				if(imgrdat == TR) begin
					ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd1; imgrd <= 1'b1;
					state   <= ST_READHEAD;
				end
				else if((sectcount + 8'd1) < numsects) begin
					sectcount <= sectcount + 8'd1;
					ia_ld = 1'b1; ia_b = sh_next; ia_o = 32'he;
					secthead  <= sh_next;
					imgrd     <= 1'b1;
					state     <= ST_READSIZE0;
				end
				else if(!round) begin
					round    <= 1'b1;
					ia_ld = 1'b1; ia_b = trackpos; ia_o = 32'h0e;
					secthead <= trackpos;
					imgrd    <= 1'b1;
					state    <= ST_READSIZE0;
				end
				else if(dtc_lat) begin
					proc_done <= 1'b1; state <= ST_IDLE;
				end
				else begin
					S_RECNF <= 1'b1; S_INDEX <= 1'b1;
					proc_done <= 1'b1; state <= ST_IDLE;
				end
			end
			ST_READHEAD: if(imgdone) begin
				if(!CR[1] || (CR[3] == imgrdat[0] && imgrdat[7:1] == 7'b0000000)) begin
					if(CR[7:5] == 3'b100) amrc <= ((sectcount + 8'd1) < numsects) ? (sectcount + 8'd1) : 8'h00;
					ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd7;
					case(CR[7:5])
					3'b101: begin imgwdat <= CR[0] ? 8'h10 : 8'h00; imgwr <= 1'b1; end
					default: imgrd <= 1'b1;
					endcase
					state <= ST_READDELETED;
				end
				else begin
					// next sector only if there is one: "sectcount < numsects" was
					// true on the last sector too, and the search read a header past
					// the end of the track (ST_SEARCHSECT and ST_READCYL use +1)
					if((sectcount + 8'd1) < numsects) begin
						sectcount <= sectcount + 8'd1;
						ia_ld = 1'b1; ia_b = sh_next; ia_o = 32'he;
						secthead  <= sh_next;
						imgrd     <= 1'b1;
						state     <= ST_READSIZE0;
					end
					else if(!round) begin
						round <= 1'b1;
						ia_ld = 1'b1; ia_b = trackpos; ia_o = 32'he;
						secthead <= trackpos;
						imgrd    <= 1'b1;
						state    <= ST_READSIZE0;
					end
					else begin
						S_RECNF <= 1'b1; S_INDEX <= 1'b1;
						proc_done <= 1'b1; state <= ST_IDLE;
					end
				end
			end
			ST_READDELETED: if(imgdone) begin
				sectdeleted <= (imgrdat != 8'h00);
				if(imgrdat != 8'h00) S_RTYPE <= 1'b1;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd8;
				case(CR[7:5])
				3'b101: begin imgwdat <= CR[0] ? 8'h10 : 8'h00; imgwr <= 1'b1; end
				default: imgrd <= 1'b1;
				endcase
				state <= ST_READSTATUS;
			end
			ST_READSTATUS: if(imgdone) begin
				sectstatus <= imgrdat;
				datcount   <= 16'h0001;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'h10;
				case(CR[7:5])
				3'b100: begin imgrd <= 1'b1; state <= ST_READ; end
				3'b101: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_WRITE; end
				default: state <= ST_IDLE;
				endcase
			end

			//--------------------------- read-------------------------------
			ST_READ: if(imgdone) begin
				DRwdat <= imgrdat; DRwr <= 1'b1; drdat <= imgrdat;
				drq <= 1'b1; S_DRQ <= 1'b1;
				wd_cnt <= {17{1'b1}};	// arms the watchdog of this byte
				state  <= ST_READWAIT;
			end
			ST_READWAIT: begin
				if(wd_cnt != 0) wd_cnt <= wd_cnt - 17'd1;
				if(dtc_lat && !datrd) begin
					// DMA terminal count and no more bytes taken: the transfer ends
					// with LOST DATA, as in Tsugaru, both when the count ran out
					// before this sector (fdc.cpp:197-199 and 234-238, "Linux for
					// TOWNS FD driver expects to receive LOST DATA") and in the
					// middle of it (fdc.cpp:203-216). Before, it ended with no error.
					drq <= 1'b0; S_DRQ <= 1'b0; S_LOSTDATA <= 1'b1;
					proc_done <= 1'b1; state <= ST_IDLE;
				end
				else if(!datrd && !dtc_lat && wd_cnt == 0) begin
					// the DMA does not answer: close with LOST DATA instead of
					// hanging with BUSY high
					drq <= 1'b0; S_DRQ <= 1'b0; S_LOSTDATA <= 1'b1;
					proc_done <= 1'b1; state <= ST_IDLE;
				end
				else if(datrd) begin
					drq <= 1'b0; S_DRQ <= 1'b0;
					if(datcount == sectsize) begin
						if(dtc_lat) begin
							S_CRCERR <= sect_crc; S_RECNF <= sect_rnf;
							proc_done <= 1'b1; state <= ST_IDLE;
						end
						else if(CR[4] && raw_mode) begin
							// multi-record RAW: R advances only if the next sector exists in
							// the track; at the end of the track the command closes cleanly
							if(SCR < raw_spt) begin sectinc <= 1'b1; state <= ST_RAWCALC; end
							else begin proc_done <= 1'b1; state <= ST_IDLE; end
						end
						else if(CR[4]) begin
							sectinc  <= 1'b1;
							ia_ld = 1'b1; ia_b = sh_next; ia_o = 32'd0;
							imgrd    <= 1'b1;
							state    <= ST_SEARCHSECT;
						end
						else begin
							// the status byte of the D88 sector goes to the flags when the
							// command ends (Tsugaru fdc.cpp:226-227): 0xB0 = data CRC error,
							// 0xF0 = record not found. Before, it was read and never used, so a
							// protected sector came back as good.
							S_CRCERR <= sect_crc; S_RECNF <= sect_rnf;
							proc_done <= 1'b1; state <= ST_IDLE;
						end
					end
					else begin
						datcount <= datcount + 16'd1;
						ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1;
						imgrd    <= 1'b1;
						state    <= ST_READ;
					end
				end
			end

			//-------------------------- write------------------------------
			ST_WRITE: begin
				if(dtc_lat && !datwr) begin
					// DMA terminal count with the sector still waiting for bytes.
					// Tsugaru: count already exhausted before the sector -> LOST
					// DATA (fdc.cpp:295 and 326-330); sector cut in the middle ->
					// WRITE FAULT (fdc.cpp:317-323). datcount is 1 while the first
					// byte of the sector is awaited. Before, it ended with no error.
					drq <= 1'b0; S_DRQ <= 1'b0;
					if(datcount == 16'h0001) S_LOSTDATA <= 1'b1;
					else                     S_WFAULT   <= 1'b1;
					proc_done <= 1'b1; state <= ST_IDLE;
				end
				else if(datwr) begin
					drq <= 1'b0; S_DRQ <= 1'b0;
					imgwdat <= datwdat; imgwr <= 1'b1;
					state   <= ST_WRITEWAIT;
				end
			end
			ST_WRITEWAIT: if(imgdone) begin
				if(datcount == sectsize) begin
					if(CR[4] && raw_mode) begin
						if(SCR < raw_spt) begin sectinc <= 1'b1; state <= ST_RAWCALC; end
						else begin proc_done <= 1'b1; state <= ST_IDLE; end
					end
					else if(CR[4]) begin
						sectinc <= 1'b1;
						ia_ld = 1'b1; ia_b = sh_next; ia_o = 32'd0;
						imgrd   <= 1'b1;
						state   <= ST_SEARCHSECT;
					end
					else begin imgsync <= 1'b1; state <= ST_SYNC; end
				end
				else begin
					datcount <= datcount + 16'd1;
					ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1;
					drq <= 1'b1; S_DRQ <= 1'b1;
					state <= ST_WRITE;
				end
			end

			//-------------------- READ ADDRESS, with CRC ------------------------
			ST_CRCI0: if(!crcbusy) begin crcwdat <= 8'ha1; crcwr <= 1'b1; state <= ST_CRCI1; end
			ST_CRCI1: if(!crcbusy) begin crcwdat <= 8'ha1; crcwr <= 1'b1; state <= ST_CRCI2; end
			ST_CRCI2: if(!crcbusy) begin crcwdat <= 8'hfe; crcwr <= 1'b1; state <= ST_CRCI3; end
			ST_CRCI3: if(!crcbusy) begin ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd0; imgrd <= ~raw_hdr; state <= ST_READC; end

			ST_READC: if(imgdone || raw_hdr) begin
				DRwdat <= hdrCb; DRwr <= 1'b1; drdat <= hdrCb;
				drq <= 1'b1; crcwdat <= hdrCb; crcwr <= 1'b1; S_DRQ <= 1'b1;
				state <= ST_WRITEC;
			end
			ST_WRITEC: if(datrd) begin drq <= 1'b0; S_DRQ <= 1'b0; state <= ST_CRCC; end
			ST_CRCC:   if(!crcbusy) begin ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd1; imgrd <= ~raw_hdr; state <= ST_READH; end
			ST_READH: if(imgdone || raw_hdr) begin
				DRwdat <= hdrHb; DRwr <= 1'b1; drdat <= hdrHb;
				drq <= 1'b1; crcwdat <= hdrHb; crcwr <= 1'b1; S_DRQ <= 1'b1;
				state <= ST_WRITEH;
			end
			ST_WRITEH: if(datrd) begin drq <= 1'b0; S_DRQ <= 1'b0; state <= ST_CRCH; end
			ST_CRCH:   if(!crcbusy) begin ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd2; imgrd <= ~raw_hdr; state <= ST_READR; end
			ST_READR: if(imgdone || raw_hdr) begin
				DRwdat <= hdrRb; DRwr <= 1'b1; drdat <= hdrRb;
				drq <= 1'b1; crcwdat <= hdrRb; crcwr <= 1'b1; S_DRQ <= 1'b1;
				state <= ST_WRITER;
			end
			ST_WRITER: if(datrd) begin drq <= 1'b0; S_DRQ <= 1'b0; state <= ST_CRCR; end
			ST_CRCR:   if(!crcbusy) begin ia_ld = 1'b1; ia_b = secthead; ia_o = 32'd3; imgrd <= ~raw_hdr; state <= ST_READN; end
			ST_READN: if(imgdone || raw_hdr) begin
				DRwdat <= hdrNb; DRwr <= 1'b1; drdat <= hdrNb;
				drq <= 1'b1; crcwdat <= hdrNb; crcwr <= 1'b1; S_DRQ <= 1'b1;
				state <= ST_WRITEN;
			end
			ST_WRITEN: if(datrd) begin drq <= 1'b0; S_DRQ <= 1'b0; state <= ST_CRCN; end
			ST_CRCN: if(!crcbusy) begin
				DRwdat <= crcdat[15:8]; DRwr <= 1'b1; drdat <= crcdat[15:8];
				drq <= 1'b1; S_DRQ <= 1'b1;
				state <= ST_WRCRCI0;
			end
			ST_WRCRCI0: if(datrd) begin drq <= 1'b0; S_DRQ <= 1'b0; state <= ST_WAITCRCI0; end
			ST_WAITCRCI0: begin
				DRwdat <= crcdat[7:0]; DRwr <= 1'b1; drdat <= crcdat[7:0];
				drq <= 1'b1; S_DRQ <= 1'b1;
				state <= ST_WRCRCI1;
			end
			ST_WRCRCI1: if(datrd) begin
				drq <= 1'b0; S_DRQ <= 1'b0; proc_done <= 1'b1; state <= ST_IDLE;
			end

			ST_SYNC: if(imgdone) begin proc_done <= 1'b1; state <= ST_IDLE; end

			//-------------------- track formatting -------------------------
			ST_DATA0: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				state <= (datwdat == 8'hf5) ? ST_DATA0W : ST_DATA0X;
			end
			ST_DATA0X: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATA0; end
			ST_DATA0W: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATA1; end
			ST_DATA1: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				state <= (datwdat == 8'hf5) ? ST_DATA1W : ST_DATA0X;
			end
			ST_DATA1W: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATA2; end
			ST_DATA2: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				state <= (datwdat == 8'hf5) ? ST_DATA2W : ST_DATA0X;
			end
			ST_DATA2W: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATA3; end
			ST_DATA3: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				state <= (datwdat == 8'hfe) ? ST_DATA3W : ST_DATA0X;
			end
			ST_DATA3W: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATIC; end
			ST_DATIC: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'h00; imgwdat <= datwdat; imgwr <= 1'b1;
				state <= ST_DATICW;
			end
			ST_DATICW: if(imgdone) begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATIH; end
			ST_DATIH: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'h01; imgwdat <= datwdat; imgwr <= 1'b1;
				state <= ST_DATIHW;
			end
			ST_DATIHW: if(imgdone) begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATIR; end
			ST_DATIR: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'h02; imgwdat <= datwdat; imgwr <= 1'b1;
				datn <= datwdat;
				state <= ST_DATIRW;
			end
			ST_DATIRW: if(imgdone) begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATIN; end
			ST_DATIN: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'h03; imgwdat <= datwdat; imgwr <= 1'b1;
				state <= ST_DATINW;
			end
			ST_DATINW: if(imgdone) begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATICRC; end
			ST_DATICRC: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd2;
				state <= ST_DATICRCW;
			end
			ST_DATICRCW: if(imgdone) begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATDI0; end
			ST_DATDI0: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				state <= (datwdat == 8'hf5) ? ST_DATDI0W : ST_DATDI0X;
			end
			ST_DATDI0X: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATDI0; end
			ST_DATDI0W: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATDI1; end
			ST_DATDI1: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				state <= (datwdat == 8'hf5) ? ST_DATDI1W : ST_DATDI0X;
			end
			ST_DATDI1W: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATDI2; end
			ST_DATDI2: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				state <= (datwdat == 8'hf5) ? ST_DATDI2W : ST_DATDI0X;
			end
			ST_DATDI2W: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATDI3; end
			ST_DATDI3: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				if(datwdat == 8'hfb || datwdat == 8'hf8) begin
					ia_ld = 1'b1; ia_b = secthead; ia_o = 32'h07;
					imgwdat <= (datwdat == 8'hfb) ? 8'h00 : 8'h10;
					imgwr   <= 1'b1;
					state   <= ST_DATDI3W;
				end
				else state <= ST_DATDI0X;
			end
			ST_DATDI3W: if(imgdone) begin
				drq <= 1'b1; S_DRQ <= 1'b1;
				ia_ld = 1'b1; ia_b = secthead; ia_o = 32'h10;
				datcount <= 16'h0001;
				state    <= ST_DATDAT;
			end
			ST_DATDAT: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd1;
				imgwdat <= datwdat; imgwr <= 1'b1; state <= ST_DATDATW;
			end
			ST_DATDATW: if(imgdone) begin
				drq <= 1'b1; S_DRQ <= 1'b1; ia_ld = 1'b1; ia_b = imgaddr; ia_o = 32'd1;
				if(datcount == datlen) state <= ST_DATDCRC;
				else begin datcount <= datcount + 16'd1; state <= ST_DATDAT; end
			end
			ST_DATDCRC: if(datwr) begin
				drq <= 1'b0; S_DRQ <= 1'b0; tlencount <= tlencount + 16'd2;
				state <= ST_DATDCRCW;
			end
			ST_DATDCRCW: begin drq <= 1'b1; S_DRQ <= 1'b1; state <= ST_DATA0; end

			default: state <= ST_IDLE;
			endcase
		end
		// the one adder of the image address (was one per base and offset)
		if(ia_ld) imgaddr <= ia_b + ia_o;
		// a new image in a slot is looked at again; after the state machine,
		// so that a mount wins over ST_HDRCHK4 in the same clock
		for(sj=0; sj<drives; sj=sj+1)
			if(mist_mounted[sj]) begin hdrchk[sj] <= 1'b0; padraw[sj] <= 1'b0; end
	end
end

//----------------------------------------------------------------------------
// Transfer of one sector between `mistram` and the HPS.
//
// DEFECT FIXED: in the original this machine waited for `mist_ack` WITHOUT
// ANY LIMIT. If the ack did not come, `imgdone` never came and the command
// hung with BUSY high -- the same defect the CD had and that the command
// machine above already guards against (wd_cnt). Now there is a limit: when
// it expires the transfer is closed and `imgdone` is given anyway, so the
// command machine can go on and close with LOST DATA.
//----------------------------------------------------------------------------
localparam HPS_TMO = sysfreq * 200;	// 200 ms (13333400 cycles at 66667 kHz):
                                     // an order of magnitude above the slowest
                                     // HPS read. 24 bits: 23 held only 8.4 million.
reg [23:0] hps_wd;

always @(posedge clk or negedge rstn) begin
	if(!rstn) begin
		wrote        <= 1'b0;
		curlba       <= 32'hffffffff;
		curunit      <= 0;
		ramstate     <= RS_IDLE;
		rampend      <= RS_IDLE;
		mist_lba     <= 32'd0;
		imgdone      <= 1'b0;
		mist_busyout <= 1'b0;
		mist_rd      <= {drives{1'b0}};
		mist_wr      <= {drives{1'b0}};
		ramwr        <= 1'b0;
		hps_wd       <= 24'd0;
	end
	else begin
		imgdone <= 1'b0;
		ramwr   <= 1'b0;
		if(!indisk[curunit]) curlba <= 32'hffffffff;

		if(ramstate == RS_IDLE || ramstate == RS_DONE) hps_wd <= HPS_TMO[23:0];
		else if(hps_wd != 0)                           hps_wd <= hps_wd - 24'd1;

		case(ramstate)
		RS_IDLE: begin
			if(imgrd) begin
				if(imgaddr[31:9] != curlba[22:0] || curunit != imgunit) begin
					if(wrote) begin
						mist_lba <= curlba;
						ramstate <= RS_WRITECHK;
						rampend  <= RS_READ;
					end
					else begin
						mist_lba <= {9'd0, imgaddr[31:9]};
						curunit  <= imgunit;
						curlba   <= {9'd0, imgaddr[31:9]};
						ramstate <= RS_READCHK;
						rampend  <= RS_READ;
					end
				end
				else ramstate <= RS_DONE;
			end
			else if(imgwr) begin
				if(imgaddr[31:9] != curlba[22:0] || curunit != imgunit) begin
					if(wrote) begin
						mist_lba <= curlba;
						ramstate <= RS_WRITECHK;
						rampend  <= RS_WRITE;
					end
					else begin
						mist_lba <= {9'd0, imgaddr[31:9]};
						curunit  <= imgunit;
						curlba   <= {9'd0, imgaddr[31:9]};
						ramstate <= RS_READCHK;
						rampend  <= RS_WRITE;
					end
				end
				else begin wrote <= 1'b1; ramwr <= 1'b1; ramstate <= RS_DONE; end
			end
			else if(imgsync) begin
				if(wrote) begin
					mist_lba <= curlba;
					ramstate <= RS_WRITECHK;
					rampend  <= RS_DONE;
				end
				else ramstate <= RS_DONE;
			end
		end

		RS_READCHK: if(!mist_busyin) begin
			mist_busyout    <= 1'b1;
			mist_rd[imgunit]<= 1'b1;
			ramstate        <= RS_READ;
		end
		RS_WRITECHK: if(!mist_busyin) begin
			mist_busyout    <= 1'b1;
			mist_wr[curunit]<= 1'b1;
			ramstate        <= RS_WRITE;
		end

		// DEFECT FIXED: when the limit expired the cache stayed marked with
		// the sector ASKED for, which never came. From then on every read of
		// that sector found "cache valid" and delivered the bytes of the
		// previous sector, with no error. Now the limit invalidates the cache,
		// so the next read does it again.
		RS_READ: begin
			if(mist_ack) begin mist_rd[imgunit] <= 1'b0; ramstate <= RS_READ2; end
			else if(hps_wd == 0) begin
				mist_rd[imgunit] <= 1'b0; curlba <= 32'hffffffff;
				rampend <= RS_IDLE; ramstate <= RS_DONE;
			end
		end
		RS_READ2: begin
			if(!mist_ack) begin
				if(rampend == RS_WRITE) begin
					rampend <= RS_IDLE; ramwr <= 1'b1; wrote <= 1'b1; ramstate <= RS_DONE;
				end
				else begin rampend <= RS_IDLE; ramstate <= RS_DONE; end
			end
			else if(hps_wd == 0) begin
				curlba <= 32'hffffffff; rampend <= RS_IDLE; ramstate <= RS_DONE;
			end
		end

		// On a write the limit leaves `wrote` high on purpose: the sector in
		// memory is newer than the image and is retried at the next sector
		// change. What is invalidated is the read cache.
		RS_WRITE: begin
			if(mist_ack) begin mist_wr[curunit] <= 1'b0; ramstate <= RS_WRITE2; end
			else if(hps_wd == 0) begin
				mist_wr[curunit] <= 1'b0; rampend <= RS_IDLE; ramstate <= RS_DONE;
			end
		end
		RS_WRITE2: begin
			if(!mist_ack) begin
				if(rampend == RS_DONE) begin wrote <= 1'b0; ramstate <= RS_DONE; end
				else begin
					mist_lba <= {9'd0, imgaddr[31:9]};
					mist_rd[imgunit] <= 1'b1;
					curunit  <= imgunit;
					curlba   <= {9'd0, imgaddr[31:9]};
					ramstate <= RS_READ;
				end
			end
			else if(hps_wd == 0) begin
				curlba <= 32'hffffffff; rampend <= RS_IDLE; ramstate <= RS_DONE;
			end
		end

		RS_DONE: begin
			mist_busyout <= 1'b0;
			imgdone      <= 1'b1;
			ramstate     <= RS_IDLE;
		end

		default: ramstate <= RS_IDLE;
		endcase
	end
end

//----------------------------------------------------------------------------
// CRC of the sector header (READ ADDRESS)
//----------------------------------------------------------------------------
CRCGENN #(.DATWIDTH(8), .WIDTH(16)) CRCG (
	.POLY(17'b10000100000010001),
	.DATA(crcwdat),
	.DIR(1'b0),
	.WRITE(crcwr),
	.BITIN(1'b0),
	.BITWR(1'b0),
	.CLR(crcclr),
	.CLRDAT(16'hffff),
	.CRC(crcdat),
	.BUSY(crcbusy),
	.DONE(),
	.CRCZERO(),
	.clk(clk),
	.rstn(rstn));

endmodule
