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

// CD-ROM support for the FM Towns core.
//
// Structure modelled on support/psx/psx.cpp and support/cdi/cdi.cpp: the
// module opens the image, builds the shared toc_t (cd.h) and serves the reads
// by absolute sector number. The TOC is sent to the core as a download with
// index 251, the same channel the PSX uses for its trackinfo.

#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <ctype.h>

#include "../../file_io.h"
#include "../../user_io.h"
#include "../../spi.h"
#include "../../hardware.h"
#include "../../cd.h"
#include "../chd/mister_chd.h"
// FLAC audio tracks of a multi-file .cue are decoded with dr_flac, which is
// already compiled into the main through libchdr (lib/libchdr/libchdr_flac.c:
// DR_FLAC_IMPLEMENTATION with DR_FLAC_NO_STDIO; include path
// lib/libchdr/include from the Makefile). Only the declarations are taken
// here, with the same DR_FLAC_NO_STDIO so they match the compiled code.
#define DR_FLAC_NO_STDIO
#include <dr_libs/dr_flac.h>
#include "fmtowns.h"

#define FMT_SECTOR   2352
#define FMT_LEADIN   150
#define FMT_TOC_IDX  251
// Index of the download the sectors are PUSHED into the core with. It is the
// way of the MiSTer CD cores: the data is not pulled with sd_lba, it is sent
// on the normal loading channel from the SD -- the one that draws the bar.
#define FMT_CD_IDX   252
// Sub-commands of the mailbox (UIO_CD_GET), as in megacd.cpp.
#define FMT_GET_CMD        0
#define FMT_GET_SEND_DATA  1
// PACE OF THE ROUND.
// The speed of the drive is set by the CONTROLLER inside the core, which keeps
// the times of the reference: readSectorTime 5 ms plus NOTIFICATION_TIME 1 ms,
// that is one sector every ~6 ms. Here the pace only has to keep the ring of
// eight sectors full without ever becoming the bottleneck: 5 ms, the same
// constant as the reference (DEFAULT_READ_SECTOR_TIME).
// With 13 the slowest would become the ARM and the drive would run at half
// the speed the controller already has.
#define FMT_POLL_MS  5
// SECTORS PER ROUND. The core keeps a ring of eight sectors (cdif.sv): at
// most this many are pushed in one round, while it says it has room
// (can_send_data). With one per round, after any pause of the Main loop the
// ring refilled at one sector per 5 ms, barely faster than CD-DA consumes it
// (one every 13.3 ms); now it is full again in one round.
#define FMT_BURST    4
// Tracks of a disc, and files of a multi-file .cue (one per track at most).
#define FMT_MAX_TRACKS 99
// PCM frames (one left + one right 16-bit sample) in a CD-DA sector: 2352 / 4.
#define FMT_FLAC_FRAMES 588
// BAD DUMPS WITH THE MUSIC 2 SECONDS LATE (OSD "CD Audio Fix", status[53]).
// In 11 of the 304 CloneCD sets of the library and in the TOSEC Truxton II
// the bundled .cue writes PREGAP 00:02:00 on the first
// audio track as if the .img did not hold that pregap, and starts every audio
// track 150 sectors before the .ccd INDEX 1 (Truxton II: track 2 INDEX 01 at
// 8850, .ccd INDEX 1 at 9000). The TOC it gives is the disc's, the generated
// pregap makes up the 150, but every audio LBA holds the .img sector 150
// before it: each track starts on the 2 s in front of its music. A CHD made
// from that .cue carries the same shift, and so does the .cue read without its
// .ccd. With the option on, an audio sector is read this many sectors further
// on, through the image's own layout. The TOC is not touched, so the option
// acts from the next sector read, while the game runs.
#define FMT_BADCUE_SHIFT 150

// The TOC sent to the core (start and type of every track, lead-out). The CHD
// loader of the main (mister_load_chd) fills it directly; the other loaders
// fill it from the layout below.
static toc_t    toc;

// IMAGE LAYOUT, AS THE READ PATH SEES IT: one entry per track.
// A track owns one contiguous run of stored sectors: LBA fstart..fstart+count-1
// is at byte foff + (lba - fstart) * stride of the file cd_file[file]. Every
// LBA that no track stores reads as zeros: the PREGAP of a .cue (not in the
// binary), the 150 sectors in front of the first audio track that an .mdf does
// not hold. start is the INDEX 01 LBA reported in the TOC; it is fstart when
// the file begins with the track data, and later when the file also holds the
// pregap (INDEX 00 of a multi-file .cue, the pregap of an .nrg track).
typedef struct
{
	int       file;    // index into cd_file[]
	int       type;    // TT_CDDA / TT_MODE1 / TT_MODE2
	int       start;   // LBA of INDEX 01, what the TOC reports
	int       fstart;  // first LBA stored in the file
	int       count;   // sectors stored from fstart
	__off64_t foff;    // file offset of sector fstart
	int       stride;  // bytes per stored sector: 2048, 2352, or 2448 (2352 + 96 of sub-channel)
	int       user;    // bytes delivered: 2352 raw, or fewer placed at +16 where the MODE1 cut wants them
	drflac   *flac;    // decoder when the file is a .flac; then foff and stride are not used
} fmt_track_t;

// The files of the image. A single .cue BINARY, .img, .mdf or .nrg holds every
// track; a multi-file .cue has one per track. They are an array, not one
// fileTYPE per toc_t track: fileTYPE has a destructor that closes the file, so
// it must never be copied, and the toc_t tracks are plain structs.
static fileTYPE    cd_file[FMT_MAX_TRACKS];
static int         cd_files  = 0;
static fmt_track_t cd_trk[FMT_MAX_TRACKS];
static int         cd_tracks = 0;
// PATH OF THE OPEN FILE, kept by this module.
// cd_img.path cannot be used: FileOpen/FileOpenEx fill only .name and NEVER
// touch .path (checked in file_io.cpp: "->path" does not appear). Passing
// cd_img.path to user_io_file_mount passed an EMPTY string: the mount failed
// silently and the core never got img_mounted -- that is no disk, no reset at
// the mount, no sector requests.
// It is the file of the first track (the binary, the .img, the .mdf), or the
// .nrg/.chd itself: what the block interface slot gets mounted.
static char     cd_path[1024];
static uint8_t *chd_hunkbuf = NULL;
static int      chd_hunknum = -1;
static int      cd_mounted  = 0;
// Last value of the request counter read from the core. It is here and not in
// the function because at the mount it must be cleared: otherwise after a
// change of disk the first value read might match the old one by chance and
// the first request would be ignored until the core repeated it.
static uint8_t  last_req    = 0;
// STATE OF THE DRIVE. It lives in the ARM, as cdd_t in megacdd.cpp: the ARM
// keeps the sector number and advances it (megacdd.cpp:433 "this->lba++").
// The core never asks for a sector: it sends a COMMAND and then receives.
static int      drv_lba     = 0;   // sector whose turn it is
static int      drv_play    = 0;   // 1 = running

// TOC block to the core. Fixed format, 404 bytes: the core does no parsing,
// it reads by index. The MSFs are in BCD and include the 150 lead-in
// sectors, that is they are already in the form the CDC gives the host.
typedef struct
{
	uint8_t first;                 // first track (binary)
	uint8_t last;                  // last track (binary)
	uint8_t lead_m, lead_s, lead_f;// lead-out, BCD
	uint8_t valid;                 // 1 = valid table
	uint8_t count;                 // number of tracks in BINARY (first/last are BCD)
	uint8_t reserved;
	struct
	{
		uint8_t ctrl;              // 0x40 = data, 0x00 = audio
		uint8_t m, s, f;           // track start, BCD
	} track[99];
} fmt_toc_blob_t;

//---------------------------------------------------------------------------
// utilities
//---------------------------------------------------------------------------
static inline int msf_to_lba(int m, int s, int f)
{
	return (m * 60 + s) * 75 + f;
}

static void lba_to_bcd_msf(int lba, uint8_t *m, uint8_t *s, uint8_t *f)
{
	if (lba < 0) lba = 0;
	int mm = (lba / 75) / 60;
	int ss = (lba / 75) % 60;
	int ff = lba % 75;
	if (mm > 99) mm = 99;
	*m = BCD(mm);
	*s = BCD(ss);
	*f = BCD(ff);
}

// Reads one line from a buffer in memory, without touching the filesystem.
static int next_line(char *out, int sz, char **in)
{
	char *p = *in;
	if (!*p) return 0;

	int n = 0;
	while (*p && *p != '\n' && *p != '\r')
	{
		if (n < sz - 1) out[n++] = *p;
		p++;
	}
	out[n] = 0;
	while (*p == '\n' || *p == '\r') p++;
	*in = p;
	return 1;
}

static char *skip_spaces(char *p)
{
	while (*p == ' ' || *p == '\t') p++;
	return p;
}

// Little-endian and big-endian fields of the binary descriptors (.mds, .nrg).
static inline uint32_t rd16le(const uint8_t *p) { return p[0] | (p[1] << 8); }
static inline uint32_t rd32le(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline uint32_t rd16be(const uint8_t *p) { return (p[0] << 8) | p[1]; }
static inline uint32_t rd32be(const uint8_t *p) { return ((uint32_t)p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3]; }
static inline uint64_t rd64be(const uint8_t *p) { return ((uint64_t)rd32be(p) << 32) | rd32be(p + 4); }

// Directory of a path, with its trailing separator ("" when there is none).
static void path_dir(const char *path, char *dir, int sz)
{
	snprintf(dir, sz, "%s", path);
	char *slash = dir + strlen(dir);
	while (slash > dir && slash[-1] != '/' && slash[-1] != '\\') slash--;
	*slash = 0;
}

// Path without its extension (the base name the sibling files share).
static void path_noext(const char *path, char *out, int sz)
{
	snprintf(out, sz, "%s", path);
	char *dot   = strrchr(out, '.');
	char *slash = strrchr(out, '/');
	char *bslash = strrchr(out, '\\');
	if (bslash && (!slash || bslash > slash)) slash = bslash;
	if (dot && (!slash || dot > slash)) *dot = 0;
}

// Opens a file in the next slot of cd_file[]; returns its index, or -1.
static int open_file(const char *path)
{
	if (cd_files >= FMT_MAX_TRACKS) return -1;
	if (!FileOpen(&cd_file[cd_files], path)) return -1;
	return cd_files++;
}

// Opens the first of base+exts[i] that exists; the path found goes in found[].
// Tsugaru looks up the binary of a .cue/.ccd/.mds the same way (discimg.cpp
// 402-422, 765-780, 992-1006).
static int open_alternatives(const char *base, const char *const *exts, int n, char *found, int fsz)
{
	for (int i = 0; i < n; i++)
	{
		snprintf(found, fsz, "%s%s", base, exts[i]);
		int f = open_file(found);
		if (f >= 0) return f;
	}
	found[0] = 0;
	return -1;
}

// 1 when the file can be opened: the same test FileOpen makes on a mount, so a
// sibling found here is a sibling the loader can read.
static int file_openable(const char *path)
{
	fileTYPE f;
	if (!FileOpen(&f, path, 1)) return 0;
	FileClose(&f);
	return 1;
}

// Sibling of filename with another extension (same directory, same base
// name), tried as given and upper-case: filesystems of the MiSTer may be case
// sensitive. Returns 1 and the path in out[] when it exists.
static int sibling_exists(const char *filename, const char *ext, char *out, int sz)
{
	char base[1024];
	path_noext(filename, base, sizeof(base));
	snprintf(out, sz, "%s%s", base, ext);
	if (file_openable(out)) return 1;
	char up[16];
	snprintf(up, sizeof(up), "%s", ext);
	for (char *p = up; *p; p++) *p = toupper((unsigned char)*p);
	snprintf(out, sz, "%s%s", base, up);
	if (file_openable(out)) return 1;
	out[0] = 0;
	return 0;
}

// Fills the toc_t for send_toc() from the layout: start and type of every
// track, lead-out. end is the start of the next track, exclusive, as
// mister_load_chd fills it and as toc_t::GetTrackByLBA reads it ("end <=
// lba" moves to the next track).
static void set_toc(int leadout)
{
	toc.last = cd_tracks;
	toc.end  = leadout;
	for (int i = 0; i < cd_tracks; i++)
	{
		cd_track_t *t = &toc.tracks[i];
		t->start       = cd_trk[i].start;
		t->end         = (i + 1 < cd_tracks) ? cd_trk[i + 1].start : leadout;
		t->type        = (enum TrackType)cd_trk[i].type;
		t->sector_size = cd_trk[i].user;
		t->indexes[1]  = i ? 0 : FMT_LEADIN;
		t->index_num   = 2;
	}
	toc.sectorSize = cd_trk[0].user;
}

// Stored bytes per sector -> bytes delivered to the core. A stored sector of
// 2352 or 2448 bytes (raw + sub-channel) is raw: the first 2352 are delivered.
// A shorter one (2048 of a MODE1 .iso, 2336 of MODE2) holds the user data only,
// delivered at +16 where the MODE1 cut of the core looks for them.
static int user_bytes(int stride)
{
	return (stride >= FMT_SECTOR) ? FMT_SECTOR : stride;
}

//---------------------------------------------------------------------------
// unloading
//---------------------------------------------------------------------------
static void unload(void)
{
	for (int i = 0; i < cd_tracks; i++)
	{
		if (cd_trk[i].flac) drflac_close(cd_trk[i].flac);
	}
	for (int i = 0; i < cd_files; i++)
	{
		if (cd_file[i].opened()) FileClose(&cd_file[i]);
	}
	memset(cd_trk, 0, sizeof(cd_trk));
	cd_tracks = 0;
	cd_files  = 0;
	if (toc.chd_f)
	{
		chd_close(toc.chd_f);
		toc.chd_f = NULL;
	}
	if (chd_hunkbuf)
	{
		free(chd_hunkbuf);
		chd_hunkbuf = NULL;
	}
	chd_hunknum = -1;
	memset(&toc, 0, sizeof(toc));
	cd_path[0] = 0;
	cd_mounted = 0;
	last_req   = 0;
	drv_lba    = 0;
	drv_play   = 0;
}

//---------------------------------------------------------------------------
// raw image: .img / .bin / .iso
//
// One data track. The sector is 2352 if the size of the file is a multiple of
// 2352, otherwise 2048 (.iso). For the .iso the core will not receive sync and
// header: they are the bytes the MODE1 cut drops anyway, so the useful
// content is the same, but the offset inside the sector changes and must be
// told -- see sector_size in the TOC.
//---------------------------------------------------------------------------
static int load_raw(const char *filename)
{
	int f = open_file(filename);
	if (f < 0) return 0;
	snprintf(cd_path, sizeof(cd_path), "%s", filename);

	int ss = (cd_file[f].size % FMT_SECTOR) ? 2048 : FMT_SECTOR;

	fmt_track_t *t = &cd_trk[0];
	t->file   = f;
	t->type   = TT_MODE1;
	t->start  = 0;
	t->fstart = 0;
	t->count  = (int)(cd_file[f].size / ss);
	t->foff   = 0;
	t->stride = ss;
	t->user   = ss;
	cd_tracks = 1;
	set_toc(t->count);

	printf("FMTOWNS: raw image, %d sectors of %d bytes\n", toc.end, ss);
	return 1;
}

//---------------------------------------------------------------------------
// .cue
//
// The normal case of the FM Towns dumps is ONE BINARY file holding all the
// tracks (data + audio) at 2352 bytes, and INDEX relative to the file start.
// The layout follows Tsugaru (discimg.cpp OpenCUE 201-356, OpenCUEPostProcess
// 357-509): the single-binary interpretations of PREGAP in the order Tsugaru
// tries them (466-468), and the multi-file layout (371-390, 431-451) extended
// to FLAC audio tracks and to a 2048-byte data track.
//---------------------------------------------------------------------------
typedef struct
{
	char name[256];
	int  flac;        // 1 = .flac audio, decoded with dr_flac
} cue_file_t;

typedef struct
{
	int file;         // index into the FILE list
	int type;         // TT_*
	int ss;           // bytes per sector in the file
	int idx1;         // INDEX 01, frames
	int pregap;       // PREGAP, frames
} cue_trk_t;

// Interpretation 1, Tsugaru TryAnalyzeTracksWithProbablyCorrectInterpretation
// (574-643): PREGAP sectors are not in the binary; the INDEX 01 of the cue are
// positions in the file, and every track start is displaced by the PREGAPs
// accumulated up to it. The last track takes what is left of the file, which
// must be a whole number of its sectors. Returns the lead-out, 0 on failure.
static int cue_interp_1(const cue_trk_t *ct, int n, __off64_t size)
{
	int       tpg = 0;
	__off64_t ptr = 0;
	for (int i = 0; i < n; i++)
	{
		cd_trk[i].foff = ptr;
		if (i + 1 < n)
		{
			cd_trk[i].count = ct[i + 1].idx1 - ct[i].idx1;
			if (cd_trk[i].count < 0) return 0;
			ptr += (__off64_t)cd_trk[i].count * ct[i].ss;
		}
		tpg += ct[i].pregap;
		cd_trk[i].start  = ct[i].idx1 + tpg;
		cd_trk[i].fstart = cd_trk[i].start;
	}
	__off64_t last = size - ptr;
	if (last <= 0 || (last % ct[n - 1].ss)) return 0;
	cd_trk[n - 1].count = (int)(last / ct[n - 1].ss);
	return cd_trk[n - 1].start + cd_trk[n - 1].count;
}

// Interpretation 2, Tsugaru TryAnalyzeTracksWithAbsurdCUEInterpretation
// (645-684): the PREGAP sectors are in the binary in front of each track, with
// the sector length of the PREVIOUS track; a track ends where the next PREGAP
// begins. The data of INDEX 01 sits after the gap bytes. The lead-out is the
// one Tsugaru computes (679-681).
static int cue_interp_2(const cue_trk_t *ct, int n, __off64_t size)
{
	__off64_t loc  = 0;   // Tsugaru locationInFile: the gap of the track, then its data
	__off64_t prev = 0;   // bytes of the previous track in the file, gap included
	for (int i = 0; i < n; i++)
	{
		__off64_t gap = i ? (__off64_t)ct[i].pregap * ct[i - 1].ss : 0;
		if (i) loc += prev;
		cd_trk[i].foff   = loc + gap;
		cd_trk[i].start  = ct[i].idx1;
		cd_trk[i].fstart = ct[i].idx1;
		__off64_t data = 0;
		if (i + 1 < n)
		{
			int end = ct[i + 1].idx1 - ct[i + 1].pregap;
			if (end < ct[i].idx1) return 0;
			cd_trk[i].count = end - ct[i].idx1;
			data = (__off64_t)cd_trk[i].count * ct[i].ss;
		}
		prev = data + gap;
	}
	__off64_t last = size - loc;
	if (last <= 0 || (last % ct[n - 1].ss)) return 0;
	__off64_t rest = size - cd_trk[n - 1].foff;
	cd_trk[n - 1].count = (rest > 0) ? (int)(rest / ct[n - 1].ss) : 0;
	return cd_trk[n - 1].start + (int)(last / ct[n - 1].ss);
}

// Interpretation 3, Tsugaru TryAnalyzeTracksWithMoreReasonableCUEInterpretation
// (685-712): the PREGAP sectors are in the binary at 2352 bytes each, and the
// position of a track in the file is (INDEX 01 - PREGAP) * 2352.
static int cue_interp_3(const cue_trk_t *ct, int n, __off64_t size)
{
	__off64_t loc = 0;
	for (int i = 0; i < n; i++)
	{
		loc = (__off64_t)(ct[i].idx1 - ct[i].pregap) * FMT_SECTOR;
		cd_trk[i].foff   = loc + (__off64_t)ct[i].pregap * FMT_SECTOR;
		cd_trk[i].start  = ct[i].idx1;
		cd_trk[i].fstart = ct[i].idx1;
		if (i + 1 < n)
		{
			int end = ct[i + 1].idx1 - ct[i + 1].pregap;
			if (end < ct[i].idx1) return 0;
			cd_trk[i].count = end - ct[i].idx1;
		}
	}
	__off64_t last = size - loc;
	if (last <= 0 || (last % ct[n - 1].ss)) return 0;
	__off64_t rest = size - cd_trk[n - 1].foff;
	cd_trk[n - 1].count = (rest > 0) ? (int)(rest / ct[n - 1].ss) : 0;
	return cd_trk[n - 1].start + (int)(last / ct[n - 1].ss);
}

// What this module did before the interpretations above: INDEX 01 is the
// position in the file, PREGAP is ignored, the lead-out is the size of the
// file in 2352-byte sectors. Used only when the three interpretations fail,
// so that no image which loaded before stops loading.
static int cue_interp_plain(const cue_trk_t *ct, int n, __off64_t size)
{
	for (int i = 0; i < n; i++)
	{
		cd_trk[i].foff   = (__off64_t)ct[i].idx1 * ct[i].ss;
		cd_trk[i].start  = ct[i].idx1;
		cd_trk[i].fstart = ct[i].idx1;
		if (i + 1 < n)
		{
			cd_trk[i].count = ct[i + 1].idx1 - ct[i].idx1;
			if (cd_trk[i].count < 0) cd_trk[i].count = 0;
		}
		else
		{
			__off64_t rest = size - cd_trk[i].foff;
			cd_trk[i].count = (rest > 0) ? (int)(rest / ct[i].ss) : 0;
		}
	}
	return (int)(size / FMT_SECTOR);
}

// FLAC decoder over a fileTYPE: dr_flac reads and seeks through these.
static size_t flac_read_cb(void *ud, void *out, size_t n)
{
	int r = FileReadAdv((fileTYPE *)ud, out, (int)n);
	return (r > 0) ? (size_t)r : 0;
}

static drflac_bool32 flac_seek_cb(void *ud, int offset, drflac_seek_origin origin)
{
	return FileSeek((fileTYPE *)ud, offset, (origin == drflac_seek_origin_start) ? SEEK_SET : SEEK_CUR)
	       ? DRFLAC_TRUE : DRFLAC_FALSE;
}

// Opens the FLAC of a track: CD-DA only (44100 Hz, stereo, 16 bit). Returns
// the number of sectors it holds (a last partial one is padded with zeros).
static int open_flac(fmt_track_t *t, const char *path)
{
	t->flac = drflac_open(flac_read_cb, flac_seek_cb, &cd_file[t->file], NULL);
	if (!t->flac)
	{
		printf("FMTOWNS: not a FLAC stream: %s\n", path);
		return 0;
	}
	if (t->flac->sampleRate != 44100 || t->flac->channels != 2 || t->flac->bitsPerSample != 16)
	{
		printf("FMTOWNS: FLAC is not CD-DA (%u Hz, %u ch, %u bit): %s\n",
		       (unsigned)t->flac->sampleRate, (unsigned)t->flac->channels,
		       (unsigned)t->flac->bitsPerSample, path);
		drflac_close(t->flac);
		t->flac = NULL;
		return 0;
	}
	return (int)((t->flac->totalPCMFrameCount + FMT_FLAC_FRAMES - 1) / FMT_FLAC_FRAMES);
}

static int load_cue(const char *filename)
{
	static char       buf[64 * 1024];
	static char       path[1024];
	static char       dir[1024];
	static char       line[512];
	static cue_file_t cf[FMT_MAX_TRACKS];
	static cue_trk_t  ct[FMT_MAX_TRACKS];

	memset(buf, 0, sizeof(buf));
	if (!FileLoad(filename, buf, sizeof(buf) - 1))
	{
		printf("FMTOWNS: cue not readable: %s\n", filename);
		return 0;
	}

	// directory of the cue, to resolve the name of the BINARY
	path_dir(filename, dir, sizeof(dir));

	int nf = 0, n = 0;
	char *p = buf;
	if (!memcmp(p, "\xEF\xBB\xBF", 3)) p += 3;   // UTF-8 BOM
	while (next_line(line, sizeof(line), &p))
	{
		char *l = skip_spaces(line);

		if (!strncasecmp(l, "FILE", 4) && (l[4] == ' ' || l[4] == '\t'))
		{
			// FILE "nome" BINARY  -- or unquoted: FILE nome BINARY
			char *q = strchr(l, '"');
			char *e = NULL;
			if (q)
			{
				q++;
				e = strchr(q, '"');
			}
			else
			{
				q = skip_spaces(l + 4);
				e = strrchr(q, ' ');
			}
			if (!e || nf >= FMT_MAX_TRACKS) continue;
			*e = 0;
			snprintf(cf[nf].name, sizeof(cf[nf].name), "%s", q);
			const char *ext = strrchr(q, '.');
			cf[nf].flac = (ext && !strcasecmp(ext, ".flac")) ? 1 : 0;
			nf++;
		}
		else if (!strncasecmp(l, "TRACK", 5))
		{
			int tn = 0;
			char mode[32] = {};
			if (sscanf(l, "TRACK %d %31s", &tn, mode) != 2) continue;
			if (!nf || n >= FMT_MAX_TRACKS) continue;
			cue_trk_t *t = &ct[n++];
			memset(t, 0, sizeof(*t));
			t->file = nf - 1;
			t->ss   = FMT_SECTOR;
			if (!strncasecmp(mode, "AUDIO", 5))       t->type = TT_CDDA;
			else if (!strncasecmp(mode, "MODE2", 5))  t->type = TT_MODE2;
			else                                      t->type = TT_MODE1;
			const char *slash = strchr(mode, '/');
			if (slash) t->ss = atoi(slash + 1);
			if (t->ss != 2048 && t->ss != 2336 && t->ss != FMT_SECTOR) t->ss = FMT_SECTOR;
		}
		else if (!strncasecmp(l, "INDEX", 5))
		{
			int idx, mm, ss, ff;
			if (sscanf(l, "INDEX %d %d:%d:%d", &idx, &mm, &ss, &ff) != 4) continue;
			if (!n) continue;
			if (idx == 1) ct[n - 1].idx1 = msf_to_lba(mm, ss, ff);
		}
		else if (!strncasecmp(l, "PREGAP", 6))
		{
			int mm, ss, ff;
			if (sscanf(l, "PREGAP %d:%d:%d", &mm, &ss, &ff) != 3) continue;
			if (!n) continue;
			ct[n - 1].pregap = msf_to_lba(mm, ss, ff);
		}
	}

	if (!n)
	{
		printf("FMTOWNS: cue without usable tracks\n");
		return 0;
	}

	int leadout = 0;

	if (nf == 1)
	{
		// one binary: by name, else by the base name of the cue (Tsugaru 402-422)
		snprintf(path, sizeof(path), "%s%s", dir, cf[0].name);
		int f = open_file(path);
		if (f < 0)
		{
			static const char *const exts[] = { ".BIN", ".IMG", ".bin", ".img", ".Bin", ".Img" };
			char base[1024];
			path_noext(filename, base, sizeof(base));
			f = open_alternatives(base, exts, 6, path, sizeof(path));
		}
		if (f < 0)
		{
			printf("FMTOWNS: BINARY of the cue not openable: %s%s\n", dir, cf[0].name);
			return 0;
		}
		snprintf(cd_path, sizeof(cd_path), "%s", path);
		__off64_t size = cd_file[f].size;
		printf("FMTOWNS: cue -> %s (%llu bytes)\n", path, (unsigned long long)size);

		for (int i = 0; i < n; i++)
		{
			cd_trk[i].file   = f;
			cd_trk[i].type   = ct[i].type;
			cd_trk[i].stride = ct[i].ss;
			cd_trk[i].user   = user_bytes(ct[i].ss);
		}
		if (n == 1)
		{
			// Tsugaru 453-463, minus the error on a size that is not a whole
			// number of sectors: the trailing bytes are ignored.
			cd_trk[0].foff   = 0;
			cd_trk[0].start  = 0;
			cd_trk[0].fstart = 0;
			cd_trk[0].count  = (int)(size / ct[0].ss);
			leadout = cd_trk[0].count;
		}
		else
		{
			leadout = cue_interp_1(ct, n, size);
			if (!leadout) leadout = cue_interp_2(ct, n, size);
			if (!leadout) leadout = cue_interp_3(ct, n, size);
			if (!leadout)
			{
				printf("FMTOWNS: cue: binary size not consistent with the tracks, INDEX 01 taken as file positions\n");
				leadout = cue_interp_plain(ct, n, size);
			}
		}
	}
	else
	{
		// Multi-file: one file per track, as Tsugaru requires (373-376). The
		// disc is the files one after the other (437-450): a file begins at the
		// LBA after the previous one plus the PREGAP of its track, which is not
		// stored; INDEX 01 is relative to the file (INDEX 00 00:00:00 / INDEX 01
		// 00:02:00 of the redump sets: the gap is in the file).
		if (nf != n)
		{
			printf("FMTOWNS: cue with %d files and %d tracks: one file per track is required\n", nf, n);
			return 0;
		}
		int cursor = 0;
		for (int i = 0; i < n; i++)
		{
			fmt_track_t *t = &cd_trk[i];
			snprintf(path, sizeof(path), "%s%s", dir, cf[i].name);
			t->file = open_file(path);
			if (t->file < 0)
			{
				printf("FMTOWNS: file of track %d not openable: %s\n", i + 1, path);
				return 0;
			}
			if (!i) snprintf(cd_path, sizeof(cd_path), "%s", path);
			t->type   = ct[i].type;
			t->stride = ct[i].ss;
			t->user   = user_bytes(ct[i].ss);
			if (cf[i].flac)
			{
				if (t->type != TT_CDDA)
				{
					printf("FMTOWNS: FLAC on a data track: %s\n", path);
					return 0;
				}
				t->count = open_flac(t, path);
				if (!t->count) return 0;
			}
			else
			{
				t->count = (int)(cd_file[t->file].size / ct[i].ss);
			}
			t->foff   = 0;
			t->fstart = cursor + ct[i].pregap;
			t->start  = t->fstart + ct[i].idx1;
			cursor    = t->fstart + t->count;
		}
		leadout = cursor;
	}

	cd_tracks = n;
	set_toc(leadout);

	printf("FMTOWNS: cue with %d tracks, lead-out at LBA %d\n", n, toc.end);
	return 1;
}

//---------------------------------------------------------------------------
// .ccd (CloneCD)
//
// Tsugaru OpenCCD (discimg.cpp 984-1165): the .img next to the .ccd holds
// every sector at LBA * 2352, pregaps included, and the lead-out is its size
// in sectors; each [TRACK n] section gives MODE (0 audio, 1 MODE1, 2 MODE2)
// and INDEX 1, the LBA of the track. Some .ccd ("Trurip" sets) have no [TRACK]
// section at all: only the [Entry n] records of the TOC, where Point 0x01..0x63
// is a track with PLBA its start and Control bit 0x04 marks a data track,
// Point 0xA2 the lead-out. Both are read; the [TRACK] sections win when
// present, as in Tsugaru.
//---------------------------------------------------------------------------
typedef struct { int mode, idx1; }        ccd_track_t;   // a [TRACK n] section
typedef struct { int point, ctrl, plba; } ccd_entry_t;   // an [Entry n] record

static int load_ccd(const char *filename)
{
	static char        buf[64 * 1024];
	static char        path[1024];
	static char        line[256];
	static ccd_track_t tk[FMT_MAX_TRACKS];
	static ccd_entry_t en[FMT_MAX_TRACKS];

	memset(buf, 0, sizeof(buf));
	if (!FileLoad(filename, buf, sizeof(buf) - 1))
	{
		printf("FMTOWNS: ccd not readable: %s\n", filename);
		return 0;
	}

	// the image: base name .img, else .bin (Tsugaru 992-996), either case
	static const char *const exts[] = { ".img", ".bin", ".IMG", ".BIN", ".Img", ".Bin" };
	char base[1024];
	path_noext(filename, base, sizeof(base));
	int f = open_alternatives(base, exts, 6, path, sizeof(path));
	if (f < 0)
	{
		printf("FMTOWNS: image of the ccd not found: %s.img\n", base);
		return 0;
	}
	snprintf(cd_path, sizeof(cd_path), "%s", path);
	int img_sectors = (int)(cd_file[f].size / FMT_SECTOR);

	int   nt = 0, ne = 0;
	int   state = 0;             // 0 elsewhere, 1 in [TRACK n], 2 in [Entry n]
	int   point = -1, ctrl = 0, plba = 0, a2 = -1;
	char *p = buf;
	for (;;)
	{
		int more = next_line(line, sizeof(line), &p);
		char *l = skip_spaces(line);
		if (!more || *l == '[')
		{
			// close a pending [Entry]
			if (state == 2)
			{
				if (point >= 1 && point <= 99 && ne < FMT_MAX_TRACKS)
				{
					en[ne].point = point;
					en[ne].ctrl  = ctrl;
					en[ne].plba  = plba;
					ne++;
				}
				else if (point == 0xA2) a2 = plba;
			}
			if (!more) break;
			for (char *c = l; *c; c++) *c = toupper((unsigned char)*c);
			state = 0;
			if (strstr(l, "TRACK") && nt < FMT_MAX_TRACKS)
			{
				tk[nt].mode = 0;
				tk[nt].idx1 = 0;
				nt++;
				state = 1;
			}
			else if (strstr(l, "ENTRY"))
			{
				point = -1;
				ctrl  = 0;
				plba  = 0;
				state = 2;
			}
			continue;
		}
		for (char *c = l; *c; c++) *c = toupper((unsigned char)*c);
		if (state == 1)
		{
			int a, b;
			if (sscanf(l, "MODE=%d", &a) == 1) tk[nt - 1].mode = a;
			else if (sscanf(l, "INDEX %d=%d", &a, &b) == 2 && a == 1) tk[nt - 1].idx1 = b;
		}
		else if (state == 2)
		{
			if (!strncmp(l, "POINT=", 6))        point = (int)strtol(l + 6, NULL, 0);
			else if (!strncmp(l, "CONTROL=", 8)) ctrl  = (int)strtol(l + 8, NULL, 0);
			else if (!strncmp(l, "PLBA=", 5))    plba  = atoi(l + 5);
		}
	}

	int n = 0;
	if (nt)
	{
		for (n = 0; n < nt; n++)
		{
			cd_trk[n].type  = (tk[n].mode == 0) ? TT_CDDA : (tk[n].mode == 2) ? TT_MODE2 : TT_MODE1;
			cd_trk[n].start = tk[n].idx1;
		}
	}
	else
	{
		// entries in Point order (they are written in order; made sure of)
		for (int i = 1; i < ne; i++)
		{
			for (int j = i; j > 0 && en[j].point < en[j - 1].point; j--)
			{
				ccd_entry_t t = en[j];
				en[j] = en[j - 1];
				en[j - 1] = t;
			}
		}
		for (n = 0; n < ne; n++)
		{
			cd_trk[n].type  = (en[n].ctrl & 0x04) ? TT_MODE1 : TT_CDDA;
			cd_trk[n].start = en[n].plba;
		}
	}
	if (!n)
	{
		printf("FMTOWNS: ccd without tracks\n");
		return 0;
	}

	for (int i = 0; i < n; i++)
	{
		cd_trk[i].file   = f;
		cd_trk[i].fstart = cd_trk[i].start;
		cd_trk[i].foff   = (__off64_t)cd_trk[i].start * FMT_SECTOR;
		cd_trk[i].stride = FMT_SECTOR;
		cd_trk[i].user   = FMT_SECTOR;
		int next = (i + 1 < n) ? cd_trk[i + 1].start : img_sectors;
		cd_trk[i].count  = (next > cd_trk[i].start) ? next - cd_trk[i].start : 0;
	}
	cd_tracks = n;
	set_toc(img_sectors);

	printf("FMTOWNS: ccd (%s) with %d tracks, lead-out at LBA %d%s\n",
	       nt ? "[TRACK]" : "[Entry]", n, toc.end,
	       (a2 >= 0 && a2 != img_sectors) ? " (differs from the A2 entry)" : "");
	return 1;
}

//---------------------------------------------------------------------------
// .mds / .mdf (Alcohol 120%)
//
// Tsugaru OpenMDS (discimg.cpp 757-980), format from psx-spx: header of 0x58
// bytes (media type at 0x12, sessions at 0x14, session block offset at 0x50);
// session block (data blocks count at 0x0A, their offset at 0x14); one 0x50
// data block per TOC entry: track mode at 0 (0xA9 audio, 0xAA MODE1), Point at
// 4 (>= 0xA0 lead-in info, skipped), bytes per stored sector at 0x10, start
// LBA at 0x24, offset in the .mdf at 0x28, filename block offset at 0x34 (one
// data file: the same for every track). The last track takes what is left of
// the .mdf. Verified on the user's images: sectors of 2448 bytes (2352 + 96 of
// sub-channel, read the first 2352), and the 150-sector pregap of the first
// audio track is NOT in the .mdf: track 2 begins right after the last sector
// of track 1 while its LBA is 150 later. Those LBAs read as silence, which the
// layout gives for free: a track stores (next offset - its offset) / stride
// sectors, and whatever is between that and the next start is not stored.
// The data file comes from the filename block ("*.mdf" = base name of the
// .mds, or a name: the Windows 95 driver disc is an .ISO described by an .mds),
// else the base name .mdf as Tsugaru tries (765-780).
//---------------------------------------------------------------------------
static int load_mds(const char *filename)
{
	static uint8_t buf[64 * 1024];
	static char    path[1024];

	memset(buf, 0, sizeof(buf));
	int len = FileLoad(filename, buf, sizeof(buf));
	if (len < 0x58 || memcmp(buf, "MEDIA DESCRIPTOR", 16))
	{
		printf("FMTOWNS: not an MDS descriptor: %s\n", filename);
		return 0;
	}
	if (len > (int)sizeof(buf)) len = sizeof(buf);

	int      media = rd16le(buf + 0x12);
	int      nsess = rd16le(buf + 0x14);
	uint32_t soff  = rd32le(buf + 0x50);
	// CD-ROM/CD-R/CD-RW as Tsugaru accepts (802-805); DVD-ROM/DVD-R too, the
	// type Alcohol writes for a plain 2048-byte image (the Windows 95 driver
	// disc: media type 0x10, one 2048-byte track, file "*.ISO").
	if (!(media <= 2 || (media >= 0x10 && media <= 0x12)))
	{
		printf("FMTOWNS: MDS media type %d unsupported\n", media);
		return 0;
	}
	if (nsess != 1)
	{
		printf("FMTOWNS: MDS with %d sessions unsupported\n", nsess);
		return 0;
	}
	if (soff + 0x18 > (uint32_t)len)
	{
		printf("FMTOWNS: MDS session block out of file\n");
		return 0;
	}
	const uint8_t *ses = buf + soff;
	int      ndb = ses[0x0A];
	uint32_t dbo = rd32le(ses + 0x14);

	int      n   = 0;
	uint32_t fno = 0;
	for (int i = 0; i < ndb; i++)
	{
		const uint8_t *d = buf + dbo + i * 0x50;
		if (dbo + (i + 1) * 0x50 > (uint32_t)len)
		{
			printf("FMTOWNS: MDS data block out of file\n");
			return 0;
		}
		if (d[4] >= 0xA0) continue;   // lead-in info (Tsugaru 893-896)
		if (n >= FMT_MAX_TRACKS) break;

		int      mode   = d[0];
		int      secsz  = rd16le(d + 0x10);
		int      start  = (int)rd32le(d + 0x24);
		uint64_t mdfoff = rd32le(d + 0x28) | ((uint64_t)rd32le(d + 0x2C) << 32);
		uint32_t fn     = rd32le(d + 0x34);

		if (!n) fno = fn;
		else if (fn != fno)
		{
			printf("FMTOWNS: MDS with more than one data file unsupported\n");
			return 0;
		}

		fmt_track_t *t = &cd_trk[n];
		if (mode == 0xA9)      t->type = TT_CDDA;
		else if (mode == 0xAA) t->type = TT_MODE1;
		else if (secsz == 2048) t->type = TT_MODE1;   // DVD-type data track of a 2048-byte image
		else
		{
			printf("FMTOWNS: MDS track mode %02X unsupported\n", mode);
			return 0;
		}
		if (secsz != 2048 && secsz != FMT_SECTOR && secsz != 2448)
		{
			printf("FMTOWNS: MDS sector size %d unsupported\n", secsz);
			return 0;
		}
		t->start  = start;
		t->fstart = start;
		t->foff   = (__off64_t)mdfoff;
		t->stride = secsz;
		t->user   = user_bytes(secsz);
		n++;
	}
	if (!n)
	{
		printf("FMTOWNS: MDS without tracks\n");
		return 0;
	}

	// the data file
	int f = -1;
	if (fno && fno + 5 <= (uint32_t)len)
	{
		uint32_t so   = rd32le(buf + fno);
		int      wide = buf[fno + 4];
		char     name[256];
		int      k = 0;
		for (uint32_t q = so; q + (wide ? 1 : 0) < (uint32_t)len && k < (int)sizeof(name) - 1; q += wide ? 2 : 1)
		{
			if (!buf[q]) break;
			name[k++] = (char)buf[q];
		}
		name[k] = 0;
		if (k)
		{
			char base[1024];
			if (name[0] == '*') path_noext(filename, base, sizeof(base));
			else                path_dir(filename, base, sizeof(base));
			snprintf(path, sizeof(path), "%s%s", base, name + (name[0] == '*' ? 1 : 0));
			f = open_file(path);
		}
	}
	if (f < 0)
	{
		static const char *const exts[] = { ".mdf", ".MDF", ".Mdf" };
		char base[1024];
		path_noext(filename, base, sizeof(base));
		f = open_alternatives(base, exts, 3, path, sizeof(path));
	}
	if (f < 0)
	{
		printf("FMTOWNS: data file of the MDS not found\n");
		return 0;
	}
	snprintf(cd_path, sizeof(cd_path), "%s", path);
	__off64_t size = cd_file[f].size;

	for (int i = 0; i < n; i++)
	{
		fmt_track_t *t = &cd_trk[i];
		t->file = f;
		__off64_t next = (i + 1 < n) ? cd_trk[i + 1].foff : size;
		if (next < t->foff)
		{
			printf("FMTOWNS: MDF shorter than the MDS describes\n");
			return 0;
		}
		t->count = (int)((next - t->foff) / t->stride);
	}
	cd_tracks = n;
	set_toc(cd_trk[n - 1].start + cd_trk[n - 1].count);

	printf("FMTOWNS: mds -> %s, %d tracks, %d bytes/sector, lead-out at LBA %d\n",
	       path, n, cd_trk[0].stride, toc.end);
	return 1;
}

//---------------------------------------------------------------------------
// .nrg (Nero)
//
// MAME parse_nero (src/lib/util/cdrom.cpp): the last 12 bytes of the file are
// "NER5" and the big-endian offset of the chunk chain; each chunk is a 4-char
// type and a big-endian size; "DAOX" holds the TOC: after 20 bytes (size
// again, UPC) the first and last track, then 42 bytes per track: ISRC (12),
// bytes per sector (2), mode (2), 2 spare, and three 64-bit file offsets --
// index 0, index 1 and the end of the track. The offsets are positions in the
// file (each track begins where the previous one ends, the last ends where
// the chunk chain begins), so a track's sectors are read from them directly;
// the LBAs follow from the sector counts, the pregap of the first track being
// the lead-in (LBA -150..-1). Modes as MAME names them: 0x0000 MODE1 of 2048
// bytes, 0x0500 MODE1 raw, 0x0600 MODE2 raw, 0x0700 audio, 0x0F00 MODE1 raw
// with sub-channel, 0x1000 audio with sub-channel; the stride is the bytes
// per sector of the track, the sub-channel being after the 2352 of the sector.
//---------------------------------------------------------------------------
static int load_nrg(const char *filename)
{
	static uint8_t daox[22 + 42 * FMT_MAX_TRACKS];
	uint8_t hdr[12];

	int f = open_file(filename);
	if (f < 0) return 0;
	snprintf(cd_path, sizeof(cd_path), "%s", filename);
	fileTYPE *fp = &cd_file[f];

	if (fp->size < 12 || !FileSeek(fp, fp->size - 12, SEEK_SET) || FileReadAdv(fp, hdr, 12) != 12 || memcmp(hdr, "NER5", 4))
	{
		printf("FMTOWNS: not a Nero 5.5 or later image: %s\n", filename);
		return 0;
	}
	__off64_t chain = (__off64_t)rd64be(hdr + 4);

	int ntrk = 0;
	for (;;)
	{
		if (chain < 0 || chain + 8 > fp->size || !FileSeek(fp, chain, SEEK_SET) || FileReadAdv(fp, hdr, 8) != 8)
		{
			printf("FMTOWNS: NRG chunk chain broken\n");
			return 0;
		}
		uint32_t csize = rd32be(hdr + 4);
		if (!memcmp(hdr, "DAOX", 4))
		{
			uint32_t take = (csize < sizeof(daox)) ? csize : sizeof(daox);
			if (take < 22 || FileReadAdv(fp, daox, take) != (int)take)
			{
				printf("FMTOWNS: NRG DAOX chunk unreadable\n");
				return 0;
			}
			int first = daox[20], last = daox[21];
			ntrk = last - first + 1;
			if (ntrk < 1 || ntrk > FMT_MAX_TRACKS || 22 + 42 * ntrk > (int)take)
			{
				printf("FMTOWNS: NRG DAOX with %d tracks\n", ntrk);
				return 0;
			}
		}
		if (!memcmp(hdr, "END!", 4)) break;
		chain += csize + 8;
	}
	if (!ntrk)
	{
		printf("FMTOWNS: NRG without a DAOX chunk\n");
		return 0;
	}

	int cursor = 0;
	for (int i = 0; i < ntrk; i++)
	{
		const uint8_t *d = daox + 22 + 42 * i;
		int      secsz = rd16be(d + 12);
		int      mode  = rd16be(d + 14);
		uint64_t i0 = rd64be(d + 18), i1 = rd64be(d + 26), te = rd64be(d + 34);
		fmt_track_t *t = &cd_trk[i];

		switch (mode)
		{
		case 0x0000: t->type = TT_MODE1; break;   // 2048 byte data
		case 0x0500:                              // raw data
		case 0x0F00: t->type = TT_MODE1; break;   // raw data with sub-channel
		case 0x0600: t->type = TT_MODE2; break;   // 2352 byte mode 2 raw
		case 0x0700:                              // 2352 byte audio
		case 0x1000: t->type = TT_CDDA;  break;   // audio with sub-channel
		default:
			printf("FMTOWNS: NRG track mode %04X unsupported\n", mode);
			return 0;
		}
		if ((secsz != 2048 && secsz != FMT_SECTOR && secsz != 2448) || i1 < i0 || te < i1)
		{
			printf("FMTOWNS: NRG track %d: sector size %d, offsets %llu %llu %llu\n",
			       i + 1, secsz, (unsigned long long)i0, (unsigned long long)i1, (unsigned long long)te);
			return 0;
		}
		int pregap = (int)((i1 - i0) / secsz);
		t->file   = f;
		t->stride = secsz;
		t->user   = user_bytes(secsz);
		t->foff   = (__off64_t)i0;
		t->count  = (int)((te - i0) / secsz);
		if (!i) cursor = -pregap;        // the pregap of track 1 is the lead-in
		t->fstart = cursor;
		t->start  = cursor + pregap;
		cursor   += t->count;
	}
	cd_tracks = ntrk;
	set_toc(cursor);

	printf("FMTOWNS: nrg with %d tracks, lead-out at LBA %d\n", ntrk, toc.end);
	return 1;
}

//---------------------------------------------------------------------------
// .chd -- the TOC comes from the generic module of the main
//---------------------------------------------------------------------------
static int load_chd(const char *filename)
{
	chd_error err = mister_load_chd(filename, &toc);
	if (err != CHDERR_NONE)
	{
		printf("FMTOWNS: CHD not loadable, error %d\n", (int)err);
		return 0;
	}
	chd_hunkbuf = (uint8_t *)malloc(toc.chd_hunksize);
	chd_hunknum = -1;
	printf("FMTOWNS: chd with %d tracks, hunk %d bytes\n", toc.last, toc.chd_hunksize);
	return chd_hunkbuf ? 1 : 0;
}

//---------------------------------------------------------------------------
// sending of the TOC to the core
//---------------------------------------------------------------------------
static void send_toc(void)
{
	fmt_toc_blob_t *blob = (fmt_toc_blob_t *)calloc(1, sizeof(fmt_toc_blob_t));
	if (!blob) return;

	// first/last track in BCD, like the MSFs: the core passes them to the host
	// as they are, and the A0/A1 field of the TOC is BCD.
	int last = (toc.last > 99) ? 99 : toc.last;
	blob->valid = 1;
	blob->first = BCD(1);
	blob->last  = (uint8_t)BCD(last);
	blob->count = (uint8_t)last;   // the core counts in binary, not in BCD

	// lead-out: end of the last track, plus the lead-in
	lba_to_bcd_msf(toc.end + FMT_LEADIN, &blob->lead_m, &blob->lead_s, &blob->lead_f);

	for (int i = 0; i < last; i++)
	{
		blob->track[i].ctrl = (toc.tracks[i].type == TT_CDDA) ? 0x00 : 0x40;
		lba_to_bcd_msf(toc.tracks[i].start + FMT_LEADIN,
		               &blob->track[i].m, &blob->track[i].s, &blob->track[i].f);
	}

	printf("FMTOWNS: TOC -> core: tracks %d..%d, lead-out %02X:%02X:%02X\n",
	       blob->first, blob->last, blob->lead_m, blob->lead_s, blob->lead_f);

	user_io_set_index(FMT_TOC_IDX);
	user_io_set_download(1);
	user_io_file_tx_data((uint8_t *)blob, sizeof(fmt_toc_blob_t));
	user_io_set_download(0);

	free(blob);
}

// CD TRACE. Every request that arrives from the core and every sector pushed
// to it are written to a file, so the list can be compared with the list of the
// reference. It costs one line per sector and touches nothing else. It is on
// only when /media/fat/fmtowns_cdtrace exists.
static FILE *cdlog = NULL;
static int   cdlog_state = 0;   // 0 = not decided, 1 = on, 2 = off

static void cdtrace(const char *fmt, ...)
{
	if (2 == cdlog_state) return;
	if (0 == cdlog_state)
	{
		cdlog_state = 2;
		FILE *f = fopen("/media/fat/fmtowns_cdtrace", "r");
		if (!f) return;
		fclose(f);
		cdlog = fopen("/media/fat/fmtowns_cd.log", "w");
		if (!cdlog) return;
		cdlog_state = 1;
	}
	fprintf(cdlog, "%lu ", (unsigned long)GetTimer(0));
	va_list ap;
	va_start(ap, fmt);
	vfprintf(cdlog, fmt, ap);
	va_end(ap);
	fflush(cdlog);
}

//---------------------------------------------------------------------------
// public interface
//---------------------------------------------------------------------------
void fmtowns_mount_cd(int s_index, const char *filename)
{
	unload();

	if (!filename || !*filename)
	{
		// eject: an empty TOC is sent so that the core knows there is no disk
		fmt_toc_blob_t empty = {};
		user_io_set_index(FMT_TOC_IDX);
		user_io_set_download(1);
		user_io_file_tx_data((uint8_t *)&empty, sizeof(empty));
		user_io_set_download(0);
		user_io_file_mount("", s_index);
		return;
	}

	const char *ext = strrchr(filename, '.');
	if (!ext) ext = "";
	int  ok = 0;
	char sib[1024];

	// DISPATCH BY EXTENSION, with the siblings Tsugaru looks for (discimg.cpp
	// Open 141-199: .bin -> .cue, .mdf -> .mds) plus the one this library
	// needs: a .cue whose CloneCD .ccd lies next to it loads the .ccd. In 11 of
	// the 304 CloneCD sets the bundled .cue has PREGAP lines that place every
	// audio track 150 sectors before where the .img holds it (Super Street
	// Fighter II: cue INDEX 01 of track 2 = 7414, .ccd INDEX 1 = 7564, music
	// in the .img at 7564): the .ccd is the layout of the .img, the .cue a
	// transcription that is wrong for them.
	if (!strcasecmp(ext, ".chd"))      ok = load_chd(filename);
	else if (!strcasecmp(ext, ".cue")) ok = sibling_exists(filename, ".ccd", sib, sizeof(sib)) ? load_ccd(sib) : load_cue(filename);
	else if (!strcasecmp(ext, ".ccd")) ok = load_ccd(filename);
	else if (!strcasecmp(ext, ".mds")) ok = load_mds(filename);
	else if (!strcasecmp(ext, ".mdf")) ok = sibling_exists(filename, ".mds", sib, sizeof(sib)) ? load_mds(sib) : load_raw(filename);
	else if (!strcasecmp(ext, ".nrg")) ok = load_nrg(filename);
	else if (!strcasecmp(ext, ".img")) ok = sibling_exists(filename, ".ccd", sib, sizeof(sib)) ? load_ccd(sib) :
	                                        sibling_exists(filename, ".cue", sib, sizeof(sib)) ? load_cue(sib) : load_raw(filename);
	else if (!strcasecmp(ext, ".bin")) ok = sibling_exists(filename, ".cue", sib, sizeof(sib)) ? load_cue(sib) : load_raw(filename);
	else                               ok = load_raw(filename);

	if (!ok)
	{
		unload();
		return;
	}

	cd_mounted = 1;

	// MOUNT SEQUENCE, copied from neogeo_romset_tx (neogeo_loader.cpp:1158,
	// 1240-1247, 1270-1275). PC Engine CD (pcecd.cpp:222) and MegaCD
	// (megacd.cpp:147) do it the same way:
	//
	//   user_io_status_set("[0]", 1);                 // HOLDS the core in reset
	//   neogeo_tx(home, "top-sp1.bin", ... 0x80000);  // BIOS, with the bar
	//   user_io_file_mount(...);
	//   user_io_status_set("[0]", 0);                 // RELEASES the reset
	//
	// The BIOS is LOADED AGAIN at every mount of the CD, with the core held for
	// the whole time, and the reset is released AFTER. It is that transfer that
	// draws the loading bar: ProgressMessage is inside user_io_file_tx, not
	// inside user_io_file_mount.
	//
	// Here the reset bit is "[2]" ("R2,Reset;" in the CONF_STR of FmTowns.sv).
	//
	// The order is the same as the reference, reset HELD for the whole time.
	// It can be, because the ROM loader of the core does not hang on that reset
	// (TOWNSMiSTer.sv, ldr_rstn_raw = deprstn), so the BIOS goes into the SDRAM
	// while the CPU is held -- which is the condition the other cores have by
	// construction.
	// OSD "CD: Direct" (status[13], "OD,CD,ARM,Direct" in FmTowns.sv): the
	// core reads the sectors itself through the block interface, and mounting
	// the CD neither resets the core nor reloads the BIOS, as it was before
	// the ARM channel.
	if (user_io_status_get("[13]"))
	{
		send_toc();
		if (toc.chd_f) user_io_file_mount(filename, s_index);
		else           user_io_file_mount(cd_path, s_index);
		return;
	}

	user_io_status_set("[2]", 1);

	char rompath[1024];
	snprintf(rompath, sizeof(rompath), "%s/boot.rom", HomeDir());
	user_io_file_tx(rompath);

	send_toc();

	if (toc.chd_f) user_io_file_mount(filename, s_index);
	else           user_io_file_mount(cd_path, s_index);

	user_io_status_set("[2]", 0);
}

// The track that stores lba: the last one whose stored run begins at or before
// it (-1 before the first). The caller checks the run's length: the LBAs
// between a run and the next start are not stored and read as zeros.
static int track_for_lba(int lba)
{
	int t = -1;
	for (int i = 0; i < cd_tracks && cd_trk[i].fstart <= lba; i++) t = i;
	return t;
}

// One CD-DA sector out of a FLAC track: PCM frames rel*588 .. rel*588+587.
// The decoder is only moved when it is not already there, so a sequential
// read never seeks; a jump seeks once.
static void read_flac_sector(fmt_track_t *tr, int rel, uint8_t *dst)
{
	drflac_uint64 frame = (drflac_uint64)rel * FMT_FLAC_FRAMES;
	if (tr->flac->currentPCMFrame != frame && !drflac_seek_to_pcm_frame(tr->flac, frame)) return;
	drflac_read_pcm_frames_s16(tr->flac, FMT_FLAC_FRAMES, (drflac_int16 *)dst);
}

void fmtowns_read_cd(uint8_t *buffer, int lba, int cnt)
{
	cdtrace("RD %d %d\n", lba, cnt);
	int audio_shift = user_io_status_get("[53]") ? FMT_BADCUE_SHIFT : 0;
	for (int i = 0; i < cnt; i++)
	{
		uint8_t *dst = buffer + i * FMT_SECTOR;
		int      sec = lba + i;

		memset(dst, 0, FMT_SECTOR);

		if (sec < 0 || sec >= toc.end) continue;

		// CD Audio Fix (FMT_BADCUE_SHIFT): an audio sector of the TOC is taken
		// 150 sectors further on. It may lie in the stored run of the next track
		// (and, in a CHD, past this track's padding): the lookups below find it
		// from the shifted LBA. Past the lead-out of the bad dump, which is 150
		// after the disc's, it is silence.
		if (audio_shift)
		{
			int at = toc.GetTrackByLBA(sec);
			if (at < toc.last && toc.tracks[at].type == TT_CDDA)
			{
				sec += audio_shift;
				if (sec >= toc.end) continue;
			}
		}

		// As the PC Engine CD of the main (pcecdd.cpp:914-920 data, 939-947
		// audio): the CHD frame of a sector is its LBA plus the offset of its
		// track (tracks are padded to 4 frames and may hold their pregap);
		// a cooked MODE1 track keeps only the 2048 user bytes, at the start
		// of the frame, put here where the MODE1 cut looks for them as for an
		// .iso; CD-DA samples are stored big-endian and are swapped back to
		// the little-endian of a raw .bin (without it, white noise).
		if (toc.chd_f)
		{
			int t = toc.GetTrackByLBA(sec);
			if (t >= toc.last) continue;
			int chd_lba = sec + toc.tracks[t].offset;
			if (toc.tracks[t].sector_size == 2048)
				mister_chd_read_sector(toc.chd_f, chd_lba, 16, 0, 2048,
				                       dst, chd_hunkbuf, &chd_hunknum);
			else
				mister_chd_read_sector(toc.chd_f, chd_lba, 0, 0, FMT_SECTOR,
				                       dst, chd_hunkbuf, &chd_hunknum);
			if (toc.tracks[t].type == TT_CDDA)
			{
				for (int k = 0; k < FMT_SECTOR; k += 2)
				{
					uint8_t b  = dst[k];
					dst[k]     = dst[k + 1];
					dst[k + 1] = b;
				}
			}
			continue;
		}

		int t = track_for_lba(sec);
		if (t < 0) continue;
		fmt_track_t *tr  = &cd_trk[t];
		int          rel = sec - tr->fstart;
		if (rel >= tr->count) continue;   // not stored: a pregap, silence

		if (tr->flac)
		{
			read_flac_sector(tr, rel, dst);
			continue;
		}

		fileTYPE *f = &cd_file[tr->file];
		if (!f->opened()) continue;

		__off64_t pos = tr->foff + (__off64_t)rel * tr->stride;

		if (FileSeek(f, pos, SEEK_SET))
		{
			if (tr->user == FMT_SECTOR)
			{
				FileReadAdv(f, dst, FMT_SECTOR);
			}
			else
			{
				// .iso: the file holds only the 2048 useful bytes. The raw sector
				// is rebuilt putting them where the MODE1 cut looks for them.
				FileReadAdv(f, dst + 16, tr->user);
			}
		}
	}
}

int fmtowns_chd_hunksize()
{
	return toc.chd_f ? toc.chd_hunksize : 0;
}

int fmtowns_cd_mounted()
{
	return cd_mounted;
}

//---------------------------------------------------------------------------
// Round of the drive, called by user_io_poll().
//
// It is cdd_t::Update() of megacdd.cpp, adapted: the drive is HERE, not in the
// core. The core sends a COMMAND once (the start sector) and then asks for
// nothing more; the ARM reads one sector per round, pushes it and advances by
// itself (megacdd.cpp:433 "this->lba++"). CanSendData is ONLY flow control:
// if the core has no room the round is skipped and retried later
// (megacdd.cpp:405-409 "Not ready yet to receive sector").
//
// The BARE SECTOR is sent, 2352 bytes and no more, as cdd_t::SectorSend
// (megacdd.cpp:1026-1046): no headers, no extra bytes.
//---------------------------------------------------------------------------
static int can_send_data(void)
{
	spi_uio_cmd_cont(UIO_CD_GET);
	spi_w(FMT_GET_SEND_DATA | (1 << 2));
	uint16_t data = spi_w(0);
	DisableIO();
	return (data == 1);
}

//---------------------------------------------------------------------------
// Save CMOS. The CMOS of the machine is read back from the core and written
// to saves/<core>/CMOS.RAM, <core> being the name of the core loaded
// (FmTownsIIMX or rmFmTownsIIMX, the two names is_fmtowns() accepts), built as
// support/marty/marty.cpp builds its cmos.sav path ("%s/%s", SAVE_DIR,
// CoreName2). Same mechanism as the C64 cartridge save
// (support/c64/c64.cpp, c64_save_cart, and user_io.cpp: "if (is_c64() ||
// is_c128()) { save_req = spi_uio_cmd(UIO_CHK_UPLOAD); ... }"): the core raises
// ioctl_upload_req, UIO_CHK_UPLOAD reports it, and the bytes come with
// user_io_set_upload + user_io_file_rx_data.
// The file is the CMOS in I/O order: byte k is the cell at I/O 0x3000 + 2*k.
//---------------------------------------------------------------------------
#define FMT_CMOS_SIZE 2048

static void save_cmos(void)
{
	static uint8_t cmos[FMT_CMOS_SIZE];

	user_io_set_index(1);
	user_io_set_upload(1);
	user_io_file_rx_data(cmos, FMT_CMOS_SIZE);
	user_io_set_upload(0);

	char path[1024];
	sprintf(path, "%s/%s", SAVE_DIR, CoreName2);
	FileCreatePath(path);
	sprintf(path, "%s/%s/CMOS.RAM", SAVE_DIR, CoreName2);
	if (FileSave(path, cmos, FMT_CMOS_SIZE))
		printf("FM Towns: CMOS saved to %s\n", path);
	else
		printf("FM Towns: CMOS save failed\n");
}

void fmtowns_poll(void)
{
	static uint32_t poll_timer = 0;
	static uint8_t  buf[FMT_SECTOR];

	// CMOS SNAPSHOT. Every half second the cells that the BIOS writes at each
	// protected-mode copy (SS/SP/SI in 0x319C-0x31A6, the resume flag 0x31B0
	// and the boot reason 0x31B8) are read and written to the trace, so the
	// copies can be counted from outside without touching the core.
	static uint32_t cmos_timer = 0;
	if (1 == cdlog_state && (!cmos_timer || CheckTimer(cmos_timer)))
	{
		cmos_timer = GetTimer(20);
		static uint8_t cm[FMT_CMOS_SIZE];
		user_io_set_index(1);
		user_io_set_upload(1);
		user_io_file_rx_data(cm, FMT_CMOS_SIZE);
		user_io_set_upload(0);
		// cell at I/O 0x3000+2k lives at offset k
		static uint8_t prev[8];
		uint8_t now[8] = {
			cm[(0x319E - 0x3000)/2], cm[(0x319C - 0x3000)/2],
			cm[(0x31A2 - 0x3000)/2], cm[(0x31A0 - 0x3000)/2],
			cm[(0x31A6 - 0x3000)/2], cm[(0x31A4 - 0x3000)/2],
			cm[(0x31B0 - 0x3000)/2], cm[(0x31B8 - 0x3000)/2] };
		if (memcmp(prev, now, 8))
		{
			memcpy(prev, now, 8);
			cdtrace("CMOS %02X%02X %02X%02X %02X%02X %02X %02X\n",
				now[0], now[1], now[2], now[3], now[4], now[5], now[6], now[7]);
		}
	}

	// Save request from the core (OSD "Save CMOS"), checked before the CD:
	// it must work with no disc mounted too.
	uint16_t save_req = spi_uio_cmd(UIO_CHK_UPLOAD);
	if (save_req & 0xFF) save_cmos();

	if (!cd_mounted) return;
	if (poll_timer && !CheckTimer(poll_timer)) return;
	poll_timer = GetTimer(FMT_POLL_MS);

	// 1. IS THERE A NEW COMMAND?
	// It is read BEFORE running on: so a command just arrived repositions the
	// drive in the same round, and no sector of the previous read is pushed
	// into the new one.
	uint8_t req = (uint8_t)spi_uio_cmd_cont(UIO_CD_GET);
	if (req != last_req)
	{
		last_req = req;

		spi_w(FMT_GET_CMD);
		uint16_t d0 = spi_w(0);
		uint16_t d1 = spi_w(0);
		uint16_t d2 = spi_w(0);
		DisableIO();
		(void)d2;

		drv_lba  = (int)(((uint32_t)d1 << 16) | d0);
		drv_play = 1;
		cdtrace("REQ %d\n", drv_lba);
	}
	else
	{
		DisableIO();
	}

	// 2. SI SCORRE.
	if (!drv_play) return;

	if (drv_lba < 0 || drv_lba >= toc.end)
	{
		drv_play = 0;
		return;
	}

	// Has the core room? If not the round is skipped: NEITHER the sector NOR
	// the step is lost, it is retried at the next round.
	// Up to FMT_BURST sectors in this round, as long as the core has room. A
	// new request of the core (a read, a play, the wrap of a repeating CD-DA
	// range) drops its readiness until it is read at the top of the next
	// round, so the burst never runs past it.
	for (int n = 0; n < FMT_BURST; n++)
	{
		if (drv_lba < 0 || drv_lba >= toc.end)
		{
			drv_play = 0;
			return;
		}

		if (!can_send_data()) return;

		fmtowns_read_cd(buf, drv_lba, 1);

		user_io_set_index(FMT_CD_IDX);
		user_io_set_download(1);
		user_io_file_tx_data(buf, FMT_SECTOR);
		user_io_set_download(0);

		cdtrace("SEC %d\n", drv_lba);
		drv_lba++;
	}
}
