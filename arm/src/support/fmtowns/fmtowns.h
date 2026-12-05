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

#ifndef FMTOWNS_H
#define FMTOWNS_H

#include <stdint.h>

// CD-ROM support for the FM Towns core.
//
// The core puts the absolute SECTOR NUMBER in sd_lba and expects 2352 bytes
// per transaction; the conversion into a position in the file is done here
// by the ARM, as psx.cpp and cdi.cpp already do. Compared with reading the
// raw image directly, this module adds the TOC: without it the core does not
// know how many tracks there are and the audio tracks do not exist.

// Mounts a CD image on slot s_index. Recognises .cue (one BINARY or one file
// per track, .flac too), .ccd (CloneCD, also the [Entry] alone), .mds
// (Alcohol 120%), .nrg (Nero 5.5+), .chd and the raw images (.img/.bin/.iso).
// A .cue with the .ccd of the same name next to it loads the .ccd. It builds
// the TOC and sends it to the core.
void fmtowns_mount_cd(int s_index, const char *filename);

// Reads cnt sectors of 2352 bytes starting from sector lba.
void fmtowns_read_cd(uint8_t *buffer, int lba, int cnt);

// Size of the CHD hunk in bytes; 0 if the mounted image is not a CHD.
int fmtowns_chd_hunksize();

// 1 if an image is mounted through this module.
int fmtowns_cd_mounted();

// Round of the CD mailbox, to be called from user_io_poll().
void fmtowns_poll(void);

#endif
