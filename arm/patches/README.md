# MiSTer main patches for FM Towns

The CD-ROM of the FM Towns core needs support on the ARM side, in the MiSTer
main. These patches add it to Main_MiSTer: `.github/workflows/mister-main.yml`
applies them in alphabetical order to the pinned revision
`738cb7acc246c830739d02d862c0cc2a275738bb` (Release 20261010) and builds the binary
`MiSTer_FmTowns`. The source of the main is not in this repository: only the
patches, and the new files they add in `arm/src/`.

## What the patches add

- **0001-fmtowns-cd-sector-blocks.patch**: `is_fmtowns()`, true for a core
  named `FmTownsIIMX` or `rmFmTownsIIMX` (one main for both), and, for the CD slot
  (disk 2), whole 2352-byte sectors on the block interface (`blksz = 2352`),
  as `is_psx()` and `is_cdi()` do. A CD sector is not a power of two, so the
  block sizes of the framework (128 << n) cannot carry it.
- **0002-fmtowns-cue-toc.patch**: `support/fmtowns/` (from
  `arm/src/support/fmtowns/`): mounting a CD image of every supported format
  (CUE, also with FLAC tracks, CHD, ISO, CCD, MDS/MDF, NRG), the table of
  contents sent to the core, the sector reads, and the hooks into `menu.cpp`,
  `support.h` and `user_io.cpp`.

## How the core gets its sectors

Two ways, chosen in the OSD (`CD`):

- **ARM** (default), the way of the MegaCD, NeoGeo CD and PC Engine CD cores.
  The core asks for a sector through a mailbox on the extension bus
  (`UIO_CD_GET` 0x34, `UIO_CD_SET` 0x35, `rtl/towns/CDC/cd_hps_ext.v`): it
  toggles a handshake bit, which is counted, so no request is lost between two
  rounds of the ARM. Every 5 ms, in `user_io_poll()`, `fmtowns_poll()` reads the
  request, asks the core whether its ring of eight sectors has room, and pushes
  up to four sectors with `user_io_file_tx_data` under download index 252.
- **Direct**: the core reads the sectors itself through the block interface of
  hps_io (`rtl/towns/CDC/cd_direct.sv`), one 2352-byte sector per transaction
  (patch 0001).

In both, the main reads the sectors through the same `fmtowns_read_cd()`, so
every image format works in both modes; and the pace of the drive is set by
the controller in the core (`cdif.sv`), as on the real machine: one sector
every ~6 ms. Mounting a CD in ARM mode holds the core in reset, reloads
`boot.rom` and releases it, as the MegaCD core does; in Direct mode the core
is not reset.

## Regenerating the patches

Never by hand: patch 0002 holds the whole of `support/fmtowns/fmtowns.cpp`,
and copying it by hand means wrong `@@` line counts or a forgotten hook. Use

```
python arm/generate_patch.py <Main_MiSTer tree at the pinned revision, with 0001 applied>
```

It takes the new files from `arm/src/` and declares the hooks into the main
once; it stops if a hook is missing or found more than once. The main's
`.gitattributes` asks for LF line ends: in a tree that is not a git checkout
(an archive), convert `user_io.cpp` to LF first, or its hooks are not found.
Then check with

```
git -C <tree> apply --check -v arm/patches/0002-fmtowns-cue-toc.patch
```

## Using the binary

`MiSTer.ini` has a standard way to run another main for one core (its own
example is `[Sonic Mania]` / `main=MiSTer_SonicMania`). For this core:

```ini
[FmTownsIIMX]
main=MiSTer_FmTowns
```

The section is the name of the core (the first entry of its CONF_STR), not the
name of the RBF file. The main also accepts a core named `rmFmTownsIIMX`; that
one needs its own section, `[rmFmTownsIIMX]` with the same `main=` line. The
CMOS is saved to `saves/<name of the core>/CMOS.RAM`.

The standard main is left untouched and the line applies only while this core
is loaded. It is meant to be temporary, until the FM Towns support is accepted
in the official main.
