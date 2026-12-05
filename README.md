# rm-FMTownsIIMX_MiSTer

FPGA core for the **Fujitsu FM Towns II MX** targeting the
[MiSTer FPGA](https://github.com/MiSTer-devel) platform (Terasic DE10-Nano).

The FM Towns is Fujitsu's 32-bit Japanese home computer, with a CD-ROM drive
built in. As on the real machine, the software comes on CD, floppy or hard
disk, and the machine keeps its settings in a CMOS memory.

### An MX, not complete yet

The core runs as an FM Towns II MX:

- **System ROM**: the one of the FM Towns II MX.
- **CPU**: a 486 at 66 MHz, the speed of the MX, with 33, 25, 20 and 16 MHz
  in the OSD.

What the MX has and this core does not have yet:

- **the FPU** (math coprocessor): software that requires one does not run;
- **the high-resolution video mode** of the MX.

---

# The `rm` version

**`rm` cores are my own builds, published outside the MiSTer-devel tree.**
Besides the core itself, this one carries a change to the `sys/` framework
that the official tree does not host:

### CRT Adjust that leaves HDMI alone

**CRT Adjust** (H-Size, H-Position, V-Shift) aligns and sizes the picture on a
15 kHz tube from the OSD. It sits **sys-side**, in the analog chain after the
scanline stage. The scaler takes the video **before** that point, so **HDMI is
not touched while you adjust the CRT**. It works on the 15 kHz picture.

---

## Status

**Current version: 1.0** (December 2026).

**Roadmap**
- the FPU;
- the high-resolution video mode;
- the 32 MB and 64 MB SDRAM boards: test the core on one chip.

## Features

**Machine**

- **FM Towns II MX**: the system ROM of the MX and a **486-class CPU** (z486)
  at 66 MHz, the speed of the MX. 33, 25, 20 and 16 MHz can be chosen from the
  OSD while the machine runs, for the games made for the slower FM Towns
  models.
- **Clean-room CPU microcode**,
  [rm486ucode](https://github.com/rmonic79/rm486ucode), written for this core
  and built into it: no microcode file on the SD card.
- **FAST Mode**: the machine's own fast setting, kept in its CMOS and on by
  default. Some games need it: with it off, Truxton II slows down when the
  screen is full of sprites.
- **RAM** from 4 to 28 MB: some games want less memory than the default
  28 MB (see *Compatibility notes*).
- **Memory test**, Quick or Full: Quick starts the machine at once, Full
  writes and checks all the RAM as the real machine does at power-on.
- **CMOS**: a default one is built into the core, so the SD card needs none.
  `Load CMOS` and `Save CMOS` read and write .RAM or .DAT images, such as the
  ones an emulator saves.

**CD and disks**

- **CD-ROM with CD audio** from CUE (also with FLAC audio tracks), **CHD**,
  ISO, CCD, MDS and NRG images, the formats game collections come in, read by
  the MiSTer main in `releases/`.
- **CD transport**, `ARM` or `Direct`. With `ARM` (the default) the MiSTer
  main reads the image, and mounting a CD restarts the machine, which boots
  from it: the quickest way to start a game. With `Direct` the core reads the
  sectors itself and mounting does not restart the machine, to change disc in
  the middle of a game.
- **CD Audio Fix**: for the dumps made from a wrong `.cue`, whose music starts
  2 seconds late. Leave it Off on correct images.
- Two **floppy drives**: D77, D88 and HDM images, and raw **BIN** images with
  `Floppy BIN` set to Show, for the games and boot disks that come as raw
  `.bin` floppy images. It is hidden by default because `.bin` files are also
  CD tracks.
- **SCSI hard disk**: HDD, H0, H1 and VHD images, for the software installed
  on a hard disk.

**Video and sound**

- The FM Towns graphics and sprite engine, the sprites drawn with the timing
  of the real machine.
- **15 kHz (Marty)**: the 15 kHz picture of the FM Towns Marty, for a CRT
  television. Leave it Off on HDMI and on 31 kHz monitors.
- **Deinterlacing**, Weave or Bob, for the interlaced modes: Weave keeps all
  the detail of a still picture, Bob avoids the combing on moving ones.
- **CRT Adjust sys-side**: H-Size, H-Position and V-Shift on the analog
  output, to fit the picture on a CRT, with HDMI left alone (see above).
- Scaling and vertical crop for HDMI.
- **Sound**: FM (YM2612), PCM (RF5C68) and CD audio.

**Input**

- **Joypads**: 2 buttons, 6 buttons or Capcom CPSF. Choose the pad the game
  expects: Super Street Fighter II, for example, knows all three and wants the
  one set in its key setup.
- **Mouse** on pad port 1 or 2, where the FM Towns mouse plugs in, or **FMR**,
  the mouse of the FM-R series through the keyboard interface, for software
  written for the FM-R.
- **Pad Mouse**: pad 1 becomes the mouse (the D-pad moves the pointer, A is
  the left button, B the right one), for the programs that need a pointer when
  no mouse is at hand, such as a launcher where a game starts with a double
  click on its icon.
- PS/2 keyboard.

**Setup**

- **Setup script**: builds `boot.rom` from your ROM files, in the folder the
  MiSTer uses, and adds the MiSTer main to `MiSTer.ini`.

## Screenshots

| | |
|---|---|
| ![Boot screen](docs/fm_towns_boot.png) | ![Indiana Jones and the Fate of Atlantis](docs/indiana_jones_fate_of_atlantis.png) |
| Boot screen of the system ROM | Indiana Jones and the Fate of Atlantis |
| ![Super Street Fighter II](docs/super_street_fighter_ii.png) | ![Splatterhouse](docs/splatterhouse.png) |
| Super Street Fighter II | Splatterhouse |
| ![Raiden Densetsu](docs/raiden_densetsu.png) | ![Truxton II](docs/truxton_ii.png) |
| Raiden Densetsu | Truxton II |

## Hardware emulated

| Component | Spec |
|---|---|
| CPU | z486, 486-class without FPU, at 66, 33, 25, 20 or 16 MHz |
| Main RAM | 4 to 28 MB |
| Storage | two floppy drives, CD-ROM with CD audio, SCSI hard disk |
| Sound | FM (YM2612), PCM (RF5C68), CD audio |
| Input | PS/2 keyboard, mouse, joypads (2 buttons, 6 buttons, Capcom CPSF) |

## Hardware requirements

- Terasic DE10-Nano
- SDRAM module of **128 MB**: the main RAM of the machine lives there. The
  core spreads its memory over the two chips of the 128 MB board; the 32 MB
  and 64 MB boards (one chip) are not supported yet
- Works on HDMI displays and on CRTs through the analog video output

## Installation

### Files

| File | Goes in | Where it comes from |
|---|---|---|
| `rmFmTownsIIMX_YYYYMMDD.rbf` | `/media/fat/_Computer/` | [releases/](releases/) |
| `MiSTer_FmTowns` | `/media/fat/` | [releases/](releases/) |
| `boot.rom` (FM Towns system ROM) | `/media/fat/games/FmTownsIIMX/` | made from your own ROM files |

The core is called `FmTownsIIMX` on the MiSTer: its files go in
`/media/fat/games/FmTownsIIMX/`, and its CMOS and saves in
`/media/fat/saves/FmTownsIIMX/`.

### MiSTer main

Copy `MiSTer_FmTowns` to `/media/fat/` and add these two lines at the end of
`/media/fat/MiSTer.ini` (the script of the next section adds them for you when
they are missing):

```ini
[FmTownsIIMX]
main=MiSTer_FmTowns
```

The section is the name of the core, `FmTownsIIMX`, not the name of the RBF
file. The same `MiSTer_FmTowns` also serves a core named `rmFmTownsIIMX`; that
one needs its own `[rmFmTownsIIMX]` section with the same line.

`MiSTer_FmTowns` is the MiSTer main with the FM Towns CD support: it reads the
CD images and gives the core their sectors and table of contents. The MiSTer
runs it in place of the standard main while the FM Towns core is loaded;
without it the CD-ROM does not work.

### boot.rom

At start the core loads `boot.rom` from its folder, `/media/fat/games/FmTownsIIMX/`
or a folder of the same name on a USB drive (see below). It does not ship with
the core: you provide the ROM files, and a script checks them and builds it.

**Files you provide**

| File | Size |
|---|---|
| `FMT_DOS.ROM` | 524,288 bytes |
| `FMT_DIC.ROM` | 524,288 bytes |
| `FMT_FNT.ROM` | 262,144 bytes |
| `FMT_F20.ROM` | 524,288 bytes |
| `FMT_SYS.ROM` | 262,144 bytes |

**Installing them**

1. put your files in the folder of the core: `/media/fat/games/FmTownsIIMX/`,
   or the `FmTownsIIMX` folder on your USB drive if you keep one there;
2. copy `Scripts/fmtowns_boot_rom.sh` to `/media/fat/Scripts/`;
3. run it once from the Scripts menu.

The script uses the folder the MiSTer uses and tells which one it is. It
checks every file, builds `boot.rom` (a `boot.rom` already there is kept as
`boot.rom.bak`) and prints the MD5 of what it installed; upper or lower case
names both work. It also adds the `[FmTownsIIMX]` section of the MiSTer main to
`MiSTer.ini` when the section is missing and `MiSTer_FmTowns` is installed: the
previous `MiSTer.ini` is kept as `MiSTer.ini.bak_fmtowns_<date>`, and a section
already there is left as it is.

`boot.rom` is the five files joined in the order of the table, 2 MB
(2,097,152 bytes) in all. Without the script, on a PC, in the folder with the
five files:

```
Windows:        copy /b FMT_DOS.ROM+FMT_DIC.ROM+FMT_FNT.ROM+FMT_F20.ROM+FMT_SYS.ROM boot.rom
Linux / macOS:  cat FMT_DOS.ROM FMT_DIC.ROM FMT_FNT.ROM FMT_F20.ROM FMT_SYS.ROM > boot.rom
```

The core is developed and tested with the system ROM of the FM Towns II MX,
`boot.rom` MD5 `d8f85aded4a6c6c7fd148afe222f8864`.

**The DOS ROM must be Fujitsu's.** The free replacement DOS ROM by CaptainYS
(YSDOS, with SHSUCDX as the CD driver) has the same name, `FMT_DOS.ROM`, and the
script accepts it, but with it the LucasArts adventures (Monkey Island 2,
Indiana Jones and the Fate of Atlantis, Indiana Jones and the Last Crusade)
stop right after the language choice, on the Tsugaru emulator as on the core.
If your `boot.rom` does not have the MD5 above, check the DOS ROM first.

**A folder on a USB drive comes first.** The MiSTer looks for the folder of the
core on a USB drive before the SD card: if a folder named `FmTownsIIMX` is
there (for example `/media/usb0/FmTownsIIMX/`), the core loads `boot.rom` from
it and not from `/media/fat/games/FmTownsIIMX/`. The script installs `boot.rom`
in that folder; it takes the ROM files from there, or from
`/media/fat/games/FmTownsIIMX/` when they are not there.

**boot1.rom is no longer needed**: the CPU microcode is built into the core.
The core still loads a `boot1.rom` it finds, in place of its own microcode,
and the one of the older builds does not work with it: the script renames a
`boot1.rom` in the folder to `boot1.rom.bak`.

**ROMs are NOT included in this repository.** The FM Towns ROMs are Fujitsu's
firmware, copyrighted, and were never released for free distribution: you must
provide your own.

## Starting software

The images can stay in `/media/fat/games/FmTownsIIMX/` or on a USB drive.

| OSD slot | Formats |
|---|---|
| CD-ROM | CUE (also with FLAC audio tracks), CHD, ISO, CCD, MDS, NRG |
| FDD0, FDD1 | D77, D88, HDM |
| HDD | HDD, H0, H1, VHD |

- **CD**: most FM Towns games start from their CD. With `CD` set to `ARM`
  (the default), mounting a CD restarts the machine, which boots from it. With
  `CD` set to `Direct` the machine is not restarted: use `Reset`.
- **Floppy**: mount the disk in FDD0 (and FDD1 for the second drive), then
  `Reset`.
- **Hard disk**: raw images of the FM Towns SCSI disk, such as those made for
  UNZ or Tsugaru (`.h0`, `.h1`). Mount it in HDD, then `Reset`.
- `EJECT` removes one drive or all of them.

## Settings

**Machine**

- **CPU**: 66 MHz (default), 33, 25, 20, 16 MHz; it changes at once.
- **FAST Mode**: the FAST setting of the machine itself, kept in its CMOS; on by
  default, applied at the next `Reset`. It is not the CPU clock.
- **Memory Test**: Quick (default) or Full, the memory test of the machine at
  power-on, kept in its CMOS and applied at the next `Reset`. Quick only
  clears the RAM and starts at once; Full writes the RAM and reads it back,
  and takes longer.
- **RAM**: 28 MB (default) down to 4 MB, applied at the next `Reset`.

**CMOS**: the FM Towns keeps its configuration in a CMOS memory. No file is
needed: the core starts with its own default one. `Load CMOS` loads a CMOS
image (.RAM or .DAT, such as one saved by an emulator), `Save CMOS` saves the
current one.

**Input**

- **Joypad**: 2 Buttons (default), 6 Buttons, Capcom CPSF.
- **Mouse**: Off, port 1, port 2, FMR.
- **Pad Mouse**: Off (default) or On. Pad 1 becomes the mouse, on the port
  chosen in **Mouse**, or on port 1 when Mouse is Off: the D-pad moves the
  pointer, A is the left button, B the right one. It is for the programs that
  need a pointer, such as an icon to double click.

**CD**

- **CD**: `ARM` (default) or `Direct`, two ways for the core to receive the CD
  sectors (see *Starting software*).
- **CD Audio Fix**: Off (default) or On. Some CloneCD dumps come with a `.cue`
  that declares a 2-second pregap the image already holds: read through that
  `.cue`, every music track from the second one on starts 2 seconds late. When
  the `.ccd` of the same dump sits next to the `.cue`, the main reads the
  `.ccd` and the tracks are right. A CHD made from such a `.cue`, or the `.cue`
  without its `.ccd`, keeps the error: turn CD Audio Fix on and the audio
  tracks are read 150 sectors (2 seconds) further on. It acts from the next
  sector read, so it can be switched while a game runs. Leave it Off on a
  correct image: it would start every track 2 seconds early.

**Video**: scale, vertical crop, interlace, 15 kHz (Marty, a 15 kHz picture
for a television set), deinterlacing, CRT Adjust (H-Size, H-Position,
V-Shift).

## Compatibility notes

Settings some software needs.

| Software | Setting | Why |
|---|---|---|
| LucasArts games (e.g. Indiana Jones and the Fate of Atlantis, CD) | RAM 4 MB | with more memory the game stops at its first spoken line; the same happens on the Tsugaru emulator |
| Super Street Fighter II | Joypad as set in the game's key setup | the game knows several pads: 2 buttons, Capcom CPSF, 6 buttons |
| Truxton II | FAST Mode On | with FAST off the machine runs in SLOW mode and the game slows down when the screen is full of sprites |

## Building from source

**Core**: Quartus Prime 17.0 (free Lite Edition).

```
Open rmFmTownsIIMX.qpf in Quartus → Processing → Start Compilation
```

The bitstream is `output_files/rmFmTownsIIMX.rbf`; the build also leaves a
dated copy, `output_files/rmFmTownsIIMX_YYYYMMDD.rbf`.

**MiSTer main**: `.github/workflows/mister-main.yml` builds `MiSTer_FmTowns` on
GitHub Actions: it takes Main_MiSTer at Release 20261010 (`738cb7a`), applies
the patches in `arm/patches/` and compiles it with the official ARM toolchain.
See [arm/patches/README.md](arm/patches/README.md).

## Repository layout

```
rm-FMTownsIIMX_MiSTer/
├── rtl/
│   ├── towns/       FM Towns hardware: memory map, video, sprites, CD-ROM, DMA, FDC, SCSI, CMOS
│   ├── cpu/         z486 CPU, its wrapper and microcode loader
│   ├── sound/       YM2612 (FM) and RF5C68 (PCM)
│   ├── rmSdram/     SDRAM controller
│   ├── lib/         shared logic
│   ├── pll/         Clock PLL
│   └── ...          keyboard and mouse, RTC, serial port
├── sys/             MiSTer framework (Sorgelig / MiSTer-devel), with CRT Adjust
├── arm/             FM Towns support of the MiSTer main: patches and sources
├── Scripts/         fmtowns_boot_rom.sh, builds boot.rom on the MiSTer
├── releases/        Prebuilt RBF and MiSTer_FmTowns
├── .github/         GitHub Actions workflow that builds MiSTer_FmTowns
├── rmFmTownsIIMX.qpf  Quartus project
├── rmFmTownsIIMX.qsf  Quartus assignments
├── FmTowns.sv         Top-level wrapper and OSD
├── Template.sdc     Timing constraints
├── files.qip        HDL file list
└── README.md        This file
```

## Acknowledgements

- **nand2mario** for the **z486** CPU core.
- **Soji Yamakawa** (CaptainYS) for the **Tsugaru** FM Towns emulator, the
  reference for the behaviour of the hardware and for the CD image formats.
- The **MAMEDev team** for the FM Towns driver.
- **puu** for the FM Towns FPGA sources this project started from.
- **Sorgelig**, **Alexey Melnikov** and the **MiSTer-devel team** for the
  framework, the Template and the MiSTer main.
- **Andrea Bogazzi** ([@asturur](https://github.com/asturur)) for help with the
  CRT Adjust implementation.

See [AUTHORS.md](AUTHORS.md) for every component and its license.

## Support this project

If you enjoy this core and want to support its development:

- [Ko-fi](https://ko-fi.com/ibecerivideoludici): one-time support
- [Patreon](https://www.patreon.com/IBeceriVideoludici): monthly support
- [PayPal](https://www.paypal.me/IBeceriVideoludici): one-time donation

## Follow

- [GitHub](https://github.com/rmonic79)
- [Twitch](https://twitch.tv/ibecerivideoludici): live streams
- [YouTube](https://www.youtube.com/c/IBeceriVideoludici): playlists and videos
- [X / Twitter](https://x.com/rmonic79)

## License

- **The core**: GNU General Public License, version 3 or later (`LICENSE`).
- **z486 CPU** (`rtl/cpu/z486/`): by nand2mario, Apache License 2.0
  (`rtl/cpu/z486/LICENSE` and `LICENSE-SCOPE.md`). The files changed for this
  core say so in their first lines and stay under the same license.
- **Microcode of the CPU** (`rtl/cpu/z486/rm486ucode*`):
  [rm486ucode](https://github.com/rmonic79/rm486ucode), GPL-3.0-or-later.
- **SDRAM controller** (`rtl/rmSdram/sdrc.sv`, `rtl/towns/sdrc_job.sv`):
  [rmSdram](https://github.com/rmonic79/rmSdram_MiSTer), GPL-3.0-or-later.
- **MiSTer framework** (`sys/`): MiSTer-devel, GNU General Public License,
  version 2 or later (some files version 3).
- **MiSTer_FmTowns**: Main_MiSTer (GNU General Public License, version 3) with
  the FM Towns patches in `arm/patches/`.
- **Serial ROM** (`rtl/towns/IDROM/IDROM.mif`): the default serial ROM of the
  Tsugaru FM Towns emulator. Copyright 2020 Soji Yamakawa (CaptainYS,
  http://www.ysflight.com), BSD 3-clause license (`LICENSE-Tsugaru`).

Original ROM data is not included; users must provide their own legally
obtained copies. FM Towns hardware and firmware © Fujitsu Limited.
