#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Regenerates arm/patches/0002-fmtowns-cue-toc.patch.

The patch is the difference between Main_MiSTer at the pinned revision WITH
patch 0001 already applied and the same tree with the FM Towns support in it.
Writing it by hand means getting the line counts wrong or forgetting a hook:
here the new files are taken from arm/src/ and the hooks are declared once,
so the patch cannot drift from the source.

Usage:
    python arm/generate_patch.py <folder of the Main_MiSTer clone>

The folder must have patch 0001 already applied (it is the state in which the
Action applies 0002, since it applies them in alphabetical order).
"""
import difflib
import io
import os
import sys

# --- hooks in the main: (file, text to find, text that replaces it) ---
HOOKS = [
    ('support.h',
     '// CD-i support\n#include "support/cdi/cdi.h"\n',
     '// CD-i support\n#include "support/cdi/cdi.h"\n\n'
     '// FM Towns support\n#include "support/fmtowns/fmtowns.h"\n'),

    ('menu.cpp',
     '\t\t\telse if (is_cdi())\n\t\t\t{\n\t\t\t\tcdi_mount_cd(ioctl_index, selPath);\n\t\t\t}\n',
     '\t\t\telse if (is_cdi())\n\t\t\t{\n\t\t\t\tcdi_mount_cd(ioctl_index, selPath);\n\t\t\t}\n'
     '\t\t\telse if (is_fmtowns() && ioctl_index == 2)\n\t\t\t{\n'
     '\t\t\t\tfmtowns_mount_cd(ioctl_index, selPath);\n'
     '\t\t\t\tgame_docs_init(selPath, 0);\n\t\t\t}\n'),

    ('user_io.cpp',
     '\t\t\t\telse if (is_cdi() && blksz == CDI_CDIC_BUFFER_SIZE)\n\t\t\t\t{\n'
     '\t\t\t\t\t//returns 0 if the mounted disk is not a chd, otherwise returns the chd hunksize in bytes\n'
     '\t\t\t\t\tunsigned int cdi_blksz = cdi_chd_hunksize();\n'
     '\t\t\t\t\tif (cdi_blksz && cdi_blksz <= sizeof(buffer[0])) buf_n = cdi_blksz / blksz;\n\t\t\t\t}\n',
     '\t\t\t\telse if (is_cdi() && blksz == CDI_CDIC_BUFFER_SIZE)\n\t\t\t\t{\n'
     '\t\t\t\t\t//returns 0 if the mounted disk is not a chd, otherwise returns the chd hunksize in bytes\n'
     '\t\t\t\t\tunsigned int cdi_blksz = cdi_chd_hunksize();\n'
     '\t\t\t\t\tif (cdi_blksz && cdi_blksz <= sizeof(buffer[0])) buf_n = cdi_blksz / blksz;\n\t\t\t\t}\n'
     '\t\t\t\telse if (is_fmtowns() && blksz == 2352)\n\t\t\t\t{\n'
     '\t\t\t\t\tunsigned int fmt_blksz = fmtowns_chd_hunksize();\n'
     '\t\t\t\t\tif (fmt_blksz && fmt_blksz <= sizeof(buffer[0])) buf_n = fmt_blksz / blksz;\n\t\t\t\t}\n'),

    ('user_io.cpp',
     '\t\t\t\t\telse if (blksz == CDI_CDIC_BUFFER_SIZE && is_cdi())\n\t\t\t\t\t{\n'
     '\t\t\t\t\t\tdiskled_on();\n\t\t\t\t\t\tcdi_read_cd(buffer[disk], lba, buf_n);\n'
     '\t\t\t\t\t\tdone = 1;\n\t\t\t\t\t\tbuffer_lba[disk] = lba;\n\t\t\t\t\t}\n',
     '\t\t\t\t\telse if (blksz == CDI_CDIC_BUFFER_SIZE && is_cdi())\n\t\t\t\t\t{\n'
     '\t\t\t\t\t\tdiskled_on();\n\t\t\t\t\t\tcdi_read_cd(buffer[disk], lba, buf_n);\n'
     '\t\t\t\t\t\tdone = 1;\n\t\t\t\t\t\tbuffer_lba[disk] = lba;\n\t\t\t\t\t}\n'
     '\t\t\t\t\telse if (blksz == 2352 && is_fmtowns() && fmtowns_cd_mounted())\n\t\t\t\t\t{\n'
     '\t\t\t\t\t\tdiskled_on();\n\t\t\t\t\t\tfmtowns_read_cd(buffer[disk], lba, buf_n);\n'
     '\t\t\t\t\t\tdone = 1;\n\t\t\t\t\t\tbuffer_lba[disk] = lba;\n\t\t\t\t\t}\n'),

    ('user_io.cpp',
     '\t\t\t\t\telse if (blksz == CDI_CDIC_BUFFER_SIZE && is_cdi())\n\t\t\t\t\t{\n'
     '\t\t\t\t\t\tcdi_read_cd(buffer[disk], lba, buf_n);\n'
     '\t\t\t\t\t\tbuffer_lba[disk] = lba;\n\t\t\t\t\t}\n',
     '\t\t\t\t\telse if (blksz == CDI_CDIC_BUFFER_SIZE && is_cdi())\n\t\t\t\t\t{\n'
     '\t\t\t\t\t\tcdi_read_cd(buffer[disk], lba, buf_n);\n'
     '\t\t\t\t\t\tbuffer_lba[disk] = lba;\n\t\t\t\t\t}\n'
     '\t\t\t\t\telse if (blksz == 2352 && is_fmtowns() && fmtowns_cd_mounted())\n\t\t\t\t\t{\n'
     '\t\t\t\t\t\tfmtowns_read_cd(buffer[disk], lba, buf_n);\n'
     '\t\t\t\t\t\tbuffer_lba[disk] = lba;\n\t\t\t\t\t}\n'),

    ('user_io.cpp',
     '\tif (is_neogeo_cd()) neocd_poll();\n',
     '\tif (is_neogeo_cd()) neocd_poll();\n'
     '\t// Round of the FM Towns CD mailbox: reads the request of the core and\n'
     '\t// PUSHES the sector to it. It is the same way as megacd/neogeocd, and it\n'
     '\t// sits here among the other CDs for the same reason.\n'
     '\tif (is_fmtowns()) fmtowns_poll();\n'),
]

# --- new files: (source in this repository, path in the main) ---
NEW_FILES = [
    ('arm/src/support/fmtowns/fmtowns.h',   'support/fmtowns/fmtowns.h'),
    ('arm/src/support/fmtowns/fmtowns.cpp', 'support/fmtowns/fmtowns.cpp'),
]

OUTPUT = 'arm/patches/0002-fmtowns-cue-toc.patch'


def read(path):
    with open(path, encoding='utf-8', errors='surrogateescape', newline='') as f:
        return f.read()


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    main_dir = sys.argv[1]
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    os.chdir(here)

    out = io.StringIO()

    # the hooks are applied per file, in the order they are declared
    per_file = []
    for name, _, _ in HOOKS:
        if name not in per_file:
            per_file.append(name)

    for name in per_file:
        base = read(os.path.join(main_dir, name))
        mod = base
        for f, old, new in HOOKS:
            if f != name:
                continue
            n = mod.count(old)
            if n != 1:
                print('FAILED: in %s the hook point appears %d times, not 1'
                      % (name, n))
                print('  ' + old.strip().split('\n')[0])
                return 1
            mod = mod.replace(old, new, 1)
        d = list(difflib.unified_diff(base.split('\n'), mod.split('\n'),
                                      fromfile='a/' + name, tofile='b/' + name,
                                      lineterm='', n=3))
        if not d:
            print('FAILED: no difference for %s' % name)
            return 1
        out.write('\n'.join(d) + '\n')

    for src, dst in NEW_FILES:
        lines = read(src).split('\n')
        if lines and lines[-1] == '':
            lines = lines[:-1]          # the last empty line is the end of the file
        out.write('--- /dev/null\n+++ b/%s\n' % dst)
        out.write('@@ -0,0 +1,%d @@\n' % len(lines))
        for r in lines:
            out.write('+' + r + '\n')

    with open(OUTPUT, 'w', encoding='utf-8', errors='surrogateescape', newline='\n') as f:
        f.write(out.getvalue())
    print('written %s (%d lines)' % (OUTPUT, out.getvalue().count('\n')))
    return 0


if __name__ == '__main__':
    sys.exit(main())
