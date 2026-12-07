# retag_ar.py <in.a> <out.a>: the Mac slice of ORB-SLAM3 for a Mac Catalyst binary. Every Mach-O member's
# LC_BUILD_VERSION is set to Mac Catalyst 17.0 in place
# (same sizes, so the archive's symbol index stays valid). Only for the Mac harness.
import struct, sys
b = bytearray(open(sys.argv[1], 'rb').read())
assert b[:8] == b'!<arch>\n'
off, members, patched = 8, 0, 0
while off < len(b):
    name = b[off:off+16].decode().strip(); size = int(b[off+48:off+58].decode().strip())
    data = off + 60; skip = 0
    if name.startswith('#1/'): skip = int(name[3:])
    m = data + skip
    if struct.unpack_from('<I', b, m)[0] == 0xfeedfacf:
        members += 1
        ncmds = struct.unpack_from('<I', b, m + 16)[0]; o = m + 32
        for _ in range(ncmds):
            cmd, cs = struct.unpack_from('<II', b, o)
            if cmd == 0x32: struct.pack_into('<III', b, o + 8, 6, 0x00110000, 0x00110000); patched += 1
            o += cs
    off = data + size + (size & 1)
open(sys.argv[2], 'wb').write(b)
print(members, 'objects,', patched, 'patched')
