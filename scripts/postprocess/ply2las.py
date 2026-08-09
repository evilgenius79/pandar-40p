#!/usr/bin/env python3
"""Convert a colorized PLY (colorize.py output) to LAS 1.2 for Potree.

    ply2las.py map_color.ply [out.las]

PotreeConverter 2.x only ingests LAS/LAZ; this writes a minimal LAS 1.2
with point format 2 (XYZ + RGB), which is everything the web viewer needs.
No external LAS library -- the format is simple enough to emit directly,
and installing PDAL for one struct layout is not worth the dependency.
"""
import os
import struct
import sys

import numpy as np


def read_ply(path):
    with open(path, "rb") as f:
        n = 0
        while True:
            line = f.readline().decode("ascii", "replace").strip()
            if line.startswith("element vertex"):
                n = int(line.split()[-1])
            if line == "end_header":
                break
        rec = np.fromfile(f, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                    ('r', 'u1'), ('g', 'u1'), ('b', 'u1')],
                          count=n)
    return rec


def main():
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0] + ".las"
    rec = read_ply(src)
    xyz = np.stack([rec['x'], rec['y'], rec['z']], 1).astype(np.float64)
    # Trim stray outliers (reflections through windows put lone points tens
    # of metres out, which wrecks the octree's root cell). Keep everything
    # within 2 m of the 0.2-99.8 percentile box -- generous for real
    # geometry, fatal only to strays.
    p_lo = np.percentile(xyz, 0.2, axis=0) - 2.0
    p_hi = np.percentile(xyz, 99.8, axis=0) + 2.0
    keep = np.all((xyz >= p_lo) & (xyz <= p_hi), axis=1)
    if (~keep).sum():
        print(f"trimmed {(~keep).sum()} outlier points "
              f"({100*(~keep).mean():.2f}%)")
    rec = rec[keep]; xyz = xyz[keep]
    lo = xyz.min(0)
    scale = 0.001                                   # mm resolution
    ixyz = np.round((xyz - lo) / scale).astype(np.int32)
    # header bounds must contain the QUANTIZED points exactly
    hi = lo + ixyz.max(0) * scale

    n = len(rec)
    pts = np.zeros(n, dtype=[('X', '<i4'), ('Y', '<i4'), ('Z', '<i4'),
                             ('inten', '<u2'), ('flags', 'u1'),
                             ('cls', 'u1'), ('ang', 'i1'), ('usr', 'u1'),
                             ('src', '<u2'),
                             ('R', '<u2'), ('G', '<u2'), ('B', '<u2')])
    pts['X'], pts['Y'], pts['Z'] = ixyz[:, 0], ixyz[:, 1], ixyz[:, 2]
    pts['flags'] = 1                                # 1 return, return #1
    # LAS color is 16-bit; scale 8-bit up so viewers don't render near-black
    pts['R'] = rec['r'].astype(np.uint16) * 257
    pts['G'] = rec['g'].astype(np.uint16) * 257
    pts['B'] = rec['b'].astype(np.uint16) * 257

    hdr = bytearray(227)
    struct.pack_into("<4s", hdr, 0, b"LASF")
    struct.pack_into("<BB", hdr, 24, 1, 2)          # version 1.2
    struct.pack_into("<32s", hdr, 26, b"pandar-40p rig")
    struct.pack_into("<32s", hdr, 58, b"ply2las.py")
    struct.pack_into("<HH", hdr, 90, 1, 2026)       # day/year (nominal)
    struct.pack_into("<H", hdr, 94, 227)            # header size
    struct.pack_into("<I", hdr, 96, 227)            # offset to point data
    struct.pack_into("<I", hdr, 100, 0)             # no VLRs
    struct.pack_into("<B", hdr, 104, 2)             # point format 2
    struct.pack_into("<H", hdr, 105, 26)            # record length
    struct.pack_into("<I", hdr, 107, n)             # legacy point count
    struct.pack_into("<5I", hdr, 111, n, 0, 0, 0, 0)  # returns
    struct.pack_into("<3d", hdr, 131, scale, scale, scale)
    struct.pack_into("<3d", hdr, 155, *lo)          # offsets
    struct.pack_into("<6d", hdr, 179, hi[0], lo[0], hi[1], lo[1], hi[2], lo[2])

    with open(dst, "wb") as f:
        f.write(hdr)
        pts.tofile(f)
    print(f"wrote {dst}: {n} points, bounds {np.round(hi-lo,2)} m")


if __name__ == "__main__":
    main()
