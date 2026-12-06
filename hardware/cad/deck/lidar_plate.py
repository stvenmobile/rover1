"""
rover1 lidar shelf: base_RplidarA1_A + base_RplidarA1_B merged into one part, lidar holes kept.
Same join as jetson_deck.py (B turned 180 deg about Y, placed at X' = 180 - X). Result 180 x 196 x 7 mm
(corner posts to 12).
v2 (Steve, 2026-12-06): the four big lightening windows are filled; ventilation is two side slots and one
centre slot, all >= 20 mm from the lidar holes; lidar holes are plain M2.5 through holes (2.8 mm) for
bolts + washers from below into M2.5 standoffs; joint slits and the raised joint screw pads removed.
Run: python3 lidar_plate.py <outdir> <base_A.stl> <base_B.stl>
"""
import sys, os, numpy as np, trimesh
import manifold3d as mf
from jetson_deck import box, ycyl, slot, tm2m, m2tm, T

LIDAR_HOLES = [(62.0, 63.0), (118.0, 63.0), (70.0, 133.0), (110.0, 133.0)]
LIDAR_HOLE_D = 2.8                     # M2.5 clearance, through
VENTS = [(16.0, 36.0, 66.0, 130.0), (144.0, 164.0, 66.0, 130.0), (82.0, 98.0, 83.0, 113.0)]

def build(fa, fb):
    A = trimesh.load(fa); B = trimesh.load(fb)
    Bv = B.vertices.copy(); Bv[:, 0] = 180.0 - Bv[:, 0]; Bv[:, 2] = 196.0 - Bv[:, 2]
    p = tm2m(A) + tm2m(trimesh.Trimesh(Bv, B.faces))
    p = p + box(76.0, 104.0, 0, T, 8, 188)                   # joint line, tab slits, tab screw holes
    p = p - box(80, 92, T, T + 1.2, 41, 53) - box(88, 100, T, T + 1.2, 143, 155)   # raised joint pads
    for x0, x1 in ((12.5, 57.0), (123.0, 167.5)):           # the four big windows
        for z0, z1 in ((67.5, 91.5), (104.5, 128.5)):
            p = p + box(x0, x1, 0, T, z0, z1)
    for X, Z in LIDAR_HOLES:                                 # old 4 mm holes -> 2.8 mm through
        p = p + ycyl(X, Z, 2.5, 0, T)
        p = p - ycyl(X, Z, LIDAR_HOLE_D / 2)
    for v in VENTS:
        p = p - slot(*v)
    return sorted(p.decompose(), key=lambda m: -m.volume())[0]

if __name__ == '__main__':
    p = build(sys.argv[2], sys.argv[3])
    print('genus', p.genus(), 'volume', round(p.volume(), 1))
    m2tm(p).export(os.path.join(sys.argv[1], 'lidar_plate_v2.stl'))
