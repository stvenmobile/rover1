"""
rover1 lidar shelf: base_RplidarA1_A + base_RplidarA1_B merged into one part, lidar holes kept.
Same join as jetson_deck.py (B turned 180 deg about Y, placed at X' = 180 - X); the joint line and the two
tab screw-hole pairs are filled. Result 180 x 196 x 7 mm (posts to 12).
Run: python3 lidar_plate.py <outdir> <base_A.stl> <base_B.stl>
"""
import sys, os, numpy as np, trimesh
import manifold3d as mf
from jetson_deck import box, tm2m, m2tm, T

def build(fa, fb):
    A = trimesh.load(fa); B = trimesh.load(fb)
    Bv = B.vertices.copy(); Bv[:, 0] = 180.0 - Bv[:, 0]; Bv[:, 2] = 196.0 - Bv[:, 2]
    plate = tm2m(A) + tm2m(trimesh.Trimesh(Bv, B.faces))
    plate = plate + box(84.5, 95.5, 0, T, 8, 188)
    return sorted(plate.decompose(), key=lambda m: -m.volume())[0]

if __name__ == '__main__':
    p = build(sys.argv[2], sys.argv[3])
    print('genus', p.genus(), 'volume', round(p.volume(), 1))
    m2tm(p).export(os.path.join(sys.argv[1], 'lidar_plate_merged.stl'))
