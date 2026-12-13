"""rover1 frames: looser rod holes (Steve, 2026-12-10: frames slid onto the 8 rods only with friction).
Takes the printed-orientation frame STLs, opens the 8 mm rod holes 8.4 -> 8.8 and the M3 side-rod holes 3.4 -> 3.6,
with a 0.6 mm 45 deg lead-in chamfer at top and bottom. frame_level1_v6 -> v7, frame_level2_v7 -> v8.
Print frame: STL = (x + 0.7, 188 - z, y) of the plate frame (X across, Y up, Z front..back).
Run in this folder: python3 frame_holes.py"""
import numpy as np, trimesh, manifold3d as mf
import coords as F
R8, R3, CH = 8.8 / 2, 3.6 / 2, 0.6
H = F.WALL_H

def cut(x, z, r):
    c = mf.Manifold.cylinder(H + 2, r, r, 96).translate([0, 0, -1])
    for z0, a, b in ((-0.01, r + CH, r), (H - CH + 0.01, r, r + CH)):
        c = c + mf.Manifold.cylinder(CH, a, b, 96).translate([0, 0, z0])
    return c.translate([x + 0.7, 188 - z, 0])          # holes are vertical in the print frame (Z = plate Y)

for src, dst in (('frame_level1_v6.stl', 'frame_level1_v7.stl'), ('frame_level2_v7.stl', 'frame_level2_v8.stl')):
    t = trimesh.load(src, force='mesh'); t.merge_vertices()
    m = mf.Manifold(mf.Mesh(t.vertices.astype(np.float32), t.faces.astype(np.uint32)))
    for x, z in F.ROD8: m = m - cut(x, z, R8)
    for x, z in F.M3: m = m - cut(x, z, R3)
    o = m.to_mesh(); trimesh.Trimesh(o.vert_properties[:, :3], o.tri_verts).export(dst)
    print(dst, round(m.volume()), len(m.decompose()))
