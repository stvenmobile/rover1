"""
rover1 lidar plate v6 (Steve, 2026-12-14), made from deck_lidar_plate_v4.stl:
- top face stays flat (nothing above Y = 7);
- holes for M2.5 heat-set inserts, 3.4 mm straight through the 7 mm plate (flat on both faces, no bosses):
  4 at the RPLidar A1 holes (inserts pressed in from the top face, lidar on top) and 4 for the lidar's USB
  controller board on a 14 x 18.5 mm rectangle (inserts pressed in from the underside, board underneath);
- 4 more insert holes (inserts from the top) for the lidar shield's screws (lidar_shield.py);
- v6: the controller board moved under the lidar, between the lidar's back (40 mm) pair of holes; the lidar cable
  goes down through the existing centre slot, so v5's separate cable slot is gone;
- rod pockets, M3 holes, vents and the antenna slot are unchanged.
Print top face down on the bed, no supports.
Plate frame: X across 0..180, Y up (plate Y 0..7), Z front(8)..back(188).
Run: python3 deck_lidar_plate.py <outdir> deck_lidar_plate_v4.stl
"""
import sys, os, numpy as np, trimesh
import manifold3d as mf

T = 7.0
BOSS_D = 7.0          # boss outside diameter
BOSS_H = 0.0          # v5 (Steve, 2026-12-14): no bosses - the 7 mm plate takes the inserts directly
INSERT_HOLE = 3.4     # M2.5 heat-set insert, through plate + boss
LIDAR_HOLES = [(62.0, 63.0), (118.0, 63.0), (70.0, 133.0), (110.0, 133.0)]
CTRL_C = (90.0, 133.0)            # v6: controller board centre, between the lidar holes at (70|110, 133)
CTRL_W, CTRL_L = 18.5, 14.0       # hole rectangle: 18.5 across (X), 14 front-back (Z)
SHIELD_HOLES = [(48.0, 88.0), (132.0, 88.0), (59.0, 140.0), (121.0, 140.0)]   # lidar_shield.py LUGS, inserts from the top
CTRL_HOLES = [(CTRL_C[0] + sx * CTRL_W / 2, CTRL_C[1] + sz * CTRL_L / 2) for sx in (-1, 1) for sz in (-1, 1)]

def tm2m(t): return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))
def m2tm(m):
    mm = m.to_mesh(); return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)
def ycyl(x, z, r, y0, y1, n=64): return mf.Manifold.cylinder(y1 - y0, r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])

def build(v4):
    t = trimesh.load(v4, force='mesh'); t.merge_vertices()
    m = tm2m(t)
    holes = LIDAR_HOLES + CTRL_HOLES + SHIELD_HOLES
    for x, z in holes:
        m = m + ycyl(x, z, BOSS_D / 2, -BOSS_H, T)          # fills the old 2.8 hole (and makes a boss if BOSS_H > 0)
    for x, z in holes:
        m = m - ycyl(x, z, INSERT_HOLE / 2, -BOSS_H - 1, T + 1)
    return m

if __name__ == '__main__':
    m = build(sys.argv[2])
    print('lidar v6: genus', m.genus(), 'vol', round(m.volume()), 'bbox', np.round(m.bounding_box(), 2))
    m2tm(m).export(os.path.join(sys.argv[1], 'deck_lidar_plate_v6.stl'))
