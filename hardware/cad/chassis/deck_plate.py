"""
rover1 Jetson deck v10 from deck_jetson_v9.stl (Steve, 2026-12-13):
- Jetson moved 15 mm toward the middle: board centre X 105 -> 90 (deck centre), so the I/O edge sits at X 129.5
  instead of 144.5 and plugged-in cables stay inside the plate. The bosses (r 3.7, top Y 12.4, M2.5 insert holes
  3.2 x 6.5) and the cross-braced opening under the board move with it; the old spots are filled solid.
- Antenna bulkheads moved under the lidar plate's left slot (X 16..36, Z 66..130, r 10 ends), concentric with its
  round ends: (26, 76) and (26, 120). 6.6 through, 12 mm counterbore from below leaving a 3 mm top wall (as before).
  The deck's own left slot (same footprint) is filled and replaced by a smaller 14 x 24 cable slot between them.
  Old antenna holes at (24, 56) / (24, 140) are filled. deck_lidar_plate_v4 is unchanged.
Run: python3 deck_plate.py <outdir> [deck_jetson_v9.stl]
"""
import sys, os, numpy as np, trimesh
import manifold3d as mf

T = 7.0
DX = -15.0                      # board shift (X)
ANTS = [(26.0, 76.0), (26.0, 120.0)]
ANT_D, ANT_CB_D, ANT_WALL = 6.6, 12.0, 3.0
OLD_ANTS = [(24.0, 56.0), (24.0, 140.0)]
SLOT_X, SLOT_Z = (19.0, 33.0), (86.0, 110.0)   # new cable slot (stadium)

def tm2m(t): return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))
def m2tm(m):
    mm = m.to_mesh(); return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)
def box(x0, x1, y0, y1, z0, z1): return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])
def ycyl(x, z, r, y0=-1, y1=T + 1): return mf.Manifold.cylinder(y1 - y0, r, r, 64).rotate([-90, 0, 0]).translate([x, y0, z])

def build(src):
    d = tm2m(trimesh.load(src, force='mesh'))
    # 1. Jetson region (bosses + opening, X 60..134, Z 46..150) shifted by DX; vacated strip filled plain
    reg = box(60, 134, -1, 14, 46, 150)
    jet = (d ^ reg).translate([DX, 0, 0])
    big = box(60 + DX, 134, -1, 14, 46, 150)
    d = (d - big) + jet + box(134 + DX - 0.02, 134 + 0.02, 0, T, 46 - 0.02, 150 + 0.02)
    # 2. fill old antenna holes and the left slot
    for x, z in OLD_ANTS: d = d + ycyl(x, z, 6.5, 0, T)
    d = d + box(15.5, 36.5, 0, T, 65.5, 130.5)
    # 3. new antenna holes + smaller cable slot
    for x, z in ANTS:
        d = d - ycyl(x, z, ANT_D / 2) - ycyl(x, z, ANT_CB_D / 2, -1, T - ANT_WALL)
    r = (SLOT_X[1] - SLOT_X[0]) / 2; cx = (SLOT_X[0] + SLOT_X[1]) / 2
    slot = box(SLOT_X[0], SLOT_X[1], -1, T + 1, SLOT_Z[0] + r, SLOT_Z[1] - r) + ycyl(cx, SLOT_Z[0] + r, r) + ycyl(cx, SLOT_Z[1] - r, r)
    d = d - slot
    parts = sorted(d.decompose(), key=lambda p: -p.volume())
    return parts[0], [round(p.volume(), 2) for p in parts[1:]]

if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    src = sys.argv[2] if len(sys.argv) > 2 else os.path.join(here, 'deck_jetson_v9.stl')
    d, dropped = build(src)
    print('deck v10: genus', d.genus(), 'vol', round(d.volume()), 'dropped', dropped, 'bbox', np.round(d.bounding_box(), 2))
    m2tm(d).export(os.path.join(sys.argv[1], 'deck_jetson_plate_v10.stl'))
