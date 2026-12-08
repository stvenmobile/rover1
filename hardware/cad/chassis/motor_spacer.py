"""
rover1 motor spacer block: goes between the base plate underside and a JGB37 motor bracket foot to lower the
wheel (and raise the chassis) by H mm. 4 needed. Holes on the plate's bracket pattern: 24 mm across (X) x 30 mm
front/back (Z), 3.4 mm through for M3 (M3x40 for H=25: plate 7 + block 25 + bracket foot ~3 + nut).
FOOT_W x FOOT_L = bracket foot outline (Steve: 40 x 40).
Run: python3 spacer.py <outdir> [H]
"""
import sys, os, shapely
import manifold3d as mf, trimesh

FOOT_W, FOOT_L = 40.0, 40.0      # across (X) x front/back (Z): Steve's bracket foot outline
HOLES_DX, HOLES_DZ = 24.0, 30.0
HOLE = 3.4
R = 3.0                          # corner radius
ROD_OFF = 15.0                   # v2: M3 side rod, outboard of the centre
NUT_AF, NUT_D = 5.5 + 0.4, 2.6
CH = 0.8                         # chamfer on the bottom edges (elephant foot)

def block(h):
    o = shapely.box(-FOOT_W / 2, -FOOT_L / 2, FOOT_W / 2, FOOT_L / 2).buffer(-R).buffer(R, quad_segs=12)
    def cs(p):
        return mf.CrossSection([list(p.exterior.coords)[:-1]], mf.FillRule.EvenOdd)
    b = cs(o).extrude(h - CH).translate([0, 0, CH]) + cs(o.buffer(-CH)).extrude(CH + 0.01)
    for sx in (-1, 1):
        for sz in (-1, 1):
            b = b - mf.Manifold.cylinder(h + 2, HOLE / 2, HOLE / 2, 48).translate([sx * HOLES_DX / 2, sz * HOLES_DZ / 2, -1])
    # v2 (Steve, 2026-12-08): the base's M3 side rod comes down through the plate 15 mm outboard of the block centre:
    # 3.4 hole + hex pocket for its lower nut in the TOP face (the face against the plate). Fit with the pocket outboard.
    r = NUT_AF / 3 ** 0.5
    b = b - mf.Manifold.cylinder(h + 2, HOLE / 2, HOLE / 2, 48).translate([-ROD_OFF, 0, -1])
    b = b - mf.Manifold.cylinder(NUT_D + 1, r, r, 6).translate([-ROD_OFF, 0, h - NUT_D])
    return b

if __name__ == '__main__':
    out = sys.argv[1]; h = float(sys.argv[2]) if len(sys.argv) > 2 else 25.0
    m = block(h).to_mesh()
    trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts).export(os.path.join(out, f'motor_spacer_{h:g}mm_v2.stl'))
    print('spacer', FOOT_W, FOOT_L, h)
