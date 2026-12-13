"""rover1 side panel with charge jack (Steve, 2026-12-13): side_panel_v3 with an 11.8 mm through hole for a panel-mount
5.5 x 2.1 barrel jack (charge port, wired to the battery side of the fuse/switch) near one end, a shorter vent and a
1.5 mm boss on the inner face round the jack (4.0 mm total there: stiffer against plug pushes, still well inside the
jack's thread length). Fits the level-1 frame v7 unchanged, on either side: turn it upside down to put the jack at the
other end. Plate frame as in frames.py (left panel, outer face X = PANEL_X0).
v2 (Steve): jack centred between the vent and the end screws.
Run: python3 side_panel_charge.py <outdir>"""
import sys, numpy as np, trimesh, shapely
from shapely.ops import unary_union
import manifold3d as mf
import coords as F
from walls import m2tm, tm2m
from frames import (H, PANEL_X0, PANEL_T, PANEL_Z, X_IN, PAD_IN, SCREW_DZ, SCREW_YS, HOLE, CSK_D, LAP, X_LAP, RAIL_H, xcyl)

JACK_HOLE = 11.8
JACK_Z = 116.0                 # v2 (Steve): midway between the vent end and the end screws (Z 139); the frame's back
                               # pad starts at Z 125 inside, so the jack nut (~16 mm across corners) can't go further back
JACK_Y = H / 2
BOSS_T = 1.5                   # extra thickness on the inner face
BOSS_Z = (JACK_Z - 11.0, 124.0)
BOSS_Y = (RAIL_H + 2.0, H - RAIL_H - 2.0)   # clear of the frame's top/bottom rails
SCREW_Z = F.M3[2][1] + SCREW_DZ                  # 139: end screws
VENT_END = 2 * JACK_Z - SCREW_Z                   # v2: vent Z 74 .. 93, jack 23 mm from both (v1: 74 .. 99, jack 113)

def louvres(m, zA, zB):
    win = shapely.box(zA, 4, zB, H - 4)
    slots = []
    a = np.radians(45); d = np.array([np.cos(a), np.sin(a)]); n = np.array([-d[1], d[0]])
    for k in range(-30, 30):
        c = np.array([(zA + zB) / 2, H / 2]) + n * k * 7.0
        sl = shapely.LineString([c - d * 200, c + d * 200]).buffer(1.5, cap_style=2).intersection(win)
        if not sl.is_empty and sl.area > 4: slots.append(sl)
    cut = unary_union(slots).buffer(-0.6).buffer(0.6)
    for p in getattr(cut, 'geoms', [cut]):
        cs = mf.CrossSection([[(zz, yy) for zz, yy in list(p.exterior.coords)[:-1]]], mf.FillRule.EvenOdd)
        s = cs.extrude(10)
        v = s.to_mesh().vert_properties[:, :3]
        t = trimesh.Trimesh(np.c_[v[:, 2] + PANEL_X0 - 2, v[:, 1], v[:, 0]], s.to_mesh().tri_verts)
        trimesh.repair.fix_normals(t)
        m = m - tm2m(t)
    return m

def side_panel_charge():
    z0, z1 = PANEL_Z
    m = mf.Manifold.cube([PANEL_T, H, z1 - z0]).translate([PANEL_X0, 0, z0])
    m = louvres(m, F.M3[0][1] + PAD_IN + 3, VENT_END)
    # boss on the inner face round the jack (rounded rectangle, local (z, y) -> X)
    b = shapely.box(BOSS_Z[0], BOSS_Y[0], BOSS_Z[1], BOSS_Y[1]).buffer(-3).buffer(3, quad_segs=12)
    cs = mf.CrossSection([[(zz, yy) for zz, yy in list(b.exterior.coords)[:-1]]], mf.FillRule.EvenOdd)
    s = cs.extrude(BOSS_T + 0.01); mm = s.to_mesh(); v = mm.vert_properties[:, :3]
    t = trimesh.Trimesh(np.c_[v[:, 2] + X_IN - 0.01, v[:, 1], v[:, 0]], mm.tri_verts); trimesh.repair.fix_normals(t)
    m = m + tm2m(t)
    m = m - xcyl(PANEL_X0 - 1, X_IN + BOSS_T + 1, JACK_Y, JACK_Z, JACK_HOLE / 2, seg=96)
    for zl in (z0 - 1, z1 - LAP - 0.3):
        m = m - mf.Manifold.cube([PANEL_T, H + 2, LAP + 1.3]).translate([X_LAP - 0.1, -1, zl])
    for x, z in (F.M3[0], F.M3[2]):
        dz = -SCREW_DZ if z < 98 else SCREW_DZ
        for sy in SCREW_YS:
            m = m - xcyl(PANEL_X0 - 1, X_IN + 1, sy, z + dz, HOLE / 2)
            m = m - xcyl(PANEL_X0 - 0.01, PANEL_X0 + CSK_D / 2 - HOLE / 2, sy, z + dz, CSK_D / 2, HOLE / 2)
    return m

if __name__ == '__main__':
    out = sys.argv[1]
    sp = side_panel_charge()
    print('parts', len(sp.decompose()), np.round(sp.bounding_box(), 2), 'vol', round(sp.volume(), 1))
    m2tm(sp).export(f'{out}/side_panel_charge_installed.stl')
    p = sp.rotate([0, -90, 0]); bb = p.bounding_box()            # print lying on its outer face, boss up
    m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(f'{out}/side_panel_charge_v2.stl')
