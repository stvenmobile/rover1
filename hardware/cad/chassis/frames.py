"""rover1 level frames v1 (Steve, 2026-12-08): one printed ring per level instead of 4 loose walls.
frame = front wall + back wall (as before, incl. camera / eyes / fuse+switch features) + a 4 mm bottom rail along each
side + two full-height rod pads per side (the M3 side rods pass through them and lock the stack). Removable thin side
panels (side_panel_v2, 4 x) screw onto the pads: 4 x M3 flat-head per panel into hex nut pockets on the pads' inner face.
Plate frame: X across 0..180, Y up (0 = plate top under the frame), Z front 8 .. back 188.
Run: python3 frames.py <outdir>   (needs walls.py / eyes.py / lower_back_wall.py outputs *_installed.stl here)"""
import sys, numpy as np, trimesh, shapely
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union
import manifold3d as mf
import coords as F
import base_plate as bp
from walls import m2tm, tm2m

H = F.WALL_H
PANEL_X0, PANEL_T = 0.3, 2.5           # panel outer face 0.3 inside the plate edge
PANEL_Z = (46.0, 150.0)                 # plate edge is straight from Z 45 to 151
X_IN = PANEL_X0 + PANEL_T               # 2.8: inner face of the panel = outer face of rails/pads
RAIL_W, RAIL_H = 8.0, 4.0
PAD_W, PAD_HALF, PAD_R = 10.0, 12.0, 3.0
SCREW_DZ = 8.0                          # panel screws 8 mm from the rod, on the OUTER side of each pad
SCREW_YS = (8.0, H - 8.0)               # v3 (Steve): screws at the panel corners (top + bottom), not across the middle
PAD_IN = 6.0                            # v3: pads reach only 6 mm past the rod toward the vent -> bigger vent
HOLE, CSK_D = 3.4, 6.4
NUT_AF, NUT_D = 5.5 + 0.4, 2.6
LAP = 6.0                               # v2 (Steve): corner walls overlap the panel ends by a half-lap
CORNER_OUT = 1.0 - PANEL_X0              # v2 (Steve): corners stand 1 mm proud of the panels (paint line)
X_LAP = PANEL_X0 + PANEL_T / 2          # 1.55: panel keeps its outer half over the lap

def yext(poly, y0, y1):
    polys = getattr(poly, 'geoms', [poly]); loops = []
    for p in polys:
        loops.append([(x, -z) for x, z in list(p.exterior.coords)[:-1]])
        loops += [[(x, -z) for x, z in list(i.coords)[:-1]] for i in p.interiors]
    return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])

def ycyl(x, z, r, y0, y1, seg=48): return mf.Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])
def xcyl(x0, x1, y, z, r, r2=None, seg=48):
    r2 = r if r2 is None else r2
    return mf.Manifold.cylinder(x1 - x0, r, r2, seg).rotate([0, 90, 0]).translate([x0, y, z])

def mirror_x(m): return m.mirror([1, 0, 0]).translate([180, 0, 0])
def turn(m):     # front wall -> back wall: 180 deg about Y round (90, 98)
    return m.rotate([0, 180, 0]).translate([180, 0, 196])

def left_side(outline):
    inner = outline.buffer(-0.5)
    rail = shapely.box(X_IN, PANEL_Z[0], X_IN + RAIL_W, PANEL_Z[1])
    tipf = shapely.box(15.9, 34.0, 19.0, 41.0)                     # front wall wing tip
    tipb = shapely.affinity.scale(tipf, 1, -1, origin=(0, 98))
    con = [shapely.convex_hull(unary_union([tipf, shapely.box(X_IN, PANEL_Z[0], X_IN + RAIL_W, PANEL_Z[0] + 6)])),
           shapely.convex_hull(unary_union([tipb, shapely.box(X_IN, PANEL_Z[1] - 6, X_IN + RAIL_W, PANEL_Z[1])]))]
    railp = unary_union([rail] + con).intersection(inner)
    # v6 (Steve): smooth inside - everything at the corners stops at the wall's inner line, carried on to the pad face
    INNER_CUT = Polygon([(34.0, 22.0), (60, 22.0), (60, 98), (X_IN + PAD_W, 98), (X_IN + PAD_W, 47.4), (26.0, 31.6)])
    INNER_CUT = unary_union([INNER_CUT, shapely.affinity.scale(INNER_CUT, 1, -1, origin=(0, 98))])
    railp = railp.difference(INNER_CUT.difference(shapely.box(X_IN, PANEL_Z[0], X_IN + RAIL_W, PANEL_Z[1])))
    m = yext(railp, 0, RAIL_H) + yext(railp, H - RAIL_H, H)   # v5 (Steve): top rail too (prints on tree supports)
    # v2 (Steve): corner walls close the slot between the wall wing tip and the panel: a 2.5 mm band that follows the
    # plate edge round the corner, then a half-thickness lip behind the panel end (panel has a matching rabbet)
    band = outline.buffer(CORNER_OUT).difference(outline.buffer(-X_IN)).intersection(shapely.box(-1, 30, 30, PANEL_Z[0] - 0.2))
    tipband = band.intersection(shapely.box(-1, 33, 30, 41))
    corner = unary_union([band, shapely.convex_hull(unary_union([tipf, tipband, Point(21.6, 28.9).buffer(0.6)])),
                          shapely.box(X_LAP, PANEL_Z[0] - 0.4, X_IN + 0.01, PANEL_Z[0] + LAP),
                          # v3 (Steve): fill the air space inside the corner curve, inner face runs diagonally from the
                          # wing tip to the rail
                          Polygon([(19.2, 40.5), (PANEL_X0, 40.5), (PANEL_X0, PANEL_Z[0] - 0.2), (X_LAP, PANEL_Z[0] - 0.2),
                                   (X_LAP, PANEL_Z[0] + LAP)]),   # v6: inner diagonal now from the v6 fill
                          # v6 (Steve): no gap between corner and pad; the inner face carries straight on along the
                          # wall's inner line (32,24.4)-(18.1,40.8) to the pad's inner face, then down the pad
                          Polygon([(32.0, 24.4), (26.0, 31.6), (X_IN + PAD_W, 47.4), (X_IN + PAD_W, F.M3[0][1] - PAD_HALF + PAD_R + 1),
                                   (X_IN, F.M3[0][1] - PAD_HALF + PAD_R + 1), (X_IN, 38.0), (17.0, 33.0), (22.0, 28.0)])])
    corner = corner.difference(INNER_CUT)            # v6: nothing past the wall's inner line
    corner = unary_union([corner, shapely.affinity.scale(corner, 1, -1, origin=(0, 98))]).intersection(outline.buffer(CORNER_OUT))
    m = m + yext(corner.buffer(0.01), 0, H)
    for x, z in (F.M3[0], F.M3[2]):
        lo, hi = (z - PAD_HALF, z + PAD_IN) if z < 98 else (z - PAD_IN, z + PAD_HALF)
        pad = shapely.box(X_IN - PAD_R, lo, X_IN + PAD_W, hi).buffer(-PAD_R).buffer(PAD_R, quad_segs=12)
        pad = pad.intersection(shapely.box(X_IN, 0, 100, 200))       # flat outer face against the panel
        m = m + yext(pad, 0, H)
    for x, z in (F.M3[0], F.M3[2]):
        m = m - ycyl(x, z, F.M3_HOLE / 2, -1, H + 1)
        dz = -SCREW_DZ if z < 98 else SCREW_DZ
        for sy in SCREW_YS:
            m = m - xcyl(X_IN - 1, X_IN + PAD_W + 1, sy, z + dz, HOLE / 2)
            r = NUT_AF / 3 ** 0.5        # hex pocket from the pad's inner face, vertex up (self-supporting when printed standing)
            m = m - mf.Manifold.cylinder(NUT_D + 1, r, r, 6).rotate([0, 0, 30]).rotate([0, 90, 0]).translate([X_IN + PAD_W - NUT_D, sy, z + dz])
    return m

def side_panel():
    """left panel in the plate frame (same part on all four sides: turn it round). Outer face X = PANEL_X0."""
    z0, z1 = PANEL_Z
    m = mf.Manifold.cube([PANEL_T, H, z1 - z0]).translate([PANEL_X0, 0, z0])
    # louvres in the long middle window between the pads, like the old side walls
    zA, zB = F.M3[0][1] + PAD_IN + 3, F.M3[2][1] - PAD_IN - 3     # v3: bigger vent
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
        s = cs.extrude(10)                                   # local (z, y, x)
        v = s.to_mesh().vert_properties[:, :3]
        t = trimesh.Trimesh(np.c_[v[:, 2] + PANEL_X0 - 2, v[:, 1], v[:, 0]], s.to_mesh().tri_verts)
        trimesh.repair.fix_normals(t)
        m = m - tm2m(t)
    for zl in (z0 - 1, z1 - LAP - 0.3):      # v2: rabbet on the inner half of each end for the frame's corner lip (+0.3)
        m = m - mf.Manifold.cube([PANEL_T, H + 2, LAP + 1.3]).translate([X_LAP - 0.1, -1, zl])
    for x, z in (F.M3[0], F.M3[2]):
        dz = -SCREW_DZ if z < 98 else SCREW_DZ
        for sy in SCREW_YS:
            m = m - xcyl(PANEL_X0 - 1, X_IN + 1, sy, z + dz, HOLE / 2)
            # 90 deg countersink on the outer face for M3 flat heads
            m = m - xcyl(PANEL_X0 - 0.01, PANEL_X0 + CSK_D / 2 - HOLE / 2, sy, z + dz, CSK_D / 2, HOLE / 2)
    return m

def build(front_stl, back_stl, outline):
    fw = tm2m(trimesh.load(front_stl, force='mesh'))
    bw = turn(tm2m(trimesh.load(back_stl, force='mesh')))
    ls = left_side(outline)
    return fw + bw + ls + mirror_x(ls)

if __name__ == '__main__':
    VER = {'frame_level1': 'v6', 'frame_level2': 'v7'}   # v7: level-2 eyes v2 (wider diffuser, Jewel inside the cup)
    out = sys.argv[1]
    outline = bp.load_outline('base_outline.json')[0]
    for name, f, b in (('frame_level1', 'wall_camera_installed.stl', 'lower_back_wall_installed.stl'),
                       ('frame_level2', 'wall_eyes_installed.stl', 'wall_installed.stl')):
        m = build(f, b, outline)
        print(name, 'parts', len(m.decompose()), np.round(m.bounding_box(), 1))
        m2tm(m).export(f'{out}/{name}_installed.stl')
        p = m.rotate([90, 0, 0]); bb = p.bounding_box()
        m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(f'{out}/{name}_{VER[name]}.stl')
    sp = side_panel()
    print('panel parts', len(sp.decompose()), np.round(sp.bounding_box(), 1))
    m2tm(sp).export(f'{out}/side_panel_installed.stl')
    p = sp.rotate([0, -90, 0]); bb = p.bounding_box()            # print lying on its outer face
    m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(f'{out}/side_panel_v3.stl')
