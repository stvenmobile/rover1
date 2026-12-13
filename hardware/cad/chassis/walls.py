"""
rover1 sandwich frame walls (Steve, 2026-12-06). Plate frame: X across, Y up from the plate top, Z front/back.
- wall (front/back, 3 plain + 1 camera): the old wall's plan outline (wall_template.stl, 4 mm panel along the front
  edge with angled ends round the corners), flat top and bottom, WALL_H tall, with a round boss at each bend
  carrying the 8 mm rod (8.4 hole). The old lugs/columns are gone. Built as the FRONT wall; the back wall is the
  same part turned round.
- camera wall: same, plus the camera-mount holes, ribbon slot and window taken from
  mask_RaspberryPiCameraV2_tilt.stl.
- side wall: decorative panel along each side on two M3 rods, diagonal slats (3 mm slots: air through, cables
  in), not touching the front/back walls.
Run: python3 walls.py <outdir> <wall_template.stl> <mask_RaspberryPiCameraV2_tilt.stl>
"""
import sys, os, numpy as np, trimesh, shapely
from shapely.geometry import Polygon, Point, LineString
from shapely.ops import unary_union
import manifold3d as mf
import coords as F

BOSS_R = 7.0
FILLET_R = 3.0                        # boss-to-wall fillets (inside)
MASK_X, MASK_Z = 176.85, 45.55        # mask frame -> plate frame: turned 180 deg about Y: X = 176.85 - mX, Z = 45.55 - mZ
# (checked: the camera, 14.3 mm right of centre seen from the front, then sits over the ribbon slot)
SIDE_Z = (52.0, 144.0)                # side wall extent along Z (rods at 65 / 131)
SIDE_T = 4.0                          # side panel thickness (outer face 0.5 in from the plate edge)
SIDE_BOSS_R = 7.0                     # v3 (Steve): full round column round each rod, panel centred on the rods; r7 = flush with the plate edge
SLAT_W, SLAT_PITCH, SLAT_ANG, BORDER = 3.0, 7.0, 45.0, 6.0

def m2tm(m):
    mm = m.to_mesh(); return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)
def tm2m(t): return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))
def extrude(poly, y0, y1):
    polys = getattr(poly, 'geoms', [poly]); loops = []
    for p in polys:
        loops.append([(x, -z) for x, z in list(p.exterior.coords)[:-1]])
        loops += [[(x, -z) for x, z in list(i.coords)[:-1]] for i in p.interiors]
    return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])
def ycyl(x, z, r, y0, y1): return mf.Manifold.cylinder(y1 - y0, r, r, 64).rotate([-90, 0, 0]).translate([x, y0, z])

def mask_to_plate(t):
    t = t.copy()
    M = np.eye(4); M[0, 0] = -1; M[0, 3] = MASK_X; M[2, 2] = -1; M[2, 3] = MASK_Z
    t.apply_transform(M)               # proper rotation (no mirror)
    return t

def wall_plan(mask):
    s = mask.section([0, 1, 0], [0, 25.0, 0])
    polys = [Polygon(e[:, [0, 2]]) for e in s.discrete]
    return unary_union(polys)

def front_wall(mask_plate, outline):
    plan = wall_plan(mask_plate)
    bosses = [Point(x, z).buffer(BOSS_R, quad_segs=24) for x, z in F.ROD8 if z < 98]
    plan = unary_union([plan] + bosses)
    # v2 (Steve): fillets where each rod boss meets the inside of the wall (both sides of each boss), FILLET_R,
    # only near the bosses so the rest of the wall outline is untouched
    closed = plan.buffer(FILLET_R, quad_segs=24).buffer(-FILLET_R, quad_segs=24)
    near = unary_union([Point(x, z).buffer(BOSS_R + FILLET_R + 2) for x, z in F.ROD8 if z < 98])
    plan = unary_union([plan, closed.difference(plan).intersection(near)]).buffer(0.01).buffer(-0.01)
    plan = plan.intersection(outline.buffer(0.6))                       # nothing past the plate edge
    w = extrude(plan, 0, F.WALL_H)
    for x, z in F.ROD8:
        if z < 98:
            w = w - ycyl(x, z, F.ROD_HOLE / 2, -1, F.WALL_H + 1)
    return w

def side_wall():
    """left side wall (X=0 side); the right one is the mirror"""
    z0, z1 = SIDE_Z
    x0 = F.M3[0][0] - SIDE_T / 2; x1 = x0 + SIDE_T   # v3: panel centred on the M3 rods (prints standing on its bottom edge)
    w = mf.Manifold.cube([SIDE_T, F.WALL_H, z1 - z0]).translate([x0, 0, z0])
    for x, z in F.M3[::2][:1] + [F.M3[2]]:
        w = w + ycyl(x, z, SIDE_BOSS_R, 0, F.WALL_H)     # full round column (symmetric: same part on both sides)
    # diagonal slats: parallel slots through the panel inside a border, clear of the bosses
    win = shapely.box(z0 + BORDER, BORDER, z1 - BORDER, F.WALL_H - BORDER)      # (z, y) in the panel plane
    for x, z in (F.M3[0], F.M3[2]):
        win = win.difference(Point(z, F.WALL_H / 2).buffer(0).buffer(0))
        win = win.difference(shapely.box(z - SIDE_BOSS_R - BORDER / 2, 0, z + SIDE_BOSS_R + BORDER / 2, F.WALL_H))
    slots = []
    a = np.radians(SLAT_ANG); d = np.array([np.cos(a), np.sin(a)])
    n = np.array([-d[1], d[0]])
    for k in range(-40, 40):
        c = np.array([(z0 + z1) / 2, F.WALL_H / 2]) + n * k * SLAT_PITCH
        ln = LineString([c - d * 200, c + d * 200]).buffer(SLAT_W / 2, cap_style=2)
        sl = ln.intersection(win)
        if not sl.is_empty and sl.area > 4:
            slots.append(sl)
    cut = unary_union(slots).buffer(-0.6).buffer(0.6)
    if not cut.is_empty:
        polys = getattr(cut, 'geoms', [cut])
        for p in polys:
            loops = [list(p.exterior.coords)[:-1]]
            cs = mf.CrossSection(loops, mf.FillRule.EvenOdd)           # (z, y) -> extrude along x
            s = cs.extrude(14).rotate([0, -90, 0])                      # local (z,y,x) -> world
            # map: after rotate([0,-90,0]) local x->z? build explicitly instead
            v = cs.extrude(14).to_mesh().vert_properties[:, :3]
            tri = cs.extrude(14).to_mesh().tri_verts
            tt = trimesh.Trimesh(np.c_[v[:, 2] + x0 - 1, v[:, 1], v[:, 0]], tri)   # through the whole panel
            trimesh.repair.fix_normals(tt)
            w = w - tm2m(tt)
    for x, z in (F.M3[0], F.M3[2]):
        w = w - ycyl(x, z, F.M3_HOLE / 2, -1, F.WALL_H + 1)
    return w

def side_wall_level(level):
    """level 1 side walls stand over the base's M3 insert bosses: recess in the bottom"""
    w = side_wall()
    if level == 1 and F.M3_BOSS_H > 0:
        # Steve: open notches at the bottom of both ends, from the end past the boss (no bridging when printed)
        r = F.M3_BOSS_D / 2 + 0.4
        z0, z1 = SIDE_Z
        for zlo, zhi in ((z0 - 1, F.M3[0][1] + r), (F.M3[2][1] - r, z1 + 1)):
            w = w - mf.Manifold.cube([30, F.M3_BOSS_H + 0.3 + 1, zhi - zlo]).translate([-15, -1, zlo])
    return w

def camera_features(camera_plate, z=9.8):
    """the camera wall's openings: holes in its panel section, as (x, y) polygons in the front view"""
    sec = camera_plate.section([0, 0, 1], [0, 0, z])
    polys = sorted((Polygon(e[:, [0, 1]]) for e in sec.discrete), key=lambda p: -p.area)
    return [p for p in polys[1:] if p.area < 600 and p.bounds[1] > 6]      # skip the outline and the old tab notches

def punch(w, polys):
    for p in polys:
        loops = [[(x, y) for x, y in list(p.exterior.coords)[:-1]]]
        w = w - mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(40).translate([0, 0, -10])
    return w

if __name__ == '__main__':
    out = sys.argv[1]
    sys.path.insert(0, '.')
    import base_plate as bp
    outline = bp.load_outline('base_outline.json')[0]
    mt = mask_to_plate(trimesh.load(sys.argv[2], force='mesh'))
    mc = mask_to_plate(trimesh.load(sys.argv[3], force='mesh'))
    fw = front_wall(mt, outline)
    print('wall parts', len(fw.decompose()), 'vol', round(fw.volume()), np.round(fw.bounding_box(), 1))
    feats = camera_features(mc)
    print('camera features', [(round(p.area, 1), np.round(p.bounds, 1).tolist()) for p in feats])
    cw = punch(fw, feats)
    sw = side_wall_level(2); sw1 = side_wall_level(1)
    print('side wall parts', len(sw.decompose()), len(sw1.decompose()), 'vol', round(sw.volume()))
    m2tm(sw1).export(os.path.join(out, 'side_wall_lower_installed.stl'))
    m2tm(fw).export(os.path.join(out, 'wall_installed.stl'))
    m2tm(cw).export(os.path.join(out, 'wall_camera_installed.stl'))
    m2tm(sw).export(os.path.join(out, 'side_wall_installed.stl'))
    # print orientation: flat bottom on the bed (already Y up from 0) -> rotate so Y is Z
    for m, name in ((fw, 'wall_v1.stl'), (cw, 'wall_camera_v1.stl')):
        p = m.rotate([90, 0, 0]); bb = p.bounding_box()
        m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(os.path.join(out, name))
    p = sw.rotate([90, 0, 0]); bb = p.bounding_box()            # side wall v3: standing on its bottom edge
    m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(os.path.join(out, 'side_wall_v1.stl'))
