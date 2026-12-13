"""
rover1 base plate v16: one-piece replacement for the broken base, built in the same frame as
jetson_deck.py / lidar_plate.py so the posts and side walls line up with the layers above.

Frame: X across the rover (0..180, wheels outside X=0 and X=180), Y up (plate 0..7, tabs to 12),
Z front/back (plate 8..188). FRONT = low Z (assumed, see FRONT_LOW_Z).

What it takes from base_Motor_A.STL (the Weddell 2 half the layers were designed around):
  - the plate outline (A plus its mirror about X=90),
  - the 8 tab footprints and hole centres (4 post tabs at the corners, 4 wall tabs on the Z edges).
Everything else is new:
  - tabs are solid from the plate bottom to the tab top (12 mm instead of a 5 mm shelf on top of the plate),
    with filleted roots in plan and a ramp from the tab top down onto the plate,
  - JGB37 bracket holes (29 wide in X, 24 deep in Z) at all four corners, M3 nut traps in the top face,
  - ESP32 (Maker-ESP32-Pro) and buck-boost (ZK-SJVA-4X) holes for M4 standoffs, M4 nut traps underneath,
  - cable pass-throughs, zip-tie slot pairs, and wheel guard fences along both sides.

Run: python3 base_plate.py <outdir> base_outline.json [wall_template.stl]   (v16; older versions took base_Motor_A.STL)
Needs numpy, trimesh, manifold3d, shapely, networkx.
"""
import sys, os, numpy as np, trimesh, shapely
from shapely.geometry import Polygon, Point
from shapely.ops import unary_union
import manifold3d as mf
import coords as F   # v16: sandwich frame layout (8 mm rods + M3 side rods)

T = 7.0            # plate thickness (same as the original, keeps the tab tops and post heights unchanged)
TAB_TOP = 12.0     # top of the post / wall tabs (same as the original)
SEG = 48
CX = 90.0
HOLE_M3 = 3.3      # M3 clearance
NUT_AF = 5.5 + 0.4 # M3 nut across flats + print clearance
NUT_H = 2.8
NUT_TRAPS = False  # v10 (Steve): no hex nut pockets anywhere, plain through holes only
TAB_FILLET = 5.0   # plan-view fillet where a tab meets the plate edge
RAMP = 6.0         # ramp from tab top (Y=12) down to the plate top, this far round the tab

# ---- JGB37 brackets (on the underside, screws up through the plate, nuts in traps on top) ----
# Steve 2026-12-04: outer holes 10 mm in from the side edge, nearest hole ~41 mm from the end edge.
# Holes at all four corners so the plate is symmetric front/back (only the board holes differ).
# v11 (Steve): turned 90 deg so the motor shafts point to the sides: 24 across (X), 29 front/back (Z)
# v14 (Steve): positions copied from motorPlate-dual.stl (same frame): columns X 10 / 34, rows Z 50 / 80 and
# 115 / 145, i.e. 24 x 30 rectangles; the other side is the mirror about X=90 (146 / 170).
BR_W, BR_D = 24.0, 30.0       # hole rectangle: across (X), front/back (Z)
BR_HOLE = 3.4                 # v11 (Steve): +0.2 for easier screw insertion (was 3.2)
BR_X_OUT = 10.0               # X of the outer hole column, from the plate side edge
BR_Z_NEAR = 50.0              # Z of the hole row nearest the Z=8 end

# ---- boards on top: M4 standoffs, screws up from below, oversize holes + M4 nut traps underneath ----
# Steve 2026-12-04: centre (X, Z) and hole rectangle (dx, dz), centre to centre.
BOARD_HOLE = 4.6              # board holes are 4.7 (ESP32) and 4.0 (buck); a bit large in case of error
# v11 (Steve): captive M4 nut pockets back for the standoffs, from the bottom only. Standoff thread is 5 mm, so
# the pocket runs up to 2 mm below the top face: the nut sits against that ceiling and gets ~3 mm of thread.
NUT4_AF, NUT4_H = 7.0 + 0.3, T - 2.0
# v4 (Steve): long edges front to back, the two boards side by side (10 mm between the inner hole columns).
# Outer columns kept >= 8 mm from the bracket holes; the bracket feet may cover those M4 nut traps, which is
# fine because the nuts sit flush in the traps.
# v13 (Steve): ESP32 spacing +0.5 short side / +1.0 long side, same centre; buck moved out, outer holes 16 mm
# from the plate's side edge (X=180).
ESP32 = dict(c=(59.0, 98.0), dx=48.5, dz=72.7)      # Maker-ESP32-Pro, holes X 34.75..83.25
BUCK = dict(c=(180.0 - 16.0 - 41.4 / 2 - 14.0, 98.0), dx=41.4, dz=59.4)   # ZK-SJVA-4X; v16 (Steve): 14 mm toward the centre, holes X 108.6..150
# v13 (Steve): bosses on top for M4 x 5 mm heat-set inserts instead of through holes + nut pockets
BOSS_D, BOSS_H = 10.0, 4.0     # boss diameter, height above the plate top
# v15 (Steve): his inserts are 5.0 mm OD x 5 mm; 5.6 let them drop in. 4.3 = OD - 0.7 (usual heat-set interference)
INSERT_D, INSERT_DEPTH = 4.3, 6.5   # blind hole from the boss top (insert 5 mm + 1.5 mm for displaced plastic)
# caster: separate printed part (also holds the battery). v7 (Steve): two M3 holes 36 mm apart on the midline,
# 18 mm in from the back edge (Z=188; the front is low Z, where the power-lead openings are). Nuts on top.
CASTER_HOLES = [(CX - 18.0, 188.0 - 18.0), (CX + 18.0, 188.0 - 18.0)]
# v12: battery holder (battery_holder.py) screws through its tunnel top, nuts on the plate top
HOLDER_HOLES = [(80.0, 22.0), (100.0, 22.0), (80.0, 98.0), (100.0, 98.0)]

# ---- cable management ----
FENCES = False                 # v4 (Steve): no side fences
GUARD_H, GUARD_W = 12.0, 3.0   # fences along X=0 / X=180 beside the wheels, on top
GUARD_Z = (48.0, 148.0)        # between the post tabs, either end can carry the wheels
# mask template (front/back walls) placement: its holes (mask X 41.95/131.65, Z 42.05) on the wall tab holes
MASK_DX, MASK_Z0, MASK_ZH = 3.2, 3.5, 42.05
EDGE_WALL = 9.0                # corner openings: plate left between an opening and the outer edge (v6: 9, was 5)
CORNER_BOX = (18.0, 65.0, 39.5)   # v8: z1 below the bracket-hole keep-out, so the inner edge is straight   # x0, x1, z1 of the region searched for the front-left opening
CORNER_R = 4.0                 # corner rounding of the openings
TIE_W, TIE_L, TIE_GAP = 2.2, 4.5, 6.0    # zip-tie slot pairs (for ties up to 3.6 mm wide)
BR_ROWS = (50.0, 80.0, 115.0, 145.0)   # v14: from motorPlate-dual.stl

def tm2m(t):
    return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))

def m2tm(m):
    mm = m.to_mesh()
    return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)

def extrude(poly, y0, y1):
    """shapely polygon in (X, Z) -> solid between Y=y0 and Y=y1"""
    polys = getattr(poly, 'geoms', [poly])
    loops = []
    for p in polys:
        if p.is_empty:
            continue
        loops.append([(x, -z) for x, z in list(p.exterior.coords)[:-1]])
        loops += [[(x, -z) for x, z in list(i.coords)[:-1]] for i in p.interiors]
    cs = mf.CrossSection(loops, mf.FillRule.EvenOdd)
    # extrude along +Zl, then rotate so local Z -> world Y and local Y -> world -Z
    return cs.extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])

def ycyl(x, z, r, y0=-1, y1=TAB_TOP + 1, seg=SEG):
    return mf.Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])

def hexnut(x, z, y0, y1):
    r = NUT_AF / 3 ** 0.5
    return mf.Manifold.cylinder(y1 - y0, r, r, 6).rotate([-90, 0, 0]).translate([x, y0, z])

def stadium(x0, z0, x1, z1, w):
    return shapely.LineString([(x0, z0), (x1, z1)]).buffer(w / 2, quad_segs=8)

def mirror(p):
    return shapely.affinity.scale(p, -1, 1, origin=(CX, 0))

def section(mesh, y):
    s = mesh.section([0, 1, 0], [0, y, 0])
    return [Polygon(e[:, [0, 2]]) for e in s.discrete]

def from_original(stl):
    A = trimesh.load(stl)
    loops = section(A, 3.0)
    outer = Polygon(max(loops, key=lambda p: p.area).exterior)
    outline = unary_union([outer, mirror(outer)]).buffer(0.01).buffer(-0.01)
    outline = unary_union([Polygon(outline.exterior), shapely.box(80, 8, 100, 188)]).simplify(0.02)
    tl = section(A, 7.5)
    # v9 (Steve): the front/back wall tabs are back (they hold the mask templates); 4 post + 4 wall tabs
    tabs = [Polygon(p.exterior).simplify(0.02) for p in tl if 140 < p.area < 160]
    holes = [(p.centroid.x, p.centroid.y) for p in tl if p.area < 10 and p.centroid.x < 80]
    # the original tab geometry above the plate top (tapered, no ramp): the mask template wraps tightly round the
    # wall tabs and runs up to the post tabs, so nothing may grow above Y=T there
    Am = tm2m(A)
    Bv = A.vertices.copy(); Bv[:, 0] = 2 * CX - Bv[:, 0]
    Bm = tm2m(trimesh.Trimesh(Bv, A.faces[:, ::-1]))
    tops = [Am ^ extrude(t.buffer(0.4), T - 0.05, TAB_TOP + 1) for t in tabs]
    tops += [Bm ^ extrude(mirror(t).buffer(0.4), T - 0.05, TAB_TOP + 1) for t in tabs]
    tabs = tabs + [mirror(t) for t in tabs]
    holes = holes + [(2 * CX - x, z) for x, z in holes]
    return outline, tabs, holes, tops

MASK_KEEP = []
def mask_footprint(stl, clear=2.0):
    """footprint of the mask template's foot on the plate top, front and back, plus clearance"""
    M = trimesh.load(stl)
    polys = []
    for y in (0.3, 1.5, 3.0, 4.5):
        for e in M.section([0, 1, 0], [0, y, 0]).discrete:
            p = Polygon(np.c_[e[:, 0] + MASK_DX, MASK_Z0 + (MASK_ZH - e[:, 2])]).buffer(0)
            polys.append(p)
    f = unary_union(polys).buffer(clear)
    return [f, shapely.affinity.scale(f, 1, -1, origin=(0, 98.0))]

def rect4(c, dx, dz):
    return [(c[0] + sx * dx / 2, c[1] + sz * dz / 2) for sx in (-1, 1) for sz in (-1, 1)]

def load_outline(path):
    """v16: the plate outline is stored in base_outline.json (made once from base_Motor_A.STL), no STL needed"""
    import json
    return F.widen(Polygon(json.load(open(path))['outline'])), [], [], []   # v16: 4 mm wider each side

def build(src):
    outline, tabs, tab_holes, tab_tops = load_outline(src) if src.endswith('.json') else from_original(src)
    info = dict(tab_holes=[(round(x, 2), round(z, 2)) for x, z in tab_holes])
    # --- plate body with filleted tab roots (plan view) ---
    # v16 (Steve): no raised tabs any more, the plate is flat on both faces (sandwich frame)
    tabs = []; tab_tops = []; tab_holes = []
    body2d = unary_union([outline] + tabs)
    closed = body2d.buffer(TAB_FILLET).buffer(-TAB_FILLET)
    if tabs:
        near_tabs = unary_union([t.buffer(TAB_FILLET * 2) for t in tabs])
        body2d = unary_union([body2d, closed.intersection(near_tabs)])
    body2d = Polygon(body2d.exterior) if body2d.geom_type == 'Polygon' else body2d
    solid = extrude(body2d, 0, T)
    # --- tabs: v9 = original shape above the plate top; below it, the overhang is filled down to the plate
    #     bottom and the roots are filleted in plan (the mask templates sit on the plate top, nothing below) ---
    for t in tabs:
        solid = solid + extrude(t, 0, T)
    for top in tab_tops:
        solid = solid + top
    # --- wheel guard fences on top, along both sides ---
    for xs in ((0, 1) if FENCES else ()):
        z0, z1 = GUARD_Z
        x0 = 0.6 if xs == 0 else 180 - 0.6 - GUARD_W
        fence = shapely.box(x0, z0, x0 + GUARD_W, z1).intersection(body2d.buffer(-0.5))
        if not fence.is_empty:
            solid = solid + extrude(fence, T - 0.01, T + GUARD_H)
            # gussets every 15 mm on the inside of the fence
            for z in [z for z in np.arange(z0 + 4, z1 - 2, 8) if min(abs(z - bz) for bz in BR_ROWS) > 6]:
                gx = x0 + GUARD_W if xs == 0 else x0
                d = 1 if xs == 0 else -1
                tri = Polygon([(0, 0), (d * 7, 0), (0, GUARD_H - 2)])
                cs = mf.CrossSection([[(gx + p[0], T - 0.01 + p[1]) for p in list(tri.exterior.coords)[:-1]]], mf.FillRule.EvenOdd)
                g = cs.extrude(2.0).translate([0, 0, z - 1.0])   # XY profile, Z thickness
                solid = solid + g
    board_holes = []
    for b in (ESP32, BUCK):
        board_holes += rect4(b['c'], b['dx'], b['dz'])
    for x, z in board_holes:
        solid = solid + ycyl(x, z, BOSS_D / 2, T - 0.01, T + BOSS_H)
    for x, z in F.M3:                      # v16: side-rod insert bosses on top (height 0 = insert straight in the plate)
        if F.M3_BOSS_H > 0:
            solid = solid + ycyl(x, z, F.M3_BOSS_D / 2, T - 0.01, T + F.M3_BOSS_H)
    # --- cuts ---
    cut = None
    def add(c):
        nonlocal cut
        cut = c if cut is None else cut + c
    for x, z in tab_holes:
        add(ycyl(x, z, HOLE_M3 / 2))
    # v16: 8 mm rod pockets on top (M4 x 16 from below) and M3 side-rod holes
    for x, z in F.ROD8:
        add(ycyl(x, z, F.ROD_HOLE / 2, T - F.ROD_POCKET, T + 1))
        add(ycyl(x, z, F.ROD_SCREW / 2))
    for x, z in F.M3:
        if getattr(F, 'M3_THROUGH', False):     # v17: through hole + flush hex pocket on top for the upper nut
            add(ycyl(x, z, F.M3_HOLE / 2))
            r = F.M3_NUT_AF / 3 ** 0.5
            add(mf.Manifold.cylinder(F.M3_NUT_DEPTH + 1, r, r, 6).rotate([-90, 0, 0]).translate([x, T - F.M3_NUT_DEPTH, z]))
        else:                                   # v16: blind M3 insert hole from the boss top (boss added above)
            add(ycyl(x, z, F.M3_INSERT_D / 2, T + F.M3_BOSS_H - F.M3_INSERT_DEPTH, T + F.M3_BOSS_H + 1))
    for x, z in board_holes:
        add(ycyl(x, z, INSERT_D / 2, T + BOSS_H - INSERT_DEPTH, T + BOSS_H + 1))
    br = []
    for side in (0, 1):
        xo = BR_X_OUT if side == 0 else 180 - BR_X_OUT
        xi = xo + BR_W if side == 0 else xo - BR_W
        for x in (xo, xi):
            for z in BR_ROWS:
                br.append((x, z))
                add(ycyl(x, z, BR_HOLE / 2, seg=64))
                if NUT_TRAPS: add(hexnut(x, z, T - NUT_H, TAB_TOP + 1))   # nut on top (also through a tab ramp), bracket below
    # cable pass-throughs (motor + encoder leads come up beside the ESP32, well inside the wheels)
    slots2d = [
        stadium(26, 101, 40, 101, 9), stadium(140, 101, 154, 101, 9),      # motor/encoder leads up
    ]
    for x, z in HOLDER_HOLES:
        add(ycyl(x, z, HOLE_M3 / 2))
    for x, z in CASTER_HOLES:
        add(ycyl(x, z, HOLE_M3 / 2))
        if NUT_TRAPS: add(hexnut(x, z, T - NUT_H, T + 1))
    # v5 (Steve): an opening in each corner, its outer side following the plate outline (EDGE_WALL in from
    # the edge), kept clear of the post tab, bracket holes and board holes. The front two take the power leads.
    keep_out = unary_union([t.buffer(5.0) for t in tabs] + MASK_KEEP
                           + [Point(x, z).buffer(8.0) for x, z in F.ROD8]
                           + [Point(x, z).buffer(NUT_AF / 3 ** 0.5 + 5.0) for x, z in br]
                           + [Point(x, z).buffer(NUT4_AF / 3 ** 0.5 + 3.0) for x, z in board_holes])
    corner = shapely.box(CORNER_BOX[0], 8, CORNER_BOX[1], CORNER_BOX[2])
    corners = []
    for sx in (False, True):
        for sz in (False, True):
            c = corner
            if sx: c = mirror(c)
            if sz: c = shapely.affinity.scale(c, 1, -1, origin=(0, 98.0))
            o = c.intersection(body2d.buffer(-EDGE_WALL)).difference(keep_out)
            o = o.buffer(-CORNER_R).buffer(CORNER_R)
            if o.geom_type != 'Polygon':
                o = max(o.geoms, key=lambda g: g.area)
            corners.append(o)
            slots2d.append(o)
    info['corner_openings'] = [(round(o.area), [round(v, 1) for v in o.bounds]) for o in corners]
    for s in slots2d:
        if s is not None:
            add(extrude(s, -1, T + 1))
    # zip-tie slot pairs: along both sides inboard of the fences, beside the boards and the pass-throughs
    ties = []
    for x in (22.0, 158.0):                # v16 (Steve): only the pairs between the bracket outlines stay
        for z in (88.0, 111.0):            # (88 was 85: now clear of the front spacer, which ends at Z 85)
            ties.append((x, z, 'z'))
    for x, z in ():   # v12: the centre tie pairs are gone (under the battery holder)
        ties.append((x, z, 'x'))
    for x, z, o in ties:
        for s in (-1, 1):
            if o == 'z':   # tie runs along Z (cable along Z): slots side by side in X
                p = shapely.box(x + s * TIE_GAP / 2 - TIE_W / 2, z - TIE_L / 2, x + s * TIE_GAP / 2 + TIE_W / 2, z + TIE_L / 2)
            else:
                p = shapely.box(x - TIE_L / 2, z + s * TIE_GAP / 2 - TIE_W / 2, x + TIE_L / 2, z + s * TIE_GAP / 2 + TIE_W / 2)
            add(extrude(p, -1, T + 1))
    solid = solid - cut
    parts = sorted(solid.decompose(), key=lambda m: -m.volume())
    info.update(brackets=br, boards=board_holes, dropped=[round(m.volume(), 2) for m in parts[1:]])
    return parts[0], info, dict(outline=outline, tabs=tabs, body2d=body2d)

if __name__ == '__main__':
    out = sys.argv[1]
    if len(sys.argv) > 3:
        MASK_KEEP[:] = mask_footprint(sys.argv[3])
    plate, info, _ = build(sys.argv[2])
    print(info)
    print('genus', plate.genus(), 'volume', round(plate.volume(), 1), 'bbox', plate.bounding_box())
    m2tm(plate).export(os.path.join(out, 'deck_base_plate_v17.stl'))
