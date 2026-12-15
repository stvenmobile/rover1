"""
rover1 front bumper v1: replaces the battery front gate. Screws onto the battery holder's two front ears (same M3
heat-set inserts as the gate) and closes the tunnel mouth; the power leads and balance plug stay in the space
between the tunnel mouth and the bumper and the leads run sideways, back along the tunnel and up through the
plate's front corner opening.

Frame = battery_holder.py's (X across, Y up with the plate underside at 0, front = low Z).
- Shell: a curved 3 mm wall swept along a plan-view curve that echoes the plate's front outline: straight across
  STANDOFF mm in front of the tunnel mouth, then wrapping back round both front corners to just outside the plate
  edge. Top edge flat (0.5 mm under the plate). The bottom edge is level all the way across at the bottoms of the
  motors (Steve), so the bumper never sets the ground clearance. Rounded bottom edge, chamfered top edge.
- Inside: a gate bar against the tunnel mouth (like the old gate: 10 mm high across the bottom, so the battery can't
  slide out) with a 45 deg ramp up to the shell, and the two screw bosses on the ear holes. Screw heads sit in
  counterbores in the bumper face.
- Print upside down (flat top edge on the bed), no supports.
Run: python3 front_bumper.py <outdir>   (needs battery_holder.py next to it)
v3 (Steve, 2026-12-08): raised "ROVER" (bumper_text.py), 1 mm proud, as a separate text STL in the same position
for a second colour (dark grey bumper, red letters).
v6 (Steve): smaller ROVER (8 mm) in a raised 48 x 17 licence-plate border.
v5: ROVER was mirrored (read from the front, the viewer's right is -X); fixed in bumper_text.py.
v7 (Steve): counterbores only head-deep (3.0 mm) so M3 socket heads sit flush; screws now M3x20.
v8 (Steve, 2026-12-13): a 3 mm top deck closes the open gap (seen from above) between the shell and the base plate's
front edge: it fills the shell's top edge back to the plate outline and tucks LID_TUCK mm under the plate edge (no
gap from above, the plate hides the joint), stopping LID_CLEAR short of the holder's mouth and ears. It sits under
the plate, so the bumper still slides straight off forwards. Prints on the bed with the top edge.
v9 (Steve, 2026-12-14): finger slot in the top deck, centred between the ears and open to the deck's back edge
(SLOT_W wide, from the shell's inner face back), so the balance-lead plug parked behind the bumper can be pulled up
for charging without taking the bumper off.
Slot cap v1 (Steve, 2026-12-15): front_bumper_cap_v1.stl, a plug that snaps into the finger slot (top flush with the
deck) and hides the balance plug. Two 1 mm spring legs hook 0.5 mm under the deck's underside at the slot's sides;
a small pry notch at its back edge. Print top face down, no supports.
v4 (Steve): bottom edge 10 mm below the lower screw heads (-45.5) and a 3.5 mm raised red stripe along the whole
bumper centred in that bottom 10 mm (part of the text STL).
"""
import sys, os, numpy as np, shapely
from shapely.geometry import Polygon
import manifold3d as mf, trimesh
import battery_holder as H          # v6 (flush front, ears 9 wide with 3.7 insert holes)

WALL = 3.0
STANDOFF = 12.0                # tunnel mouth -> inner face, in the middle: room for the balance plug + lead bend
Y_TOP = -0.5
WHEEL_R, MOTOR_R = 43.8, 18.5
AXLE_Y = H.FLOOR + WHEEL_R     # -41.2 with the 25 mm spacers
Y_BOT = AXLE_Y - MOTOR_R       # v1 (Steve): down to the bottoms of the motors (-59.7), same clearance as the motors
Y_BOT = -32.0 - 3.5 - 10.0      # v4 (Steve): 10 mm below the lower screw heads (counterbore edge -35.5) -> -45.5
Y_TIP = Y_BOT                  # level all the way across
FLAT_HALF = H.X1 + H.EAR_W - 90   # half width of the holder incl. ears (36.5): bottom stays at Y_BOT
RISE = 12.0                    # bottom edge rises to Y_TIP over this distance outside the holder
R_BOT, CH_TOP = 2.5, 1.2
GATE_H = 10.0                  # gate bar height (from the tunnel bottom)
EAR_X = (H.X0 - H.EAR_W / 2, H.X1 + H.EAR_W / 2)
EAR_Y = H.YB + H.EAR_H / 2
EAR_Y_TOP = -H.EAR_H / 2      # v2: top ears (holder v7)
BOSS_R = 4.5
SCREW_D, HEAD_D, HEAD_SEAT = 3.4, 7.0, 5.0    # v1-v6 head seat: material left under the head (screw M3x10/12)
HEAD_H = 3.0                   # v7 (Steve): counterbore only as deep as an M3 socket cap head (ISO 4762, k = 3.0),
                               # measured from the bumper face at each hole, so the heads sit flush. Screws M3x20.
ZF = H.Z_FRONT                 # tunnel mouth plane
LID_T = 3.0                    # v8: top deck thickness (Y_TOP - LID_T .. Y_TOP)
LID_TUCK = 2.0                 # v8: deck reaches this far under the plate edge (corner openings are 9 mm in)
LID_CLEAR = 0.4                # v8: gap to the holder's mouth/ears (Z 8)
SLOT_W, SLOT_R = 22.0, 3.0     # v9: finger / balance-plug slot in the deck (centred, open at the back)
CAP_CLEAR = 0.2               # cap: gap to the slot walls
CAP_LEG_T, CAP_LEG_W, CAP_LEG_L, CAP_HOOK = 1.0, 8.0, 9.0, 0.5   # spring legs: thickness, width, length below deck, hook
OUTLINE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'base_outline.json')

def path_pts():
    zf = ZF - STANDOFF - WALL  # outer face in the middle
    # right half control points (x, z), mirrored for the left
    c = [(90, zf), (112, zf), (124, zf + 0.6), (135, zf + 2.6), (145, zf + 7.0), (152, zf + 13.5),
         (156.5, zf + 22), (159, zf + 31), (160, zf + 40)]
    c = [(2 * 90 - x, z) for x, z in c[:0:-1]] + c
    c = np.array(c, float)
    # centripetal Catmull-Rom through the points
    out = []
    for i in range(len(c) - 1):
        p0 = c[max(i - 1, 0)]; p1 = c[i]; p2 = c[i + 1]; p3 = c[min(i + 2, len(c) - 1)]
        for t in np.linspace(0, 1, 24, endpoint=False):
            t2, t3 = t * t, t * t * t
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t3))
    out.append(c[-1])
    return np.array(out)

def bottom_y(x):
    d = abs(x - 90)
    if d <= FLAT_HALF:
        return Y_BOT
    s = min(1.0, (d - FLAT_HALF) / RISE)
    s = s * s * (3 - 2 * s)
    return Y_BOT + (Y_TIP - Y_BOT) * s

def profile(yb, n=8):
    """closed profile in (u, y): u=0 outer face, u=-WALL inner face; CCW"""
    pts = [(-WALL, Y_TOP), (-WALL, yb)]
    # rounded outer-bottom corner
    cx, cy = -R_BOT, yb + R_BOT
    for a in np.linspace(270, 360, n):
        pts.append((cx + R_BOT * np.cos(np.radians(a)), cy + R_BOT * np.sin(np.radians(a))))
    pts += [(0, Y_TOP - CH_TOP), (-CH_TOP, Y_TOP)]
    return np.array(pts)

def sweep():
    P = path_pts()
    T = np.gradient(P, axis=0); T /= np.linalg.norm(T, axis=1)[:, None]
    N = np.stack([T[:, 1], -T[:, 0]], 1)          # outward (front/sides)
    rings = []
    for p, nrm in zip(P, N):
        prof = profile(bottom_y(p[0]))
        rings.append(np.array([[p[0] + nrm[0] * u, y, p[1] + nrm[1] * u] for u, y in prof]))
    R = np.array(rings); m, k = R.shape[:2]
    V = R.reshape(-1, 3); F = []
    for i in range(m - 1):
        for j in range(k):
            a, b = i * k + j, i * k + (j + 1) % k
            c, d = a + k, b + k
            F += [[a, b, d], [a, d, c]]
    # caps
    c0 = len(V); c1 = c0 + 1
    V = np.vstack([V, R[0].mean(0), R[-1].mean(0)])
    for j in range(k):
        F.append([c0, (j + 1) % k, j])
        F.append([c1, (m - 1) * k + j, (m - 1) * k + (j + 1) % k])
    t = trimesh.Trimesh(V, np.array(F), process=True)
    trimesh.repair.fix_normals(t)
    assert t.is_watertight, 'sweep not watertight'
    return mf.Manifold(mf.Mesh(t.vertices.astype(np.float32), t.faces.astype(np.uint32))), P

def build():
    shell, P = sweep()
    # region in front of the mouth enclosed by the bumper's outer face (plan view)
    region = Polygon(list(map(tuple, P)) + [(P[-1][0], 60), (P[0][0], 60)]).buffer(-0.3)
    def ext(poly, y0, y1):
        loops = [[(x, -z) for x, z in list(poly.exterior.coords)[:-1]]]
        return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])
    xa, xb = EAR_X[0] - H.EAR_W / 2, EAR_X[1] + H.EAR_W / 2
    # gate bar: from the bumper back to the mouth plane, across the ears, GATE_H high, with a 45 deg ramp on top
    zb = ZF - STANDOFF - WALL - 2
    yb, yt = H.YB, H.YB + GATE_H
    # explicit: profile in (z, y) extruded along x
    pts = [(ZF, yb), (ZF, yt), (zb, yt + (ZF - zb)), (zb, yb)]
    cs = mf.CrossSection([[(y, z) for z, y in pts]], mf.FillRule.EvenOdd)
    bar = cs.extrude(xb - xa)                               # local (y, z, x)
    v = bar.to_mesh().vert_properties[:, :3]
    bt = trimesh.Trimesh(np.c_[v[:, 2] + xa, v[:, 0], v[:, 1]], bar.to_mesh().tri_verts)
    trimesh.repair.fix_normals(bt)
    bar = mf.Manifold(mf.Mesh(bt.vertices.astype(np.float32), bt.faces.astype(np.uint32)))
    bar = bar ^ ext(region, -100, 10)
    body = shell + bar
    # bottom of the bar must not hang below the shell's bottom: already Y_BOT across FLAT_HALF
    # v2 (Steve): top screw pair too: a solid boss from the shell back to the top ears (holder v7)
    for x in EAR_X:
        boss = mf.Manifold.cylinder(40, BOSS_R, BOSS_R, 48).translate([x, EAR_Y_TOP, ZF - 40])
        boss = boss + mf.Manifold.cube([2 * BOSS_R, Y_TOP - EAR_Y_TOP, 40]).translate([x - BOSS_R, EAR_Y_TOP, ZF - 40])  # D: flat to the top edge (bed side), no supports
        body = body + (boss ^ ext(region, -100, 10))
    # v8 (Steve): top deck from the shell back to (and LID_TUCK under) the plate's front edge
    import json
    plate = Polygon(json.load(open(OUTLINE))['outline'])
    holder = shapely.box(EAR_X[0] - H.EAR_W / 2 - LID_CLEAR, ZF - LID_CLEAR, EAR_X[1] + H.EAR_W / 2 + LID_CLEAR, 200)
    lid = region.buffer(-1.0).difference(plate.buffer(-LID_TUCK)).difference(holder)
    lid = lid.intersection(shapely.box(0, -50, 180, P[:, 1].max()))
    zin = ZF - STANDOFF                                   # shell inner face in the middle
    slot = shapely.box(90 - SLOT_W / 2, zin, 90 + SLOT_W / 2, ZF + 5)
    slot = slot.buffer(-SLOT_R).buffer(SLOT_R).union(shapely.box(90 - SLOT_W / 2, zin + SLOT_R, 90 + SLOT_W / 2, ZF + 5))
    lid = lid.difference(slot)                            # v9: finger slot for the balance plug
    lid = lid.buffer(-0.2).buffer(0.2)                   # drop slivers
    for g in getattr(lid, 'geoms', [lid]):
        if g.area > 1:
            body = body + ext(g, Y_TOP - LID_T, Y_TOP)
    for x in EAR_X:
        for y in (EAR_Y, EAR_Y_TOP):
            hole = mf.Manifold.cylinder(60, SCREW_D / 2, SCREW_D / 2, 48).translate([x, y, ZF - 50])
            zface = np.interp(x, P[:, 0], P[:, 1])     # outer face (min Z) at this hole
            # v7: counterbore floor HEAD_H behind the face (was ZF - HEAD_SEAT, 9.6 mm deep)
            head = mf.Manifold.cylinder(40, HEAD_D / 2, HEAD_D / 2, 48).translate([x, y, zface + HEAD_H - 40])
            body = body - hole - head
    return body

def cap():
    """v1 (Steve): snap-in cap for the finger slot, in installed position (top flush with the deck top)"""
    zin = ZF - STANDOFF
    x0, x1 = 90 - SLOT_W / 2 + CAP_CLEAR, 90 + SLOT_W / 2 - CAP_CLEAR
    z0, z1 = zin + CAP_CLEAR, ZF - LID_CLEAR - CAP_CLEAR
    r = SLOT_R - CAP_CLEAR
    top = shapely.box(x0, z0, x1, z1 + 5).buffer(-r).buffer(r).union(shapely.box(x0, z0 + r, x1, z1 + 5))
    top = top.intersection(shapely.box(0, -50, 180, z1))
    def ext(poly, y0, y1):
        loops = [[(x, -z) for x, z in list(poly.exterior.coords)[:-1]]]
        return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])
    yb = Y_TOP - LID_T                      # deck underside
    c = ext(top, yb, Y_TOP)
    zc = (z0 + z1) / 2
    for side in (-1, 1):
        xo = x1 if side > 0 else x0         # leg outer face flush with the cap side
        xi = xo - side * CAP_LEG_T
        leg = mf.Manifold.cube([CAP_LEG_T, CAP_LEG_L + 0.01, CAP_LEG_W]).translate([min(xo, xi), yb - CAP_LEG_L, zc - CAP_LEG_W / 2])
        # hook: catch face 0.2 under the deck underside, ramps back to the leg over 3 mm
        hk = CAP_HOOK + CAP_CLEAR
        yc = yb - 0.2
        prof = [(0, yc), (side * hk, yc), (side * hk, yc - 0.6), (0, yc - 3.6)]
        cs = mf.CrossSection([[(xo + dx, y) for dx, y in prof]], mf.FillRule.EvenOdd)
        if side < 0: cs = mf.CrossSection([[(xo + dx, y) for dx, y in prof[::-1]]], mf.FillRule.EvenOdd)
        hook = cs.extrude(CAP_LEG_W).translate([0, 0, zc - CAP_LEG_W / 2])
        c = c + leg + hook
    # pry notch in the back edge (top face)
    c = c - mf.Manifold.cube([6.0, 1.2, 1.2]).translate([90 - 3.0, Y_TOP - 1.2, z1 - 1.2])
    return c

def m2tm(m):
    mm = m.to_mesh(); return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)

if __name__ == '__main__':
    import bumper_text as T
    out = sys.argv[1]
    b = build()
    txt, _ = T.text_body()                 # v3 (Steve): raised ROVER lettering, a separate body for a second colour
    txt = txt + T.stripe_body(Y_BOT + 5.0)  # v4 (Steve): raised stripe all the way across the middle of the bottom 10 mm
    b = b - txt
    print('parts', len(b.decompose()), 'vol', round(b.volume()), 'bbox', np.round(b.bounding_box(), 1))
    m2tm(b).export(os.path.join(out, 'front_bumper_v9_installed.stl'))
    m2tm(txt).export(os.path.join(out, 'front_bumper_v9_text_installed.stl'))
    def bed(m):                            # top edge (Y_TOP) down on the bed; same shift for body and text
        return m.rotate([-90, 0, 0]).translate([0, 0, -b.rotate([-90, 0, 0]).bounding_box()[2]])
    m2tm(bed(b)).export(os.path.join(out, 'front_bumper_v9.stl'))
    m2tm(bed(txt)).export(os.path.join(out, 'front_bumper_v9_text.stl'))
    m2tm(bed(b + txt)).export(os.path.join(out, 'front_bumper_v9_one_colour.stl'))
    c = cap()
    print('cap parts', len(c.decompose()), 'vol', round(c.volume()), 'bbox', np.round(c.bounding_box(), 1),
          'overlap with bumper', round((c ^ b).volume(), 3))
    m2tm(c).export(os.path.join(out, 'front_bumper_cap_v1_installed.stl'))
    cb = c.rotate([-90, 0, 0])                 # top face down on the bed
    m2tm(cb.translate([0, 0, -cb.bounding_box()[2]])).export(os.path.join(out, 'front_bumper_cap_v1.stl'))
