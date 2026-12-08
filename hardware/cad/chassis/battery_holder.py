"""
rover1 battery holder + caster tower v6: one piece, screwed flush to the underside of the base plate.

Frame = base_plate.py's: X across (plate 0..180), Z front/back (plate 8..188, front = low Z, where the power-lead
corner openings are), Y up with the plate's underside at Y=0, so the holder hangs at Y < 0. Floor is at Y=-60
(Steve: plate underside 60 mm above the floor).

- Tunnel for a 3S LiPo 145 x 46 x 29: inside 147 x 49 x 32 (3 mm headroom over the battery for the mounting-screw
  heads), 3 mm walls, top (against the plate) and bottom. Open at the front: the battery slides in from the front,
  leads first out of the same end. Closed at the back. v6: front end flush with the plate's front edge (Z 8; v5 stuck
  out 11 mm); the caster disc now sits below the tunnel bottom, so the tunnel can reach back to Z 161.
- Mounting: 4 M3 through the tunnel top into the plate (screws from inside the tunnel, nuts on the plate top),
  reached through 10 mm tool holes in the tunnel bottom; plus 2 M3 at the tower flange on the plate's existing
  caster holes (72, 170) / (108, 170), with captive nut pockets under the flange.
- Vent slots in the top and bottom walls.
- Caster tower behind the tunnel: 26 mm column, 56 mm disc for a ball caster with 3 screws 30 mm apart
  (bolt circle 34.6 mm), nuts on the tower side of the disc, gussets between the screws.
- Front ears with M3 heat-set insert holes (3.7 mm) for the front bumper (front_bumper.py; v5 and earlier: a
  front gate bar). v6: caster tower LIFT (25) mm taller for the motor spacer blocks (floor 85 below the plate).

Run: python3 battery_holder.py <outdir>
"""
import sys, os, numpy as np, shapely
from shapely.geometry import Point
import manifold3d as mf
import trimesh

SEG = 64
CX = 90.0
LIFT = 25.0                       # v6 (Steve): motor spacer blocks lower the wheels by LIFT
FLOOR = -60.0 - LIFT
# battery tunnel
IN_W, IN_H, IN_L = 49.0, 32.0, 147.0   # v2: 32 high (3 mm over the battery for screw heads), outside 38
WALL = 3.0
Z_BACK_IN = 155.0                 # inside face of the back wall (v6, Steve: front end flush with the plate edge)
Z_FRONT = Z_BACK_IN - IN_L        # open front end (v6: 8.0 = flush with the plate's front edge; v5: -3)
Z_BACK_OUT = 161.0                # back wall (v6: was 150); the caster column starts at Z 162
X0, X1 = CX - IN_W / 2 - WALL, CX + IN_W / 2 + WALL
YB = -(IN_H + 2 * WALL)           # tunnel bottom face (-39)
HOLE = 3.4
TOP_SCREWS = [(80.0, 22.0), (100.0, 22.0), (80.0, 98.0), (100.0, 98.0)]
TOOL_D = 10.0
VENT_X = ((68.0, 77.0), (103.0, 112.0))
VENT_Z = ((32.0, 88.0), (108.0, 138.0))
# caster tower
TOWER_C = (CX, 175.0)             # column Z 162..188, plate holes (72|108, 170) just outside it
COL_R = 13.0
CASTER_H = 21.5                   # v2 (Steve): caster mount face 38.5 mm below the plate underside, floor at 60
DISC_R, DISC_T = 28.0, 4.0
BOLT_R = 30.0 / 3 ** 0.5          # 3 screws 30 mm apart -> bolt circle radius 17.32
BOLT_ANG = (90.0, 210.0, 330.0)   # one screw toward the back
FLANGE_T, FLANGE_R = 5.0, 24.0
FLANGE_HOLES = [(72.0, 170.0), (108.0, 170.0)]
NUT_AF, NUT_H = 5.5 + 0.35, 2.6
Z_MAX = 186.0                     # stay 2 mm inside the plate's back edge (188)
# front gate
EAR_W, EAR_H, EAR_L = 9.0, 12.0, 10.0   # v5: 9 wide (was 6) for M3 heat-set inserts
EAR_INSERT_D = 3.7                        # v5 (Steve): M3 heat-set inserts 4.3 mm OD -> 3.7 hole, full ear depth
GATE_H, GATE_T = 10.0, 3.0
EAR_FILLET = 4.0                          # v8: tab-to-tunnel fillet radius
EAR_SPANS = ((YB, YB + EAR_H), (-EAR_H, 0.0))   # v9: bottom and top tab (Y), 14 mm lead gap between

def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])

def ycyl(x, z, r, y0, y1, seg=SEG):
    return mf.Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])

def zcyl(x, y, r, z0, z1, seg=SEG):
    return mf.Manifold.cylinder(z1 - z0, r, r, seg).translate([x, y, z0])

def hex_y(x, z, y0, y1):
    r = NUT_AF / 3 ** 0.5
    return mf.Manifold.cylinder(y1 - y0, r, r, 6).rotate([-90, 0, 0]).translate([x, y0, z])

def hex_z(x, y, z0, z1):
    r = NUT_AF / 3 ** 0.5
    return mf.Manifold.cylinder(z1 - z0, r, r, 6).rotate([0, 0, 30]).translate([x, y, z0])

def extrude_xz(poly, y0, y1):
    loops = [[(x, -z) for x, z in list(poly.exterior.coords)[:-1]]]
    loops += [[(x, -z) for x, z in list(i.coords)[:-1]] for i in poly.interiors]
    return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])

def build():
    disc_bot = FLOOR + CASTER_H
    disc_top = disc_bot + DISC_T
    # --- tunnel ---
    outer = box(X0, X1, YB, 0, Z_FRONT, Z_BACK_OUT)
    inner = box(X0 + WALL, X1 - WALL, YB + WALL, -WALL, Z_FRONT - 1, Z_BACK_IN)
    body = outer
    # --- tower: flange against the plate, column, disc, gussets ---
    tz = TOWER_C[1]
    fl = Point(TOWER_C).buffer(FLANGE_R, quad_segs=16).union(
        shapely.box(X0, Z_BACK_OUT - 10, X1, tz)).intersection(shapely.box(0, 0, 180, Z_MAX))
    body = body + extrude_xz(fl, -FLANGE_T, 0)
    body = body + ycyl(TOWER_C[0], tz, COL_R, disc_top - 0.01, 0)
    disc = Point(TOWER_C).buffer(DISC_R, quad_segs=32)    # v3 (Steve): full circle, may extend past the plate's back edge
    body = body + extrude_xz(disc, disc_bot, disc_top)
    for a in (30.0, 150.0, 270.0):                 # gussets between the caster screws
        g_len, g_h = DISC_R - COL_R - 3.0, min(20.0, -disc_top - FLANGE_T - 2)   # v6: taller gussets
        tri = mf.CrossSection([[(0, 0), (g_len, 0), (0, g_h)]])
        g = tri.extrude(3.0).translate([0, 0, -1.5])          # profile in (r, y), thickness along z
        g = g.translate([COL_R - 0.5, disc_top - 0.01, 0])
        g = g.rotate([0, -a, 0]).translate([TOWER_C[0], 0, tz])
        body = body + g
    # web between the tunnel's back wall and the column, full tunnel height
    body = body + box(CX - 6, CX + 6, disc_top, 0, Z_BACK_OUT - 1, tz)
    # --- front gate ears ---
    for x0 in (X0 - EAR_W, X1):
        # v9 (Steve): back to top + bottom tabs per side (v7) - the gap lets the battery leads exit cleanly
        for y0, y1 in EAR_SPANS:
            body = body + box(x0, x0 + EAR_W, y0, y1, Z_FRONT, Z_FRONT + EAR_L)
    # concave fillet where each tab's back face meets the tunnel side wall (v8 idea, kept on all 4 tabs in v9)
    r = EAR_FILLET
    for xw, s in ((X0, -1), (X1, 1)):           # tunnel outer side face, tab on the outside (s = outward)
        for y0, y1 in EAR_SPANS:
            blk = box(min(xw, xw + s * r), max(xw, xw + s * r), y0, y1, Z_FRONT + EAR_L - 0.01, Z_FRONT + EAR_L + r)
            cyl = mf.Manifold.cylinder(y1 - y0 + 2, r, r, SEG).rotate([-90, 0, 0]).translate([xw + s * r, y0 - 1, Z_FRONT + EAR_L + r])
            body = body + (blk - cyl)
    body = body - inner          # after the tower, so the disc and gussets can't reach into the battery space
    # --- cuts ---
    cut = None
    def add(c):
        nonlocal cut
        cut = c if cut is None else cut + c
    for x, z in TOP_SCREWS:
        add(ycyl(x, z, HOLE / 2, -WALL - 1, 1))
        # v4 (Steve): 90 deg countersink on the tunnel side for M3 flat heads (ISO 10642, head 6.72), so the heads
        # sit flush and can't scratch the battery. Cone from 7.0 mm at the inside face down to the 3.4 hole.
        cs_d = 7.0
        cs_h = (cs_d - HOLE) / 2
        add(mf.Manifold.cylinder(cs_h + 0.01, cs_d / 2, HOLE / 2, SEG).rotate([-90, 0, 0]).translate([x, -WALL - 0.01, z]))
        add(ycyl(x, z, TOOL_D / 2, YB - 1, YB + WALL + 1))
    for x0, x1 in VENT_X:
        for z0, z1 in VENT_Z:
            slot = shapely.box(x0, z0, x1, z1).buffer(-2).buffer(2)
            add(extrude_xz(slot, -WALL - 1, 1))
            add(extrude_xz(slot, YB - 1, YB + WALL + 1))
    for x, z in FLANGE_HOLES:
        add(ycyl(x, z, HOLE / 2, -FLANGE_T - 1, 1))
        add(hex_y(x, z, -FLANGE_T - 1, -FLANGE_T + NUT_H))
    for a in BOLT_ANG:
        # angle measured in the XZ plane from +X, 90 = toward the back (+Z)
        x = TOWER_C[0] + BOLT_R * np.cos(np.radians(a)); z = tz + BOLT_R * np.sin(np.radians(a))
        add(ycyl(x, z, HOLE / 2, disc_bot - 1, disc_top + 1))
    ear_holes = [(X0 - EAR_W / 2, YB + EAR_H / 2), (X1 + EAR_W / 2, YB + EAR_H / 2),
                 (X0 - EAR_W / 2, -EAR_H / 2), (X1 + EAR_W / 2, -EAR_H / 2)]   # v7: + top pair (v9: top + bottom tabs again)
    for x, y in ear_holes:
        add(zcyl(x, y, EAR_INSERT_D / 2, Z_FRONT - 1, Z_FRONT + EAR_L + 1))   # insert pressed in from the gate face
    body = body - cut
    # --- gate ---
    gate = box(X0 - EAR_W, X1 + EAR_W, YB, YB + GATE_H, Z_FRONT - GATE_T, Z_FRONT)
    for x, y in ear_holes:
        gate = gate - zcyl(x, y, HOLE / 2, Z_FRONT - GATE_T - 1, Z_FRONT + 1)
    info = dict(tunnel_x=(X0, X1), tunnel_y=(YB, 0), tunnel_z=(Z_FRONT, Z_BACK_OUT), disc=(disc_bot, disc_top),
                floor_clearance_under_tunnel=round(YB - FLOOR, 1))
    return body, gate, info

def m2tm(m):
    mm = m.to_mesh()
    return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)

if __name__ == '__main__':
    out = sys.argv[1]
    body, gate, info = build()
    print(info, 'holder parts', len(body.decompose()), 'vol', round(body.volume()), 'gate vol', round(gate.volume()))
    # as installed (plate frame), and flipped for printing (plate face on the bed)
    m2tm(body).export(os.path.join(out, 'battery_holder_v9_installed.stl'))
    flip = body.rotate([180, 0, 0])              # turn over (not mirror), plate face down
    m2tm(flip.translate([0, -flip.bounding_box()[1], 0])).export(os.path.join(out, 'battery_holder_v9.stl'))
    # v6: no front gate any more, the front bumper (front_bumper.py) holds the battery in
