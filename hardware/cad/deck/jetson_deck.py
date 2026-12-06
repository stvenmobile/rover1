"""
rover1 top deck: the two Weddell 2 'base_RplidarA1' half-plates merged into one printable part, with an
NVIDIA Jetson Orin Nano Developer Kit (P3768 carrier) mounted flat on it, no standoffs.

Deck coordinates = the original STL's: X across the rover (0..180, sides at X=0 and X=180),
Y = thickness (plate 0..7, corner posts up to 12), Z = front/back (8..188).
The halves join where their tabs overlap: B is turned 180 deg about Y and placed at X' = 180 - X.

Jetson (from hardware/vitamins/P3766-P3768SKU4-P3767ENVELOPE.stp): carrier 100 x 79 x 1.6, M2.5 holes on an
86 x 58 rectangle, I/O jacks along one 100 mm edge, bottom-side parts hang up to 4.9 mm below the PCB.
v5: the deck top is flat; the board stands on four 5.4 mm round bosses (PCB bottom at Y=12.4), a cross-braced
opening sits under it, and low 45-degree walls run along the edges between the corner bosses.
Run: python3 jetson_deck.py <outdir> <base_A.stl> <base_B.stl> [jetson_parts.stl]
"""
import sys, os, pickle, numpy as np, trimesh
import manifold3d as mf

T = 7.0                      # plate thickness (lap halves 0..3.5 and 3.5..7)
SEG = 64
IO_SIDE = +1                 # +1: jacks face the X=180 side, -1: the X=0 side
CX, CZ = 105.0, 98.0         # board centre: v5 moved 15 mm toward the jack side (deck centre is X=90)
HOLE_D = 2.8                 # M2.5 clearance (unused since v8)
INSERTS = {'m25': 3.2, 'm3': 3.7}   # heat-set insert hole diameters (M3: Steve's 4.3 mm OD inserts, 3.7 hole)
INSERT_D = INSERTS[os.environ.get('INSERT', 'm25')]
INSERT_DEPTH = 6.5           # blind, from the boss top (12.4) down to 5.9
OPEN_INSET = 10.0            # through-opening edge this far inside the mounting-hole rectangle
CROSS_W = 8.0                # width of the cross brace bars in the opening
PAD_R = 3.6                  # round boss at each mounting hole (nearest underside part: 4.1 mm from a hole centre)
PAD_H = 5.4                  # boss height above the deck top: 4.9 mm underside parts + 0.5 clearance
WALL_H, WALL_TOP = 5.0, 3.0  # edge walls: same height as the corner bosses (top at Y=12), 3 mm flat top
SIDE_WALL_Z = (40.0, 156.0)  # side walls run between the side bosses (blocks at Z 27.7-43.6 / 152.4-168.3)
BOSS_HOLE_D = 3.1            # corner-boss holes (original, re-drilled after the v6 fill)
BOSS_FILL = [((38, 60, -1, 17), (45.15, 3.5)), ((120, 142, -1, 17), (134.85, 3.5)),
             ((38, 60, 179, 197), (45.15, 192.5)), ((120, 142, 179, 197), (134.85, 192.5)),
             ((-1, 18, 26, 52), (8.45, 32.05)), ((-1, 18, 144, 170), (8.45, 163.95)),
             ((162, 181, 26, 52), (171.55, 32.05)), ((162, 181, 144, 170), (171.55, 163.95))]
END_WALL_X = (46.0, 134.0)   # front/back walls run between the front/back bosses (blocks at X 40-50 / 130-140)
ANT_D = 6.6                  # (RP-)SMA bulkhead, 1/4-36 thread
ANT_CB_D, ANT_WALL = 12.0, 3.0   # counterbore from below so the bulkhead thread sees a 3 mm wall
NUT_R = (5.0 + 0.35) / 3 ** 0.5  # M2.5 nut trap, circumradius
NUT_H = 2.4
CLR = 0.5                    # clearance round underside parts

def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])

def ycyl(x, z, r, y0=-1, y1=T + 1):
    # cylinder along Y
    return mf.Manifold.cylinder(y1 - y0, r, r, SEG).rotate([-90, 0, 0]).translate([x, y0, z])

def slot(x0, x1, z0, z1, y0=-1, y1=T + 1):
    # rounded slot (stadium) in the XZ plane
    r = min(x1 - x0, z1 - z0) / 2
    if x1 - x0 >= z1 - z0:
        return box(x0 + r, x1 - r, y0, y1, z0, z1) + ycyl(x0 + r, z0 + r, r, y0, y1) + ycyl(x1 - r, z0 + r, r, y0, y1)
    return box(x0, x1, y0, y1, z0 + r, z1 - r) + ycyl(x0 + r, z0 + r, r, y0, y1) + ycyl(x0 + r, z1 - r, r, y0, y1)

def rrect(x0, x1, z0, z1, r, y0=-1, y1=T + 1):
    return (box(x0 + r, x1 - r, y0, y1, z0, z1) + box(x0, x1, y0, y1, z0 + r, z1 - r)
            + ycyl(x0 + r, z0 + r, r, y0, y1) + ycyl(x1 - r, z0 + r, r, y0, y1)
            + ycyl(x0 + r, z1 - r, r, y0, y1) + ycyl(x1 - r, z1 - r, r, y0, y1))

def hexnut(x, z):
    # M2.5 hex nut trap from the underside (Y=0): 5 mm across flats + clearance
    return mf.Manifold.cylinder(NUT_H + 1, NUT_R, NUT_R, 6).rotate([-90, 0, 0]).translate([x, -1, z])

def tm2m(t):
    return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))

def m2tm(m):
    mm = m.to_mesh()
    return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)

# ---- Jetson board coords (bx, by, bz) -> deck (X, Y, Z) ----
# board: bx -4..96 along the I/O edge, by -17 (I/O edge) .. 62, bz 0 = PCB bottom. Holes (0|86, 0|58).
def b2d(bx, by):
    X = CX + IO_SIDE * (22.5 - by)      # board centre by=22.5 on deck centre; I/O edge toward IO_SIDE
    Z = CZ + (bx - 46.0)                # board centre bx=46 on deck centre
    return X, Z

HOLES_B = [(0, 0), (86, 0), (0, 58), (86, 58)]

def build(fa, fb, parts_stl=None):
    A = trimesh.load(fa); B = trimesh.load(fb)
    Bv = B.vertices.copy(); Bv[:, 0] = 180.0 - Bv[:, 0]; Bv[:, 2] = 196.0 - Bv[:, 2]
    deck = tm2m(A) + tm2m(trimesh.Trimesh(Bv, B.faces))
    # 1. close the joint line and the four big lightening windows (they would merge with the Jetson window)
    deck = deck + box(87, 93, 0, T, 8, 188)
    for x0, x1 in ((12.5, 57.0), (123.0, 167.5)):
        for z0, z1 in ((67.5, 91.5), (104.5, 128.5)):
            deck = deck + box(x0, x1, 0, T, z0, z1)
    # v2: the plate under the board is mostly solid now, so also fill the lidar holes and the tab screw holes
    for X, Z in ((62, 63), (118, 63), (70, 133), (110, 133)):
        deck = deck + ycyl(X, Z, 3.0, 0, T)
    for z0, z1 in ((42.0, 53.0), (143.0, 154.0)):
        deck = deck + box(76.0, 104.0, 0, T, z0, z1)
    # 2. v2 (Steve, 2026-11-28): the through-opening stays at least OPEN_INSET inside the mounting-hole
    #    rectangle, with a cross brace across it. Elsewhere under the board the plate stays solid and is
    #    recessed from the top only where a part on the board's underside hangs down.
    hx = sorted(b2d(0, by)[0] for by in (0, 58)); hz = sorted(b2d(bx, 0)[1] for bx in (0, 86))
    ox = (hx[0] + OPEN_INSET, hx[1] - OPEN_INSET); oz = (hz[0] + OPEN_INSET, hz[1] - OPEN_INSET)
    opening = rrect(ox[0], ox[1], oz[0], oz[1], 3.0)
    cx, cz = (ox[0] + ox[1]) / 2, (oz[0] + oz[1]) / 2
    cross = box(cx - CROSS_W / 2, cx + CROSS_W / 2, -2, T + 2, oz[0] - 1, oz[1] + 1) + \
            box(ox[0] - 1, ox[1] + 1, -2, T + 2, cz - CROSS_W / 2, cz + CROSS_W / 2)
    deck = deck - (opening - cross)
    # area that can hold underside parts (board + overhanging jacks + parts past the far edge)
    xs = sorted([b2d(0, -18.9)[0], b2d(0, 72.2)[0]]); zs = sorted([b2d(-5.7, 0)[1], b2d(97.7, 0)[1]])
    # v5 (Steve, 2026-12-05): no pockets - the deck top under the board stays flat. The board stands on four
    # round bosses PAD_H tall, so its lowest underside part (4.9 mm) clears the floor by CLR.
    for bx, by in HOLES_B:
        X, Z = b2d(bx, by)
        deck = deck + ycyl(X, Z, PAD_R, 0, T + PAD_H)
    # low walls along the edges, continuing the 45 deg gussets of the corner bosses: vertical outer face at
    # the plate edge, WALL_TOP wide flat top level with the boss tops (Y=12), 45 deg slope down inboard.
    prof = [(0.0, 0.0), (WALL_TOP + WALL_H, 0.0), (WALL_TOP + WALL_H, T), (WALL_TOP, T + WALL_H), (0.0, T + WALL_H)]
    def wall_x(x_edge, inward, z0, z1):      # along Z at a side edge; inward = +1 (X=0 side) / -1 (X=180)
        cs = mf.CrossSection([[(x_edge + inward * u, v) for u, v in prof]], mf.FillRule.EvenOdd)
        return cs.extrude(z1 - z0).translate([0, 0, z0])
    def wall_z(z_edge, inward, x0, x1):      # along X at a front/back edge; local x = -Z, then rotate about Y
        cs = mf.CrossSection([[(-(z_edge + inward * u), v) for u, v in prof]], mf.FillRule.EvenOdd)
        return cs.extrude(x1 - x0).rotate([0, 90, 0]).translate([x0, 0, 0])
    walls = (wall_x(0.0, +1, *SIDE_WALL_Z) + wall_x(180.0, -1, *SIDE_WALL_Z)
             + wall_z(8.0, +1, *END_WALL_X) + wall_z(188.0, -1, *END_WALL_X))
    deck = deck + walls
    # v6 (Steve, 2026-12-05): fill the gaps where the walls meet the corner bosses. For each boss, take the
    # convex hull of everything above the plate top in a box round the boss and the end of its wall (it may
    # overhang the plate edge a little at Y=7, like the boss tabs do), and re-drill the boss hole.
    for (x0, x1, z0, z1), (hx, hz) in BOSS_FILL:
        region = deck ^ box(x0, x1, T + 0.01, T + WALL_H + 0.01, z0, z1)
        deck = deck + region.hull()
        deck = deck - ycyl(hx, hz, BOSS_HOLE_D / 2, -1, T + WALL_H + 1)
    for bx, by in HOLES_B:
        X, Z = b2d(bx, by)
        # v8: blind hole from the boss top for a heat-set insert
        deck = deck - ycyl(X, Z, INSERT_D / 2, T + PAD_H - INSERT_DEPTH, T + PAD_H + 1)
    # v7: shave off the two raised square pads (82-91 x 43-51, 89-98 x 145-153, 1 mm tall) that held the
    # screws joining the two original half-plates; the joint is solid now
    deck = deck - box(80, 92, T, T + 1.2, 41, 53) - box(88, 100, T, T + 1.2, 143, 155)
    # 4. cable pass-throughs / vents beside the board (replace the closed lightening windows)
    io_x = b2d(0, -17)[0]
    for x0, x1 in ((16.0, 36.0), (150.0, 166.0)):   # v5: right slot narrowed, clear of the moved board
        deck = deck - slot(x0, x1, 66.0, 130.0)
    # 5. two antenna bulkhead holes, on the side away from the jacks
    ax = 24.0 if IO_SIDE > 0 else 156.0
    ants = [(ax, 56.0), (ax, 140.0)]
    for X, Z in ants:
        deck = deck - ycyl(X, Z, ANT_D / 2) - ycyl(X, Z, ANT_CB_D / 2, -1, T - ANT_WALL)
    # drop slivers left between the window and the pockets
    parts = sorted(deck.decompose(), key=lambda m: -m.volume())
    deck = parts[0]
    return deck, dict(dropped=[round(m.volume(), 2) for m in parts[1:]], opening=(ox, oz), recess_area=(xs, zs), holes=[b2d(*h) for h in HOLES_B], ants=ants, io_x=io_x)

if __name__ == '__main__':
    out = sys.argv[1]
    here = os.path.dirname(os.path.abspath(__file__))
    deck, info = build(sys.argv[2], sys.argv[3], sys.argv[4] if len(sys.argv) > 4 else None)
    print(info, 'genus', deck.genus(), 'volume', round(deck.volume(), 1))
    m2tm(deck).export(os.path.join(out, 'deck_jetson_v8_%s.stl' % os.environ.get('INSERT', 'm25')))
