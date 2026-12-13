"""v2 (Steve, 2026-12-09): wider diffuser cup (flat face 23.6), the Jewel sits inside it; cup goes in from inside
with a flange on the wall's inner face; cap has two rims (flange + PCB edge); eyes 2 mm further in; screws at r16.4.
rover1 front 'eyes': two DIYMall Jewel X7 (WS2812, 7 LEDs, 22.8 mm round PCB) in the upper front wall.
Stack from the front face (Z 8) inward: diffuser cup (1 mm face, prints in white/natural PETG) through a 21 mm hole,
its flange in a 23.4 bore in an inside housing, the Jewel (LEDs facing front) against the flange, then a cap with a
rim that clamps the PCB edge, 2 x M2x6 self-tap into the housing. Housing outline has a 45 deg point at the bottom and
the bore a pointed top, so the wall still prints standing with no supports."""
import sys, numpy as np, trimesh, shapely
from shapely.geometry import Point, Polygon
import manifold3d as mf
import coords as F
from walls import m2tm, tm2m

EYE_X = (66.0, 114.0); EYE_Y = F.WALL_H / 2     # v2: 2 mm further in each (bigger hole, flat front panel X 50..130)
Z_FRONT, Z_IN = 8.03, 12.03                  # wall front / inner face (flat 4 mm panel at X 50..130)
# v2 (Steve, 2026-12-09): the Jewel sits INSIDE the diffuser cup. Flat face >= 23 mm.
PCB_D = 23.0; PCB_T = 1.5; LED_H = 1.6       # Steve: Jewel 23 mm (measured), 3.1 thick overall
CUP_ID = 23.6; CUP_W = 0.8; CUP_OD = CUP_ID + 2 * CUP_W     # 25.2
FACE_T = 1.0
HOLE_D = CUP_OD + 0.3                        # 25.5 through the wall
FL_OD, FL_T = 28.0, 1.0                      # cup flange, bears on the wall's inner face (cup goes in from inside)
BORE_D = FL_OD + 0.4                         # housing bore behind the wall face
HOUSE_R = 19.0; HOUSE_DEPTH = FL_T + 3.0     # housing back 4 mm behind the wall's inner face
SCREW_R = 16.4; PILOT = 1.8; CLEAR = 2.4; PILOT_DEPTH = 5.0
CAP_T = 2.0
PCB_BACK = Z_FRONT + FACE_T + 0.1 + LED_H + PCB_T          # 12.23: board back face (LEDs 0.1 off the diffuser face)

def zext(poly, z0, z1):
    polys = getattr(poly, 'geoms', [poly]); loops = []
    for p in polys:
        loops.append(list(p.exterior.coords)[:-1]); loops += [list(i.coords)[:-1] for i in p.interiors]
    return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(z1 - z0).translate([0, 0, z0])

def teardrop(cx, cy, r, up):
    s = 1 if up else -1
    return shapely.convex_hull(shapely.union(Point(cx, cy).buffer(r, quad_segs=32), Point(cx, cy + s * r * 1.414)))

def add_eyes(w):
    z_back = Z_IN + HOUSE_DEPTH
    for x in EYE_X:
        w = w + zext(teardrop(x, EYE_Y, HOUSE_R, up=False).intersection(shapely.box(0, 0.3, 200, F.WALL_H)), Z_IN - 0.5, z_back)
    for x in EYE_X:
        w = w - zext(Point(x, EYE_Y).buffer(HOLE_D / 2, quad_segs=64), Z_FRONT - 1, Z_IN + 0.01)
        w = w - zext(teardrop(x, EYE_Y, BORE_D / 2, up=True), Z_IN, z_back + 1)
        w = w - zext(shapely.box(x - 5, EYE_Y - 30, x + 5, EYE_Y - 8), Z_IN + FL_T, z_back + 1)  # wire slot down
        for sx in (-SCREW_R, SCREW_R):
            w = w - zext(Point(x + sx, EYE_Y).buffer(PILOT / 2, quad_segs=16), z_back - PILOT_DEPTH, z_back + 1)
    return w

def diffuser():
    """cup: flat 1.0 face (ID 23.6), 0.8 wall through the wall hole, flange on the wall's inner face. The Jewel sits
    inside the cup. Printed face down. Local Z 0 = front face (flush with the wall)."""
    L = Z_IN - Z_FRONT + FL_T                 # 5.0: cup reaches the back of the flange
    m = zext(Point(0, 0).buffer(CUP_OD / 2, quad_segs=96), 0, L)
    m = m + zext(Point(0, 0).buffer(FL_OD / 2, quad_segs=96), L - FL_T, L)
    m = m - zext(Point(0, 0).buffer(CUP_ID / 2, quad_segs=96), FACE_T, L + 1)
    return m

def cap():
    """plate over the housing back with two rims: outer ring holds the cup flange on the wall, inner ring clamps the
    PCB edge inside the cup. Printed flat (plate down). Local Z 0 = outer face."""
    z_back = Z_IN + HOUSE_DEPTH
    m = zext(teardrop(0, 0, HOUSE_R, up=False).intersection(shapely.box(-30, 0.3 - EYE_Y, 30, 30)), 0, CAP_T)
    outer = Point(0, 0).buffer(FL_OD / 2, quad_segs=96).difference(Point(0, 0).buffer(CUP_OD / 2 + 0.2, quad_segs=96))
    m = m + zext(outer, CAP_T - 0.01, CAP_T + (z_back - (Z_IN + FL_T)) - 0.1)
    inner = Point(0, 0).buffer(CUP_ID / 2 - 0.2, quad_segs=96).difference(Point(0, 0).buffer(PCB_D / 2 - 1.5, quad_segs=96))
    m = m + zext(inner, CAP_T - 0.01, CAP_T + (z_back - PCB_BACK))
    m = m - zext(Point(0, 0).buffer(9.0, quad_segs=48), -1, 20)        # 18 mm opening, solder pads reachable
    m = m - zext(shapely.box(-4, -30, 4, 0), CAP_T, 20)                 # rim gap for the wires (down to the slot)
    for sx in (-SCREW_R, SCREW_R):
        m = m - zext(Point(sx, 0).buffer(CLEAR / 2, quad_segs=16), -1, CAP_T + 1)
    return m

if __name__ == '__main__':
    out = sys.argv[1]
    w = tm2m(trimesh.load('wall_installed.stl', force='mesh'))
    we = add_eyes(w)
    print('wall_eyes parts', len(we.decompose()), np.round(we.bounding_box(), 1))
    m2tm(we).export(f'{out}/wall_eyes_installed.stl')
    p = we.rotate([90, 0, 0]); bb = p.bounding_box(); m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(f'{out}/wall_eyes_v2.stl')
    d = diffuser(); c = cap()
    print('diffuser', len(d.decompose()), np.round(d.bounding_box(), 1), 'cap', len(c.decompose()), np.round(c.bounding_box(), 1))
    m2tm(d).export(f'{out}/eye_diffuser_v2.stl'); m2tm(c).export(f'{out}/eye_cap_v2.stl')
    # installed copies for renders/fit: diffuser front at Z_FRONT, cap outer face at housing back
    zb = Z_IN + HOUSE_DEPTH
    for i, x in enumerate(EYE_X):
        m2tm(d.translate([x, EYE_Y, Z_FRONT])).export(f'{out}/eye_diffuser_installed_{i}.stl')
        m2tm(c.rotate([0, 180, 0]).translate([x, EYE_Y, zb + CAP_T])).export(f'{out}/eye_cap_installed_{i}.stl')
        pcb = zext(Point(x, EYE_Y).buffer(PCB_D / 2), PCB_BACK - PCB_T, PCB_BACK)
        m2tm(pcb).export(f'{out}/eye_pcb_installed_{i}.stl')
