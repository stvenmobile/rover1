"""rover1 front 'eyes': two DIYMall Jewel X7 (WS2812, 7 LEDs, 22.8 mm round PCB) in the upper front wall.
Stack from the front face (Z 8) inward: diffuser cup (1 mm face, prints in white/natural PETG) through a 21 mm hole,
its flange in a 23.4 bore in an inside housing, the Jewel (LEDs facing front) against the flange, then a cap with a
rim that clamps the PCB edge, 2 x M2x6 self-tap into the housing. Housing outline has a 45 deg point at the bottom and
the bore a pointed top, so the wall still prints standing with no supports."""
import sys, numpy as np, trimesh, shapely
from shapely.geometry import Point, Polygon
import manifold3d as mf
import frame as F
from walls import m2tm, tm2m

EYE_X = (64.0, 116.0); EYE_Y = F.WALL_H / 2
Z_FRONT, Z_IN = 8.03, 12.03                  # wall front / inner face (flat 4 mm panel at X 50..130)
HOLE_D = 21.0                                # through the wall
BORE_D = 23.4; PCB_D = 22.8; PCB_T = 1.5; LED_H = 1.6   # Steve: Jewel 3.1 thick overall
FLANGE_T = LED_H                             # diffuser flange = LED height, so the PCB bears on it outside the LEDs
HOUSE_R = 17.0; HOUSE_DEPTH = FLANGE_T + LED_H * 0 + PCB_T + 3.0   # inside the wall face
SCREW_R = 14.35; PILOT = 1.8; CLEAR = 2.4
CAP_T = 2.0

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
        w = w - zext(Point(x, EYE_Y).buffer(HOLE_D / 2, quad_segs=48), Z_FRONT - 1, Z_IN + 0.01)
        w = w - zext(teardrop(x, EYE_Y, BORE_D / 2, up=True), Z_IN, z_back + 1)
        w = w - zext(shapely.box(x - 5, EYE_Y - 30, x + 5, EYE_Y - 8), Z_IN + FLANGE_T + PCB_T, z_back + 1)  # wire slot down
        for sx in (-SCREW_R, SCREW_R):
            w = w - zext(Point(x + sx, EYE_Y).buffer(PILOT / 2, quad_segs=16), z_back - 7, z_back + 1)
    return w

def diffuser():
    """cup: 1.0 face + 0.8 wall through the 21 hole, flange ring in the bore. Printed face down. Local Z 0 = front face."""
    face = 1.0; wall = Z_IN - Z_FRONT
    od = HOLE_D - 0.3
    m = zext(Point(0, 0).buffer(od / 2, quad_segs=64), 0, wall)
    m = m - zext(Point(0, 0).buffer(od / 2 - 0.8, quad_segs=64), face, wall + 1)
    ring = Point(0, 0).buffer(BORE_D / 2 - 0.2, quad_segs=64).difference(Point(0, 0).buffer(10.2, quad_segs=64))
    m = m + zext(ring, wall - 0.01, wall + FLANGE_T)
    m = m + zext(Point(0, 0).buffer(od / 2, quad_segs=64).difference(Point(0, 0).buffer(od / 2 - 0.8, quad_segs=64)), wall - 0.01, wall + FLANGE_T)
    return m

def cap():
    """disc over the housing back, rim clamps the PCB edge, wire hole. Printed flat (disc down). Local Z 0 = outer face."""
    rim = HOUSE_DEPTH - FLANGE_T - PCB_T
    m = zext(teardrop(0, 0, HOUSE_R, up=False).intersection(shapely.box(-30, 0.3 - EYE_Y, 30, 30)), 0, CAP_T)
    ringp = Point(0, 0).buffer(PCB_D / 2 + 0.0, quad_segs=64).difference(Point(0, 0).buffer(PCB_D / 2 - 2.0, quad_segs=64))
    m = m + zext(ringp, CAP_T - 0.01, CAP_T + rim)
    m = m - zext(Point(0, 0).buffer(9.0, quad_segs=48), -1, CAP_T + rim + 1)   # v2: 18 mm opening, solder pads (~7 mm in from the edge) reachable
    m = m - zext(shapely.box(-5, -30, 5, -8), CAP_T, CAP_T + rim + 1)   # rim gap over the housing's wire slot
    for sx in (-SCREW_R, SCREW_R):
        m = m - zext(Point(sx, 0).buffer(CLEAR / 2, quad_segs=16), -1, CAP_T + 1)
    return m

if __name__ == '__main__':
    out = sys.argv[1]
    w = tm2m(trimesh.load('wall_installed.stl', force='mesh'))
    we = add_eyes(w)
    print('wall_eyes parts', len(we.decompose()), np.round(we.bounding_box(), 1))
    m2tm(we).export(f'{out}/wall_eyes_installed.stl')
    p = we.rotate([90, 0, 0]); bb = p.bounding_box(); m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(f'{out}/wall_eyes_v1.stl')
    d = diffuser(); c = cap()
    print('diffuser', len(d.decompose()), np.round(d.bounding_box(), 1), 'cap', len(c.decompose()), np.round(c.bounding_box(), 1))
    m2tm(d).export(f'{out}/eye_diffuser_v1.stl'); m2tm(c).export(f'{out}/eye_cap_v1.stl')
    # installed copies for renders/fit: diffuser front at Z_FRONT, cap outer face at housing back
    zb = Z_IN + HOUSE_DEPTH
    for i, x in enumerate(EYE_X):
        m2tm(d.translate([x, EYE_Y, Z_FRONT])).export(f'{out}/eye_diffuser_installed_{i}.stl')
        m2tm(c.rotate([0, 180, 0]).translate([x, EYE_Y, zb + CAP_T])).export(f'{out}/eye_cap_installed_{i}.stl')
        pcb = zext(Point(x, EYE_Y).buffer(PCB_D / 2), Z_IN + FLANGE_T, Z_IN + FLANGE_T + PCB_T)
        m2tm(pcb).export(f'{out}/eye_pcb_installed_{i}.stl')
