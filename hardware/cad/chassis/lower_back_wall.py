"""rover1 lower back wall: plain wall + panel holes for the fuse holder (15 mm D-hole, flat side) and the 12 mm on/off
switch. Part frame = the plain wall's (front face Z 8, flat 4 mm panel at X 50..130); it is turned 180 deg about Y to sit
at the back, so part X 70 / 110 end up at X 110 / 70 seen from behind... both holes are on the flat panel."""
import sys, numpy as np, trimesh, shapely
from shapely.geometry import Point
import coords as F
from walls import m2tm, tm2m
from eyes import zext

FUSE_X, SWITCH_X, HOLE_Y = 70.0, 110.0, F.WALL_H / 2
FUSE_D, FUSE_FLAT = 15.2, 12.5      # Steve: 15 mm with TWO flats 12.3 apart (+0.2); flats left/right (vertical: prints clean)
SWITCH_D = 20.2                     # v2 (Steve): 20 mm round snap-in rocker (19 body, straps 22 wide)
KEY_W, KEY_H = 2.4, 1.2             # anti-rotation key notch (2 x 1 on the switch) at the +X side
SWITCH_PANEL = 2.0                  # snap straps need a thin panel: recess from inside leaves 2 mm round the hole
RECESS_D = 27.0

def holes(w):
    d = Point(FUSE_X, HOLE_Y).buffer(FUSE_D / 2, quad_segs=64)
    d = d.intersection(shapely.box(FUSE_X - FUSE_FLAT / 2, HOLE_Y - 10, FUSE_X + FUSE_FLAT / 2, HOLE_Y + 10))
    w = w - zext(d, 0, 30)
    hole = Point(SWITCH_X, HOLE_Y).buffer(SWITCH_D / 2, quad_segs=64)
    hole = hole.union(shapely.box(SWITCH_X, HOLE_Y - KEY_W / 2, SWITCH_X + SWITCH_D / 2 + KEY_H, HOLE_Y + KEY_W / 2))
    w = w - zext(hole, 0, 30)
    # inside recess (pointed top so the wall still prints standing without supports)
    r = RECESS_D / 2
    rec = shapely.convex_hull(shapely.union(Point(SWITCH_X, HOLE_Y).buffer(r, quad_segs=64), Point(SWITCH_X, HOLE_Y + r * 1.414)))
    w = w - zext(rec, 8.03 + SWITCH_PANEL, 30)
    return w

if __name__ == '__main__':
    out = sys.argv[1]
    w = holes(tm2m(trimesh.load('wall_installed.stl', force='mesh')))
    print('parts', len(w.decompose()), np.round(w.bounding_box(), 1))
    m2tm(w).export(f'{out}/lower_back_wall_installed.stl')
    p = w.rotate([90, 0, 0]); bb = p.bounding_box(); m2tm(p.translate([-bb[0], -bb[1], -bb[2]])).export(f'{out}/lower_back_wall_v1.stl')
