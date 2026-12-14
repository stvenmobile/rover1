"""
rover1 lidar shield v1 (Steve, 2026-12-14): cosmetic wall round the RPLidar A1's 25 mm standoffs and its
6 mm triangular plate, from the lidar plate top up to the top of the triangular plate (just under the drive belt,
far below the laser plane).
- Outline of the A1's triangular plate (from the Slamtec A1M8 drawing, to be checked on the real unit):
  head circle d70, motor-end circle d40 whose centre is 42 mm from the head centre, and the four standoff
  corners (r6 round each hole). The head centre is 25 mm from the wide (56 mm) hole pair towards the head.
- Wall 2 mm thick, 1.5 mm clear of that outline, open top and bottom.
- Four 1.5 mm tabs inside the wall, one at each standoff, with a 2.9 mm hole: clamped between the standoff and the
  lidar plate, so no extra screws. The lidar therefore sits 1.5 mm higher (top of its plate 32.5 above the deck).
Print standing on the tabs (as installed), no supports.
Coordinates: same plate frame as deck_lidar_plate.py (X across, Y up from the lidar plate top, Z front..back).
Run: python3 lidar_shield.py <outdir>
"""
import sys, os, numpy as np, trimesh, shapely
from shapely.geometry import Point
from shapely.ops import unary_union
import manifold3d as mf

HOLES = [(62.0, 63.0), (118.0, 63.0), (70.0, 133.0), (110.0, 133.0)]   # same as deck_lidar_plate.py
HEAD = (90.0, 63.0 + 25.0)            # head centre, 25 mm from the wide pair
MOTOR = (90.0, HEAD[1] + 42.0)
CORNER_R = 6.0
GAP, WALL = 1.5, 2.0
TAB_T, TAB_R, SCREW = 1.5, 8.0, 2.9
H = 31.0 + TAB_T                      # standoff 25 + A1 plate 6, plus the tab under each standoff

def outline():
    return unary_union([Point(*HEAD).buffer(35, 128), Point(*MOTOR).buffer(20, 96)] +
                       [Point(x, z).buffer(CORNER_R, 64) for x, z in HOLES]).convex_hull

def extrude(poly, y0, y1):
    loops = []
    for g in getattr(poly, 'geoms', [poly]):
        loops.append([(x, -z) for x, z in list(g.exterior.coords)[:-1]])
        loops += [[(x, -z) for x, z in list(i.coords)[:-1]] for i in g.interiors]
    return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])

def build():
    o = outline()
    inner, outer = o.buffer(GAP, 64), o.buffer(GAP + WALL, 64)
    wall = outer.difference(inner)
    tabs = unary_union([Point(x, z).buffer(TAB_R, 64) for x, z in HOLES]).intersection(outer)
    tabs = tabs.difference(unary_union([Point(x, z).buffer(SCREW / 2, 32) for x, z in HOLES]))
    return extrude(wall, 0, H) + extrude(tabs, 0, TAB_T), o

if __name__ == '__main__':
    m, o = build()
    print('shield v1: genus', m.genus(), 'vol', round(m.volume()), 'bbox', np.round(m.bounding_box(), 2),
          'outline', np.round(o.bounds, 1))
    mm = m.to_mesh(); trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts).export(os.path.join(sys.argv[1], 'lidar_shield_v1.stl'))
