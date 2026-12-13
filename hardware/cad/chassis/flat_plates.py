"""
rover1 sandwich frame: Jetson deck v9 and lidar plate v3, made from deck v8 / lidar plate v2 (Steve, 2026-12-06):
- flat on both faces: the raised corner/wall tabs, their fills and the low edge walls are cut off (everything above
  the plate top except the Jetson bosses), and the tab ears outside the plate outline are gone;
- 8 mm rod holes: deck 8.4 through; lidar plate 8.4 x 1 mm pocket on the underside + 4.5 through for the M4 x 16;
- M3 side-rod holes 3.4 through; plate filled solid round every rod hole first (r 8 / r 5).
Run: python3 flat_plates.py <outdir> <deck_jetson_v8_m25.stl> <lidar_plate_v2.stl>
"""
import sys, os, numpy as np, trimesh, shapely
from shapely.geometry import Polygon
import manifold3d as mf
import coords as F

T = F.PLATE_T
def tm2m(t): return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))
def m2tm(m):
    mm = m.to_mesh(); return trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)
def ycyl(x, z, r, y0=-1, y1=T + 1): return mf.Manifold.cylinder(y1 - y0, r, r, 64).rotate([-90, 0, 0]).translate([x, y0, z])
def extrude(poly, y0, y1):
    loops = []
    for g in getattr(poly, 'geoms', [poly]):
        loops.append([(x, -z) for x, z in list(g.exterior.coords)[:-1]])
        loops += [[(x, -z) for x, z in list(i.coords)[:-1]] for i in g.interiors]
    return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])

def outline_of(t):
    s = t.section([0, 1, 0], [0, 3.0, 0])
    return Polygon(max((Polygon(e[:, [0, 2]]) for e in s.discrete), key=lambda p: p.area).exterior)

def flatten(t, keep_above=()):
    """plate slab only (Y 0..T inside its outline) + the given bosses above it"""
    m = tm2m(t)
    out = outline_of(t)
    slab = extrude(out, -1, T)
    keep = slab
    # v2: 4 mm wider on each side - add the strips (plain plate) along both side edges
    extra = F.widen(out).difference(out.buffer(-0.01))
    if F.WIDEN > 0: m = m + extrude(extra.buffer(0.02), 0, T)
    out = F.widen(out)
    keep = extrude(out, -1, T)
    for x, z, r, ytop in keep_above:
        keep = keep + ycyl(x, z, r, T - 0.01, ytop + 0.01)
    return m ^ keep, out

LIDAR_POCKET = 3.0

def rods(m, out, pocket_side):
    fill = None
    for x, z in F.ROD8:
        f = extrude(Point(x, z).buffer(8.0).intersection(out), 0, T)
        fill = f if fill is None else fill + f
    for x, z in F.M3:
        f = extrude(Point(x, z).buffer(5.0).intersection(out), 0, T)
        fill = fill + f
    m = m + fill
    for x, z in F.ROD8:
        if pocket_side is None:
            m = m - ycyl(x, z, F.ROD_HOLE / 2)
        else:
            # v4 lidar (Steve, 2026-12-08): rods are solid with one tapped end (bolted from under the base); the plain
            # top end sits in a blind 3 mm pocket, no screw; the 4 M3 side rods clamp the stack
            m = m - ycyl(x, z, F.ROD_HOLE / 2, -1, LIDAR_POCKET)
    for x, z in F.M3:
        m = m - ycyl(x, z, F.M3_HOLE / 2)
    return sorted(m.decompose(), key=lambda p: -p.volume())[0]

from shapely.geometry import Point
if __name__ == '__main__':
    out_dir = sys.argv[1]
    deck = trimesh.load(sys.argv[2], force='mesh')
    # Jetson bosses (deck v8): r 3.6, top Y 12.4, holes recut by v8 already
    import importlib.util
    CX, CZ = 105.0, 98.0
    bosses = []
    for bx, by in [(0, 0), (86, 0), (0, 58), (86, 58)]:
        X = CX + (22.5 - by); Z = CZ + (bx - 46.0)
        bosses.append((X, Z, 3.7, 12.4))
    d, dout = flatten(deck, bosses)
    d = rods(d, dout, None)
    print('deck v9: genus', d.genus(), 'vol', round(d.volume()), 'bbox', np.round(d.bounding_box(), 1))
    m2tm(d).export(os.path.join(out_dir, 'deck_jetson_v9.stl'))
    lid = trimesh.load(sys.argv[3], force='mesh')
    l, lout = flatten(lid)
    l = rods(l, lout, 'under')
    print('lidar v4: genus', l.genus(), 'vol', round(l.volume()), 'bbox', np.round(l.bounding_box(), 1))
    m2tm(l).export(os.path.join(out_dir, 'deck_lidar_plate_v4.stl'))
