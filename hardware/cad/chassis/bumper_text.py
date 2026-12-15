"""v3 (Steve): raised "ROVER" on the bumper face, as a separate body so it can print in another colour (AMS)."""
import numpy as np, shapely, trimesh, manifold3d as mf
from shapely.geometry import Polygon
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties
import front_bumper as B

TEXT, FONT = 'ROVER', '/usr/share/fonts/opentype/inter/Inter-ExtraBold.otf'
CAP_H, MAX_W, Y_MID, RAISE = 8.0, 36.0, -19.0, 1.0      # v6 (Steve): smaller, inside a licence-plate frame
PLATE_W, PLATE_H, PLATE_R, PLATE_LINE = 48.0, 17.0, 2.5, 1.5   # raised rectangle border round the text

def glyphs():
    tp = TextPath((0, 0), TEXT, size=10, prop=FontProperties(fname=FONT))
    polys = [Polygon(p) for p in tp.to_polygons() if len(p) > 2]
    # even-odd: outer contours minus holes
    polys.sort(key=lambda p: -p.area); g = shapely.Polygon()
    for p in polys:
        p = p.buffer(0)
        g = g.difference(p) if g.contains(p) else g.union(p)
    minx, miny, maxx, maxy = g.bounds
    s = min(CAP_H / (maxy - miny), MAX_W / (maxx - minx))
    g = shapely.affinity.scale(g, s, s, origin=(minx, miny))
    minx, miny, maxx, maxy = g.bounds
    g = shapely.affinity.translate(g, 90 - (minx + maxx) / 2, Y_MID - (miny + maxy) / 2)
    # v4.1 fix (Steve: text read mirrored): seen from in front of the robot (looking toward +Z, Y up) the viewer's
    # right is -X, so the glyphs are mirrored in X to read correctly
    g = shapely.affinity.scale(g, -1, 1, origin=(90, 0))
    # v6 (Steve): licence-plate border round the lettering (same colour/height as the letters)
    o = shapely.box(90 - PLATE_W / 2 + PLATE_R, Y_MID - PLATE_H / 2 + PLATE_R, 90 + PLATE_W / 2 - PLATE_R, Y_MID + PLATE_H / 2 - PLATE_R).buffer(PLATE_R, quad_segs=12)
    return shapely.union(g, o.difference(o.buffer(-PLATE_LINE, quad_segs=12)))

def text_body():
    g = glyphs()
    loops = []
    for p in getattr(g, 'geoms', [g]):
        loops.append(list(p.exterior.coords)[:-1]); loops += [list(i.coords)[:-1] for i in p.interiors]
    # glyphs in (x, y), extruded along -Z (forward) through the face zone
    prism = mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(40).translate([0, 0, -30])   # z -30..10
    P = B.path_pts()
    face = Polygon(list(map(tuple, P)) + [(P[-1][0], 60), (P[0][0], 60)])
    band = face.buffer(RAISE, join_style=2).difference(face.buffer(-0.4))   # 1 mm proud + 0.4 into the face
    lo = [[(x, -z) for x, z in list(band.exterior.coords)[:-1]]] + [[(x, -z) for x, z in list(i.coords)[:-1]] for i in band.interiors]
    bandm = mf.CrossSection(lo, mf.FillRule.EvenOdd).extrude(200).rotate([-90, 0, 0]).translate([0, -100, 0])
    return prism ^ bandm, g

STRIPE_H = 3.5

def stripe_body(y_mid):
    """v4 (Steve): raised band STRIPE_H tall along the whole outer face (follows the curve round the corners)"""
    P = B.path_pts()
    face = Polygon(list(map(tuple, P)) + [(P[-1][0], 60), (P[0][0], 60)])
    band = face.buffer(RAISE, join_style=2).difference(face.buffer(-0.4)).intersection(
        shapely.box(-50, -50, 250, P[-1][1] - 0.05))        # stop flush with the shell ends
    lo = []
    for p in getattr(band, 'geoms', [band]):
        lo.append([(x, -z) for x, z in list(p.exterior.coords)[:-1]]); lo += [[(x, -z) for x, z in list(i.coords)[:-1]] for i in p.interiors]
    return mf.CrossSection(lo, mf.FillRule.EvenOdd).extrude(STRIPE_H).rotate([-90, 0, 0]).translate([0, y_mid - STRIPE_H / 2, 0])
