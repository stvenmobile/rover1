"""
rover1 top deck: the two Weddell 2 'base_RplidarA1' half-plates merged into one printable part, with an
NVIDIA Jetson Orin Nano Developer Kit (P3768 carrier) mounted flat on it, no standoffs.

Deck coordinates = the original STL's: X across the rover (0..180, sides at X=0 and X=180),
Y = thickness (plate 0..7, corner posts up to 12), Z = front/back (8..188).
The halves join where their tabs overlap: B is turned 180 deg about Y and placed at X' = 180 - X.

Jetson (from hardware/vitamins/P3766-P3768SKU4-P3767ENVELOPE.stp): carrier 100 x 79 x 1.6, M2.5 holes on an
86 x 58 rectangle, I/O jacks along one 100 mm edge, bottom-side parts hang up to 4.9 mm below the PCB.
The PCB sits directly on the deck's +Y face (Y=7). Everything under it falls into a through window; the
board rests on four pads round its mounting holes, and any part that would hit a pad gets a pocket.
Run: python3 jetson_deck.py <outdir> <base_A.stl> <base_B.stl> [jetson_parts.stl]
"""
import sys, os, pickle, numpy as np, trimesh
import manifold3d as mf

T = 7.0                      # plate thickness (lap halves 0..3.5 and 3.5..7)
SEG = 64
IO_SIDE = +1                 # +1: jacks face the X=180 side, -1: the X=0 side
CX, CZ = 90.0, 98.0          # deck centre
HOLE_D = 2.8                 # M2.5 clearance
OPEN_INSET = 10.0            # through-opening edge this far inside the mounting-hole rectangle
CROSS_W = 8.0                # width of the cross brace bars in the opening
LEVELS = (1.5, 3.6, 5.4)     # pocket depths from the top face: whole board area, then flat rectangles
PAD_R = 3.6                  # flat pad round each mounting hole (nearest kept part: 4.1 mm from a hole centre)
MERGE_GAP = 4.0              # pockets closer than this become one rectangle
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
    # v3 pockets: flat floors only. A shallow recess over the whole board area, then rectangular pockets
    # (bounding boxes of clusters of underside parts) at two deeper levels, then flat round pads at the
    # four holes, notched straight where a part sits over them.
    if parts_stl and os.path.exists(parts_stl):
        import shapely
        J = trimesh.load(parts_stl)
        tri = J.vertices[J.faces]
        zmin = tri[:, :, 2].min(1)
        u = tri[:, 1, :2] - tri[:, 0, :2]; w = tri[:, 2, :2] - tri[:, 0, :2]
        keep = (zmin < -0.001) & (np.abs(u[:, 0] * w[:, 1] - u[:, 1] * w[:, 0]) > 2e-4)
        for hx_, hy_ in HOLES_B:   # the kit's own standoff solids (r 2.71, z -2.43..2.37): the deck replaces them
            r = np.hypot(tri[:, :, 0] - hx_, tri[:, :, 1] - hy_).max(1)
            keep &= ~((r < 2.8) & (zmin > -2.45))

        # the stock Wi-Fi antenna leads (two coax runs from the M.2 card past the (86, 58) hole) are ignored
        # for the pads: they move to the deck's antenna bulkheads, so route them clear of the pads
        cable = np.zeros(len(tri), bool)
        for c0, c1 in (((18.13, 42.16, -4.52), (92.26, 66.61, -3.39)), ((41.71, 47.14, -4.27), (92.46, 65.07, -3.14))):
            cable |= np.all((tri >= np.array(c0) - 0.01) & (tri <= np.array(c1) + 0.01), axis=(1, 2))
        # ... and the two stock flat Wi-Fi antennas (48 x 11 x 0.8 strips, 2.1-2.9 mm under the board's far
        # edge, by 59.6..70.6) with their U.FL plugs: replaced by the bulkhead antennas, so they go too
        cable |= np.all((tri[:, :, 1] >= 59.5) & (tri[:, :, 2] <= -2.0), axis=1)

        def clusters(lo, hi, close):
            """bounding boxes (board coords, + CLR) and depth of clusters of parts reaching lo..hi below the PCB"""
            sel = keep & (zmin < -lo) & (zmin >= -hi)
            if not sel.any():
                return []
            polys = shapely.buffer(shapely.polygons(tri[sel][:, :, :2]), 0.05, quad_segs=2)
            fp = shapely.union_all(polys, grid_size=0.01).buffer(close).buffer(-close)
            tree = shapely.STRtree(polys); zk = zmin[sel]; out = []
            for g in getattr(fp, 'geoms', [fp]):
                idx = tree.query(g, predicate='intersects')
                x0, y0, x1, y1 = g.bounds
                out.append(((x0 - CLR, y0 - CLR, x1 + CLR, y1 + CLR), -zk[idx].min() + CLR))
            return out

        def drect(bb, depth):
            (X0, Z0), (X1, Z1) = b2d(bb[0], bb[1]), b2d(bb[2], bb[3])
            return box(min(X0, X1), max(X0, X1), T - depth, T + 1, min(Z0, Z1), max(Z0, Z1))

        tiers = [(0.0, LEVELS[0] - CLR)] + [(LEVELS[i] - CLR, LEVELS[i + 1] - CLR) for i in range(len(LEVELS) - 1)]
        rects = {}
        def merge(rs, gap):
            # merge boxes that overlap or sit within gap of each other, until none do
            rs = [list(bb) for bb, _ in rs]
            changed = True
            while changed:
                changed = False
                for i_ in range(len(rs)):
                    for j_ in range(i_ + 1, len(rs)):
                        a_, b_ = rs[i_], rs[j_]
                        if a_[0] - gap < b_[2] and b_[0] - gap < a_[2] and a_[1] - gap < b_[3] and b_[1] - gap < a_[3]:
                            rs[i_] = [min(a_[0], b_[0]), min(a_[1], b_[1]), max(a_[2], b_[2]), max(a_[3], b_[3])]
                            del rs[j_]; changed = True; break
                    if changed:
                        break
            return [(tuple(r_), None) for r_ in rs]
        raw = {}
        for i, (lo, hi) in enumerate(tiers):
            raw[i] = clusters(lo, hi, 1.0)
            rects[i] = merge(raw[i], MERGE_GAP)
        # shallow recess: one rounded rectangle over everything that hangs under the board
        cut = rrect(xs[0] - CLR, xs[1] + CLR, zs[0] - CLR, zs[1] + CLR, 3.0, T - LEVELS[0], T + 1)
        for i in range(1, len(LEVELS)):
            for bb, _ in rects[i]:
                cut = cut + drect(bb, LEVELS[i])
        deck = deck - cut
        # flat pads round the holes, back to full height, minus the exact outline (+CLR) of any part over them
        def prism(g):
            loops = [[(b2d(x_, y_)[0], -b2d(x_, y_)[1]) for x_, y_ in list(g.exterior.coords)[:-1]]]
            loops += [[(b2d(x_, y_)[0], -b2d(x_, y_)[1]) for x_, y_ in list(i_.coords)[:-1]] for i_ in g.interiors]
            return mf.CrossSection(loops, mf.FillRule.EvenOdd).extrude(T + 2).rotate([-90, 0, 0]).translate([0, -1, 0])
        for bx, by in HOLES_B:
            X, Z = b2d(bx, by)
            pad = ycyl(X, Z, PAD_R, 0, T)
            tpoly = shapely.polygons(tri[:, :, :2])
            near = keep & ~cable & shapely.intersects(tpoly, shapely.Point(bx, by).buffer(PAD_R + 1.0))
            if near.any():
                fp = shapely.union_all(shapely.buffer(tpoly[near], 0.05, quad_segs=2),
                                       grid_size=0.01).buffer(CLR)
                for g in getattr(fp, 'geoms', [fp]):
                    if g.geom_type == 'Polygon':
                        pad = pad - prism(g)
            deck = deck + pad
    for bx, by in HOLES_B:
        X, Z = b2d(bx, by)
        deck = deck - ycyl(X, Z, HOLE_D / 2)
        deck = deck - hexnut(X, Z)
    # 4. cable pass-throughs / vents beside the board (replace the closed lightening windows)
    io_x = b2d(0, -17)[0]
    for x0, x1 in ((16.0, 36.0), (144.0, 164.0)):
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
    m2tm(deck).export(os.path.join(out, 'deck_jetson_v4.stl'))
