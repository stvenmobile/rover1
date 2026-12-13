"""rover1 sandwich frame: shared layout (plate frame: X across 0..180, Y up, Z front(8)..back(188))."""
GAP = 47.5                 # plate top -> next plate underside (height of the old wall body)
WALL_H = GAP - 0.2         # walls/side walls a little short: the rods take the clamp load
ROD_D = 8.0                # Steve's 8 mm stainless spacers, M4 threaded through
ROD_HOLE = 8.4             # pockets / through holes for the rod
ROD_POCKET = 1.0           # pocket depth in the base top and the lidar plate underside
ROD_SCREW = 4.5            # M4 x 16 through the base and the lidar plate
ROD8 = [(40.0, 15.0), (140.0, 15.0), (40.0, 181.0), (140.0, 181.0)]   # inside the wall bends
WIDEN = 0.0                # v3 (Steve): back to the original 180 mm width (v2 had +4 each side); blind inserts mean nothing
                           # under the plate near the motor brackets, so the wheels stay where they were
M3 = [(7.0, 65.0), (173.0, 65.0), (7.0, 131.0), (173.0, 131.0)]      # side walls; v3: 7 mm in so the r7 side-wall columns sit flush with the edge
M3_HOLE = 3.4
PLATE_T = 7.0
ROD_LEN = GAP + PLATE_T + GAP + 2 * ROD_POCKET                        # 104

def widen(poly):
    """plate outline 4 mm wider on each side: union with copies shifted out sideways"""
    if WIDEN == 0: return poly
    import shapely
    from shapely.ops import unary_union
    l = shapely.affinity.translate(poly, -WIDEN, 0); r = shapely.affinity.translate(poly, WIDEN, 0)
    w = unary_union([poly, l.intersection(shapely.box(-50, -50, 90, 250)), r.intersection(shapely.box(90, -50, 250, 250))])
    return w.buffer(0.5).buffer(-0.5)

# v3 (Steve): the M3 side rods screw into heat-set inserts in bosses on the base top (no holes through the base,
# nothing under the plate); the side walls have a recess at the bottom over each boss
M3_BOSS_D, M3_BOSS_H = 9.0, 0.0             # v4: no boss - the insert goes straight into the 7 mm plate, so the side
M3_INSERT_D, M3_INSERT_DEPTH = 3.7, 6.0      # (v4, superseded) walls sit flat; blind 6.0 deep leaves a 1 mm floor
# v5 (Steve, 2026-12-08): no inserts - the M3 side rods go THROUGH the base (3.4) with a nut on each side: the top nut
# sits flush in a hex pocket in the base top (side walls still sit flat), the bottom nut in a hex pocket in the top of
# the motor spacer block underneath (each rod lands on a spacer: rod 15 mm outboard of the spacer centre)
M3_THROUGH = True
M3_NUT_AF, M3_NUT_DEPTH = 5.5 + 0.4, 2.6
