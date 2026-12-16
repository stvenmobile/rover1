"""
rover1 camera tilt mount - Pi Camera v2 on one micro servo (Corona DS-929MG by default).

Frame coordinates (mm): x along the tilt axis (servo at -x), y up, z forward from the OUTER face of the
mask (z = 0 is the mask face). Mask STL coordinates: X = XC + DX + x, Y = YC + y, Z = FACE_Z + z.
v3 (2026-11-28): the mask's outside is its +Z side (the convex side, with the standoff columns); v1/v2
wrongly mounted on the inside. Between the standoff columns (mask X 48..127) there is 79 mm, so the
assembly sits 16.5 mm off centre (camera toward the pivot side) and uses the two old holes at new x.
v5 (2026-12-02): pivot side runs on a 686ZZ (6x13x5) pressed into the cradle arm. The right cheek has a
13.4 mm hole the bearing passes through, so with the bearing and plug out there is a clear straight path
along the tilt axis to the servo horn screw. A printed plug (tilt_pivot_plug.stl) then fills the cheek hole and
has a printed 6 mm pin that is the axle in the bearing bore. Servo tab holes are M2 self-tap pilots.
v5.3 (2026-12-03): board opening 26.8 wide, bearing moved outboard (13.4..18.4), cheek 4.4 thick with a
counterbore, flat print base on the cradle's bottom edge (print standing on it).
v6 (2026-12-03): pivot on a 608ZZ (8x22x7) pressed into the right cheek from the inside, with a 1 mm lip on the
outer face. A printed hollow sleeve (tilt_pivot_sleeve_v6.stl, 7.95 OD, 5.6 ID) goes from outside through the inner
race into a socket in the cradle arm, so a driver up to ~5.4 mm reaches the horn screw (before or after the
sleeve). Cradle plate moved out 0.7 mm (STANDOFF 2.7) to clear that driver. Cheek 17.0..25.0, so the cover is
wider and deeper and is notched around the mask's standoff column. Servo tab holes are M3 self-tap pilots.
v6.1 (2026-12-03): cradle arms filled down to the full bottom ledge (symmetric +-6 mm); camera standoffs moved
to the front of the plate (2.5 mm, replaces camera_spacer.stl).
v6.2 (2026-12-03): sleeve held by an M3x12 self-tapping set screw from the bottom ledge (no glue); right arm
6 mm thick behind the plate to carry it.
v6.3 (2026-12-03): set-screw hole removed; Steve glues the sleeve inside the cradle socket. The 6 mm arm stays,
so the sleeve has ~5.8 mm of glued engagement in the socket.
v6.4 (2026-12-04): set-screw hole back (Steve prefers it to glue): M3x12 self-tapping screw up from the bottom
ledge at x 13.4 into the sleeve, tip 0.5 mm into the sleeve wall (a longer screw would block the driver bore).
v7 (2026-12-15, Steve): cover for the chassis frame_level1 camera wall (flat front face, no standoff columns):
no mask notches, so all four walls run straight back to the wall face (the mask argument is now only used for the
overlap check); the bottom wall is only cut where the frame base sits; screw holes are counterbored for M3 socket-cap
screws (ISO 4762, 5.5 x 3 head) instead of countersunk: left M3x10, right M3x25 (long standoff to the low boss).
Only the cover changed (tilt_cover_v7.stl); frame, cradle and sleeve stay v6.
v8 (2026-12-15, Steve): stronger cover - sides, top and front 3 mm (was 2), grown outward so every inside clearance
is unchanged; bottom wall stays 2 mm (it rests on the frame base and must not go below it). Counterbores 4.2 deep so
the screw seats are where v7 had them (still M3x10 left, M3x25 right). Window recomputed for the thicker front.
Run: python3 tilt_mount.py <outdir> [mask.stl]
"""
import sys, os, numpy as np, trimesh
import manifold3d as mf

# ---------------- parameters ----------------
SEG = 64
# servo: Corona DS-929MG, from the GrabCAD STEP model (Servo_DS-929MG.stp, 2014) - spot-check with calipers
SV_LEN, SV_WID = 23.0, 12.0          # body footprint
SV_SHAFT_END = 6.0                   # shaft centre to the nearest body end
SV_TAB_HOLES = 28.0                  # tab hole spacing (tabs 32 long, 2 thick)
SV_TAB_HOLE_D = 2.5  # v6 M3 self-tap pilot (Steve, 2026-12-03) -                  # pilot for the servo's tab screws (self-tapping, ~2 mm)
SV_BELOW_TAB = 21.6                  # body bottom to the TOP of the tabs (what rests on the cheek)
SV_TAB_TO_HORN = 11.9                # flat tab face (under the screw heads) to the top of the disc horn - Steve measured
# v2: no relief pockets around the tab holes - they broke through to the window and the cheek edge.
# Shave the small raised rings on the servo's tabs flat instead.
HORN_R = 11.5                        # round pad on the cradle arm
HORN_INSET_D, HORN_INSET = 20.5, 1.0 # pocket for the 20 mm disc horn
HORN_SCREWS = 10.0                   # two M2 self-tapping screws, this far apart
_HERE = os.path.dirname(os.path.abspath(__file__))
SV_REF = next((p for p in (os.path.join(_HERE, 'servo_DS-929MG_ref.stl'),
                           os.path.join(_HERE, '..', '..', 'vitamins', 'servo_DS-929MG_ref.stl')) if os.path.exists(p)),
              os.path.join(_HERE, 'servo_DS-929MG_ref.stl'))   # tilt/ or hardware/vitamins/
SV_CLEAR = 0.3
# pivot bearing (v5.2): 686ZZ 6 x 13 x 5 (Steve measured 13 OD, 5.8 bore, 5 wide)
BRG_D, BRG_W, BRG_BORE = 22.0, 7.0, 8.0   # v6: 608ZZ
BRG_POCKET_D = 22.1                  # in the right cheek: snug push fit from the inside (drop of glue if loose)
BRG_LIP_D = 15.0                     # lip on the cheek's outer face: holds the outer race only
SLEEVE_OD, SLEEVE_ID = 7.95, 5.6     # printed hollow axle sleeve: bearing bore -> cradle arm socket
SOCKET_D = 8.1                       # sleeve socket in the cradle arm (sleeve held by the set screw, v6.4)
SLEEVE_FL_D = 11.0                   # sleeve flange on the inner race's outer face
ARM_FOOT = 6.0                       # v6.1: arms filled to the ledge, z -6..+6
SET_X = 13.4                          # v6.2: sleeve set screw position (middle of the 6 mm arm)
CAM_STANDOFF_H = 2.5                 # v6.1: front standoffs, same height as the old camera_spacer
BASE_FL_H, BASE_FL_Z = 2.0, -6.0      # v5.3 print base: 2 mm strip behind the plate's bottom edge, 10 mm deep overall
INNER_RACE_D = 11.2                  # spacer ring on the arm face touches only the inner race
# camera (Raspberry Pi Camera v2): 25 x 23.86 board, M2 holes 21 x 12.5, lens 9.46 below the top edge
CAM_W, CAM_H = 25.0, 23.86
CAM_HOLE_X, CAM_HOLE_TOP, CAM_HOLE_PITCH = 10.5, 2.0, 12.5
CAM_LENS_FROM_TOP = 9.46
# geometry
AX_Z = 19.0                          # tilt axis in front of the mask face
STANDOFF = 2.7  # v6 (was 2.0)                      # board front face to the back of the cradle front plate
PLATE_T = 2.0
ARM_L = (-17.5, -13.0)               # cradle arm on the servo side (x range)
BOARD_CLEAR_X = 13.4                 # v5.3: half-width of the board/spacer opening in front of the plate (25.1 board + 1.7)
ARM_R = (BOARD_CLEAR_X, 16.4)  # v6: 3 mm arm + socket boss inward behind the plate;                 # cradle arm on the pivot side
GAP = 0.6                            # cradle arm to pivot cheek
BASE_T = 4.0
MASK_HOLES_X = (68.77, 104.77)       # existing 3.5 mm holes in the mask (Y = YC)
MASK_XC, MASK_YC, FACE_Z = 86.77, 26.36, 37.52
DX = 14.3                            # assembly offset along the mask (camera at mask X = XC + DX)
HOLE_XS = tuple(X - (MASK_XC + DX) for X in MASK_HOLES_X)   # -32.3, +3.7

def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])
def cyl_x(x0, x1, y, z, r):
    return mf.Manifold.cylinder(x1 - x0, r, r, SEG).rotate([0, 90, 0]).translate([x0, y, z])
def cyl_z(z0, z1, x, y, r):
    return mf.Manifold.cylinder(z1 - z0, r, r, SEG).translate([x, y, z0])
def cyl_y(y0, y1, x, z, r):
    return mf.Manifold.cylinder(y1 - y0, r, r, SEG).rotate([-90, 0, 0]).translate([x, y0, z])

# ---------------- cradle (local: axis at origin) ----------------
lens_y = 0.0
top = lens_y + CAM_LENS_FROM_TOP              # board top edge
hole_ys = [top - CAM_HOLE_TOP, top - CAM_HOLE_TOP - CAM_HOLE_PITCH]
bot = top - CAM_H
PY0, PY1 = bot - 1.1, top + 1.0
pz0, pz1 = STANDOFF, STANDOFF + PLATE_T

def cradle():
    plate = box(ARM_L[0], ARM_R[1], PY0, PY1, pz0, pz1)
    # v6.1: each arm is filled down to the whole width of the bottom ledge, symmetric front/back (z +-ARM_FOOT)
    footL = box(ARM_L[0], ARM_L[1], PY0, PY0 + BASE_FL_H, -ARM_FOOT, ARM_FOOT)
    footR = box(ARM_R[0] - 3.0, ARM_R[1], PY0, PY0 + BASE_FL_H, -ARM_FOOT, ARM_FOOT)
    armL = mf.Manifold.batch_hull([box(ARM_L[0], ARM_L[1], PY0, PY1, pz0, pz1), cyl_x(ARM_L[0], ARM_L[1], 0, 0, 8.0),
                                   cyl_x(ARM_L[0], ARM_L[1], 0, 0, HORN_R), footL])      # disc horn
    # v6.2: 6 mm thick behind the plate (x 10.4..16.4) to carry the sleeve set screw; the front part is cut by the board zone
    armR = mf.Manifold.batch_hull([box(ARM_R[0] - 3.0, ARM_R[1], PY0, PY1, pz0, pz1), cyl_x(ARM_R[0] - 3.0, ARM_R[1], 0, 0, 8.5), footR])
    c = plate + armL + armR
    c += box(ARM_L[0], ARM_R[1], PY0, PY0 + BASE_FL_H, BASE_FL_Z, pz0 + 0.01)   # v5.3: flat print base along the bottom edge
    c -= box(-6.0, 6.0, lens_y - 11.0, lens_y + 5.5, pz0 - 0.5, pz1 + 1)   # lens module + its flex connector
    c -= cyl_x(ARM_L[0] - 1, ARM_L[1] + 1, 0, 0, 3.25)    # screwdriver access to the horn screw
    c -= cyl_x(ARM_L[0] - 1, ARM_L[0] + HORN_INSET, 0, 0, HORN_INSET_D / 2)   # disc horn pocket
    for hy in (-HORN_SCREWS / 2, HORN_SCREWS / 2):
        c -= cyl_x(ARM_L[0] - 1, ARM_L[1] + 1, hy, 0, 0.8)                      # M2 self-tap pilots
    c += cyl_x(ARM_R[0] - 3.0, ARM_R[0] + 0.01, 0, 0, 5.5)                 # v6: socket boss (only behind the plate survives)
    c += cyl_x(ARM_R[1] - 0.01, ARM_R[1] + 0.4, 0, 0, INNER_RACE_D / 2)     # spacer ring toward the inner race (0.2 clear)
    c -= cyl_x(ARM_R[0] - 4, ARM_R[1] + 1, 0, 0, SOCKET_D / 2)              # sleeve socket = screwdriver path
    c -= cyl_y(PY0 - 1, 0, SET_X, 0, 1.25)                                   # v6.4: M3x12 self-tap set screw up from the ledge into the sleeve
    c -= box(-BOARD_CLEAR_X, BOARD_CLEAR_X, PY0 - 1, PY1 + 1, pz1, 40)       # v5.3: nothing in front of the plate where the board sits
    # v6.1: camera standoffs on the FRONT of the plate (replace the separate spacer); the board's back rests on them
    for hx in (-CAM_HOLE_X, CAM_HOLE_X):
        for hy in hole_ys:
            c += cyl_z(pz1 - 0.01, pz1 + CAM_STANDOFF_H, hx, hy, 2.2)
    for hx in (-CAM_HOLE_X, CAM_HOLE_X):
        for hy in hole_ys:
            c -= cyl_z(-1, pz1 + CAM_STANDOFF_H + 1, hx, hy, 0.85)          # M2 self-tap pilot, through
    return c

# ---------------- frame ----------------
TAB_X = ARM_L[0] + HORN_INSET - SV_TAB_TO_HORN                       # cheek face that the tabs rest on
CHEEK_T = 6.0                                        # v2: was 4
CHEEK_L = (TAB_X, TAB_X + CHEEK_T)                   # tabs rest on its outer (-x) face
CHEEK_R = (ARM_R[1] + GAP, ARM_R[1] + GAP + BRG_W + 1.0)   # v6: 17.0..25.0, bearing pocket + 1 mm lip
sv_y0, sv_y1 = -(SV_LEN - SV_SHAFT_END), SV_SHAFT_END   # servo body: long end down
sv_yc = (sv_y0 + sv_y1) / 2
tab_ys = [sv_yc - SV_TAB_HOLES / 2, sv_yc + SV_TAB_HOLES / 2]
CL_Y = (min(tab_ys) - 6.0, max(tab_ys) + 6.0)        # v2: 6 mm of material beyond each hole (was 3)
BASE_Y = (CL_Y[0], 19.5)
SLOT = (-10.5, 10.5, -16.0, -8.8)                        # ribbon slot in the base
CABLE_SLOT = (-50.0, -40.0, 10.5, 15.5)                  # servo cable + 3-pin plug through the mask (frame coords)

# ---------------- cover (v4) ----------------
COVER_T = 2.0                    # bottom wall (rests on the frame base) and the reference for the inside
COVER_T_OUT = 3.0                # v8 (Steve): sides, top and front 3 mm, grown outward so the inside is unchanged
TILT_LIMIT_DEG = (-25, 25)       # rover_hw.h TILT_MIN/MAX_DEG
COVER_GAP = 0.8
COVER_X = (-50.7 - COVER_GAP - COVER_T, CHEEK_R[1] + 0.6 + COVER_T)   # servo end .. pivot cheek (flush screw)
COVER_Y = (CL_Y[0], 20.1 + COVER_T)                                  # bottom flush with the cheek, top above the base
COVER_Z = 34.5  # v6 (was 32)                                                      # inside of the front wall
COVER_SCREWS = [((CHEEK_L[0] + CHEEK_L[1]) / 2, 11.5, AX_Z + SV_WID / 2 + 4.0),   # left cheek front edge (z 29)
                ((CHEEK_R[0] + CHEEK_R[1]) / 2, -15.0, 14.0)]   # v6: on a boss below the bearing   # v5: on the ear, clear of the bearing hole                  # right cheek front edge (z 26)
WIN = None   # set below from the field of view
CB_D, CB_DEPTH = 6.2, 4.2            # v7: counterbore for M3 socket-cap heads (5.5 x 3.0); v8 4.2 deep = same floor as v7
CB_BOSS_R, CB_BOSS_Z = 4.5, 31.0     # v7: boss round it, from z 31 (1.2 mm clear of the cradle at +-30 deg)

def frame():
    base = box(CHEEK_L[0], CHEEK_R[1], BASE_Y[0], BASE_Y[1], 0, BASE_T)
    base += box(min(HOLE_XS) - 5.0, CHEEK_L[0] + 0.01, -7.0, 7.0, 0, BASE_T)   # ear for the outer hole
    cheekL = box(CHEEK_L[0], CHEEK_L[1], CL_Y[0], CL_Y[1], 0, AX_Z + SV_WID / 2 + 4.0)
    cheekR = mf.Manifold.batch_hull([box(CHEEK_R[0], CHEEK_R[1], -18.5, 13.0, 0, BASE_T),
                                     cyl_x(CHEEK_R[0], CHEEK_R[1], 0, AX_Z, 13.0),
                                     box(CHEEK_R[0], CHEEK_R[1], -18.5, -11.5, 0, 12.0)])   # v6: boss for the cover screw
    # gussets
    gL = mf.Manifold.batch_hull([box(CHEEK_L[1], CHEEK_L[1] + 5, CL_Y[0], CL_Y[0] + 3, 0, BASE_T),
                                 box(CHEEK_L[1] - 0.01, CHEEK_L[1], CL_Y[0], CL_Y[0] + 3, 0, AX_Z + 9)])
    gR = mf.Manifold.batch_hull([box(CHEEK_R[1], CHEEK_R[1] + 0.01, -9, -6, 0, BASE_T + 8),
                                 box(CHEEK_R[1], CHEEK_R[1] + 0.01, -9, -6, 0, BASE_T)])
    gT = mf.Manifold.batch_hull([box(CHEEK_L[1], CHEEK_L[1] + 4, CL_Y[1] - 3, CL_Y[1], 0, BASE_T),
                                 box(CHEEK_L[1] - 0.01, CHEEK_L[1], CL_Y[1] - 3, CL_Y[1], 0, 12)])
    f = base + cheekL + cheekR + gL + gT
    for hx in HOLE_XS:
        f += cyl_z(BASE_T - 0.01, BASE_T + 2.0, hx, 0, 3.5)
    # cuts
    f -= box(CHEEK_L[0] - 1, CHEEK_L[1] + 1, sv_y0 - SV_CLEAR, sv_y1 + SV_CLEAR,
             AX_Z - SV_WID / 2 - SV_CLEAR, AX_Z + SV_WID / 2 + SV_CLEAR)        # servo window
    for ty in tab_ys:
        f -= cyl_x(CHEEK_L[0] - 1, CHEEK_L[1] + 1, ty, AX_Z, SV_TAB_HOLE_D / 2)
    f -= cyl_x(CHEEK_R[0] - 1, CHEEK_R[0] + BRG_W, 0, AX_Z, BRG_POCKET_D / 2)     # v6: 608 pocket, open to the inside
    f -= cyl_x(CHEEK_R[0] + BRG_W - 0.01, CHEEK_R[1] + 1, 0, AX_Z, BRG_LIP_D / 2)  # lip on the outer face
    for (cx, cy, ztop) in COVER_SCREWS:                                           # M3 self-tap for the cover
        f -= cyl_z(ztop - 7.0, ztop + 1, cx, cy, 1.25)
    cx, cy, ztop = COVER_SCREWS[1]
    f -= cyl_z(ztop, 60, cx, cy, 3.0)                                             # v6: flat seat for the right cover standoff
    for hx in HOLE_XS:
        f -= cyl_z(-1, BASE_T + 1.6, hx, 0, 1.3)                                  # M3 self-tap, blind
    f -= box(SLOT[0], SLOT[1], SLOT[2], SLOT[3], -1, BASE_T + 1)                  # ribbon slot
    f -= box(-14.5, 14.5, -18, 16, -1, 0.5)                                       # relief over the old camera pad
    return f

MASK = None
def load_mask(path):
    # mask (frame coords) above its flat face, grown 0.5 mm sideways and 0.3 mm up: what the cover must clear
    global MASK
    t = trimesh.load(path); v = t.vertices
    m = mf.Manifold(mf.Mesh(vert_properties=np.c_[v[:, 0] - MASK_XC - DX, v[:, 1] - MASK_YC, v[:, 2] - FACE_Z].astype(np.float32),
                            tri_verts=np.asarray(t.faces, np.uint32)))
    m = m ^ box(-60, 60, -40, 40, 0.2, 30)
    MASK = mf.Manifold.batch_boolean([m.translate(d) for d in ([0.5, 0, 0], [-0.5, 0, 0], [0, 0.5, 0], [0, -0.5, 0], [0, 0, 0.3])], mf.OpType.Add)

def cover():
    x0, x1 = COVER_X; y0, y1 = COVER_Y; z1 = COVER_Z + COVER_T_OUT
    d = COVER_T_OUT - COVER_T
    ox0, ox1, oy1 = x0 - d, x1 + d, y1 + d                                   # v8: outer skin grown outward (bottom stays)
    r = 3.0
    outer = mf.Manifold.batch_hull([cyl_z(0, z1 - r, x, y, r) for x in (ox0 + r, ox1 - r) for y in (y0 + r, oy1 - r)] +
                                   [mf.Manifold.sphere(r, SEG).translate([x, y, z1 - r]) for x in (ox0 + r, ox1 - r) for y in (y0 + r, oy1 - r)])
    inner = box(x0 + COVER_T, x1 - COVER_T, y0 + COVER_T, y1 - COVER_T, -1, COVER_Z)
    c = outer - inner
    c -= box(CHEEK_L[0] - 0.4, CHEEK_R[1] + 0.4, y0 - 1, y0 + COVER_T + 0.01, -1, BASE_T + 0.3)   # v7: bottom wall cut only over the frame base
    # bottom wall: open where the cheek and its gusset come down to the base
    c -= box(CHEEK_L[0] - 0.4, CHEEK_L[1] + 5.4, y0 - 1, y0 + COVER_T + 0.5, -1, COVER_Z - 0.01)
    # camera window (rounded rectangle) sized from the field of view
    wx0, wx1, wy0, wy1 = WIN
    rr = 3.0
    c -= mf.Manifold.batch_hull([cyl_z(COVER_Z - 1, z1 + 1, x, y, rr) for x in (wx0 + rr, wx1 - rr) for y in (wy0 + rr, wy1 - rr)])
    # v7: no mask notches - the chassis camera wall is flat, so the walls go right back to it (flush)
    for (cx, cy, ztop) in COVER_SCREWS:
        c += cyl_z(ztop + 0.3, COVER_Z + 0.01, cx, cy, 2.7)                       # standoff down to the cheek
        c += cyl_z(CB_BOSS_Z, COVER_Z + 0.01, cx, cy, CB_BOSS_R)                  # v7: fat boss round the counterbore
        c -= cyl_z(ztop, z1 + 1, cx, cy, 1.7)                                     # M3 clearance
        c -= cyl_z(z1 - CB_DEPTH, z1 + 1, cx, cy, CB_D / 2)                       # v7: counterbore for an M3 socket-cap head
    return c

def fov_window(margin=1.0, angles=(-30, 30), lens_z=(3.0, 5.6)):
    import numpy as _np
    H, V = _np.radians(31.1), _np.radians(24.4)
    pts = []
    for a in _np.linspace(angles[0], angles[1], 13):
        t = _np.radians(a); R = _np.array([[1, 0, 0], [0, _np.cos(t), -_np.sin(t)], [0, _np.sin(t), _np.cos(t)]])
        for lz in lens_z:
            o = R @ _np.array([0, 0, lz]) + [0, 0, AX_Z]
            for u in (-1, 0, 1):
                for w in (-1, 0, 1):
                    for ap in ((-1.2, -1.2), (1.2, 1.2), (-1.2, 1.2), (1.2, -1.2)):   # lens aperture ~2.4 mm
                        d = R @ _np.array([u * _np.tan(H), w * _np.tan(V), 1.0])
                        oo = o + R @ _np.array([ap[0], ap[1], 0])
                        for zp in (COVER_Z, COVER_Z + COVER_T_OUT):
                            k = (zp - oo[2]) / d[2]; pts.append(oo[:2] + k * d[:2])
    pts = _np.array(pts)
    return (pts[:, 0].min() - margin, pts[:, 0].max() + margin, pts[:, 1].min() - margin, pts[:, 1].max() + margin)

WIN = fov_window(0.5, (TILT_LIMIT_DEG[0], TILT_LIMIT_DEG[1]))   # firmware limits +-25 deg

# ---------------- servo envelope (for checks) ----------------
def servo(ref=True):
    if ref and os.path.exists(SV_REF):       # model: shaft along +Z at x=-5.5, tab top z=21.6, horn top 34.2
        t = trimesh.load(SV_REF); v = t.vertices
        t.vertices = np.c_[ARM_L[0] + HORN_INSET + (v[:, 2] - 34.2),   # placed by the horn top face
                            -(v[:, 0] + 5.5), AX_Z - v[:, 1]]
        parts = [p for p in t.split(only_watertight=False) if abs(p.volume) > 1]
        return [mf.Manifold(mf.Mesh(vert_properties=np.asarray(p.vertices, np.float32),
                                    tri_verts=np.asarray(p.faces, np.uint32))) for p in parts]
    bottom_x = TAB_X - SV_BELOW_TAB
    body = box(bottom_x, TAB_X + 4.0, sv_y0, sv_y1, AX_Z - SV_WID / 2, AX_Z + SV_WID / 2)
    tabs = box(TAB_X - 2.2, TAB_X, sv_yc - 16, sv_yc + 16, AX_Z - SV_WID / 2, AX_Z + SV_WID / 2)
    tower = cyl_x(TAB_X, ARM_L[0] - 1.4, 0, AX_Z, 3.0)
    horn = mf.Manifold.batch_hull([cyl_x(ARM_L[0] - 1.4, ARM_L[0], 0, AX_Z, 3.5),
                                   cyl_x(ARM_L[0] - 1.4, ARM_L[0], -14, AX_Z, 2.0)])
    return [body + tabs + tower, horn]   # same shape as the reference branch: body first, horn second

def sleeve():
    # local: x along the axis, flange flush with the cheek's outer face; prints standing on the flange
    bx1 = CHEEK_R[0] + BRG_W                                                          # bearing outer face
    p = cyl_x(ARM_R[0] - 2.8, bx1 + 0.01, 0, 0, SLEEVE_OD / 2)                         # through the bearing into the arm socket
    p += cyl_x(bx1, CHEEK_R[1] - 0.1, 0, 0, SLEEVE_FL_D / 2)                           # flange on the inner race
    p -= cyl_x(ARM_R[0] - 5, CHEEK_R[1] + 1, 0, 0, SLEEVE_ID / 2)                       # screwdriver path
    return p

def to_tri(m):
    me = m.to_mesh()
    return trimesh.Trimesh(np.array(me.vert_properties)[:, :3], np.array(me.tri_verts), process=True)

def to_mask(t):  # frame coords -> mask STL coords (pure shift)
    t = t.copy(); v = t.vertices.copy()
    t.vertices = np.c_[MASK_XC + DX + v[:, 0], MASK_YC + v[:, 1], FACE_Z + v[:, 2]]
    return t

def tilt(m, deg):
    return m.rotate([deg, 0, 0])

def rot_axis(m, deg):  # rotate a frame-coordinate part about the tilt axis
    return m.translate([0, 0, -AX_Z]).rotate([deg, 0, 0]).translate([0, 0, AX_Z])

if __name__ == '__main__':
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    cr, fr = cradle(), frame()
    sv = sorted(servo(), key=lambda m: -m.volume())
    body, horn = sv[0], sv[1]                 # body (with tabs), horn; spline is the smallest
    rest = mf.Manifold.batch_boolean(sv[2:] + [body], mf.OpType.Add) if len(sv) > 2 else body
    to_tri(cr.rotate([90, 0, 0]).translate([0, 0, -PY0])).export(os.path.join(out, 'tilt_cradle_v6.stl'))   # v5.3: prints standing on the bottom edge
    to_tri(fr).export(os.path.join(out, 'tilt_frame_v6.stl'))
    pl = sleeve()
    to_tri(pl.translate([-(CHEEK_R[1] - 0.1), 0, 0]).rotate([0, 90, 0])).export(os.path.join(out, 'tilt_pivot_sleeve_v6.stl'))
    plz = pl.translate([0, 0, AX_Z])
    print('sleeve-frame overlap', round((plz ^ fr).volume(), 3), 'plug-cradle gap', [round(plz.min_gap(rot_axis(cr.translate([0, 0, AX_Z]), a), 5), 2) for a in (-30, 0, 30)])
    if len(sys.argv) > 2: load_mask(sys.argv[2])
    cv = cover()
    if MASK is not None: print('cover-mask overlap', round((cv ^ MASK).volume(), 3), 'frame-mask overlap', round((fr ^ MASK).volume(), 3))
    to_tri(cv.translate([0, 0, -(COVER_Z + COVER_T_OUT)]).rotate([180, 0, 0])).export(os.path.join(out, 'tilt_cover_v8.stl'))
    print('cover window', [round(w, 1) for w in WIN], 'cover bbox', cv.bounding_box())
    print('cover-frame overlap', round((cv ^ fr).volume(), 2), 'cover-servo gap', round(cv.min_gap(body, 10), 2))
    for a in (-25, 0, 25):
        moving = rot_axis(cr.translate([0, 0, AX_Z]), a)
        asm = [to_mask(to_tri(fr)), to_mask(to_tri(moving)), to_mask(to_tri(body)), to_mask(to_tri(rot_axis(horn, a))), to_mask(to_tri(cv))]
        trimesh.util.concatenate(asm).export(os.path.join(out, f'_asm_{a:+d}.stl'))
    for a in (-30, -25, 0, 25, 30):
        c = rot_axis(cr.translate([0, 0, AX_Z]), a); h = rot_axis(horn, a)
        print(f'   cover-cradle gap {cv.min_gap(c, 10):.2f}  cover-horn {cv.min_gap(h, 10):.2f}')
        print(f'tilt {a:+d}: cradle-frame {c.min_gap(fr, 10):.2f}  cradle-servo {c.min_gap(body, 10):.2f}  '
              f'horn-servo {h.min_gap(body, 10):.2f}  horn-frame {h.min_gap(fr, 10):.2f}  horn-in-cradle {(h ^ c).volume():.1f}')
    print('servo body-frame overlap', round((body ^ fr).volume(), 3))
    print('frame bbox', fr.bounding_box(), 'cradle bbox', cr.bounding_box())
    print('servo bbox', body.bounding_box())
