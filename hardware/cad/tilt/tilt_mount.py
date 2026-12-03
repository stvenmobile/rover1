"""
rover1 camera tilt mount - Pi Camera v2 on one micro servo (Corona DS-929MG by default).

Frame coordinates (mm): x along the tilt axis (servo at -x), y up, z forward from the OUTER face of the
mask (z = 0 is the mask face). Mask STL coordinates: X = XC + DX + x, Y = YC + y, Z = FACE_Z + z.
v3 (2026-11-28): the mask's outside is its +Z side (the convex side, with the standoff columns); v1/v2
wrongly mounted on the inside. Between the standoff columns (mask X 48..127) there is 79 mm, so the
assembly sits 16.5 mm off centre (camera toward the pivot side) and uses the two old holes at new x.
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
SV_TAB_HOLE_D = 1.9                  # pilot for the servo's tab screws (self-tapping, ~2 mm)
SV_BELOW_TAB = 21.6                  # body bottom to the TOP of the tabs (what rests on the cheek)
SV_TAB_TO_HORN = 11.9                # flat tab face (under the screw heads) to the top of the disc horn - Steve measured
# v2: no relief pockets around the tab holes - they broke through to the window and the cheek edge.
# Shave the small raised rings on the servo's tabs flat instead.
HORN_R = 11.5                        # round pad on the cradle arm
HORN_INSET_D, HORN_INSET = 20.5, 1.0 # pocket for the 20 mm disc horn
HORN_SCREWS = 10.0                   # two M2 self-tapping screws, this far apart
SV_REF = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'servo_DS-929MG_ref.stl')
SV_CLEAR = 0.3
# camera (Raspberry Pi Camera v2): 25 x 23.86 board, M2 holes 21 x 12.5, lens 9.46 below the top edge
CAM_W, CAM_H = 25.0, 23.86
CAM_HOLE_X, CAM_HOLE_TOP, CAM_HOLE_PITCH = 10.5, 2.0, 12.5
CAM_LENS_FROM_TOP = 9.46
# geometry
AX_Z = 19.0                          # tilt axis in front of the mask face
STANDOFF = 2.0                       # board front face to the back of the cradle front plate
PLATE_T = 2.0
ARM_L = (-17.5, -13.0)               # cradle arm on the servo side (x range)
ARM_R = (13.0, 17.0)                 # cradle arm on the pivot side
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
    armL = mf.Manifold.batch_hull([box(ARM_L[0], ARM_L[1], PY0, PY1, pz0, pz1), cyl_x(ARM_L[0], ARM_L[1], 0, 0, 8.0),
                                   cyl_x(ARM_L[0], ARM_L[1], 0, 0, HORN_R)])             # disc horn
    armR = mf.Manifold.batch_hull([box(ARM_R[0], ARM_R[1], PY0, PY1, pz0, pz1), cyl_x(ARM_R[0], ARM_R[1], 0, 0, 6.5)])
    c = plate + armL + armR
    for hx in (-CAM_HOLE_X, CAM_HOLE_X):
        for hy in hole_ys:
            c += cyl_z(0, pz0 + 0.01, hx, hy, 2.2)
    for hx in (-CAM_HOLE_X, CAM_HOLE_X):
        for hy in hole_ys:
            c -= cyl_z(-1, pz1 + 1, hx, hy, 0.85)          # M2 self-tap pilot
    c -= box(-6.0, 6.0, lens_y - 11.0, lens_y + 5.5, pz0 - 0.5, pz1 + 1)   # lens module + its flex connector
    c -= cyl_x(ARM_L[0] - 1, ARM_L[1] + 1, 0, 0, 3.25)    # screwdriver access to the horn screw
    c -= cyl_x(ARM_L[0] - 1, ARM_L[0] + HORN_INSET, 0, 0, HORN_INSET_D / 2)   # disc horn pocket
    for hy in (-HORN_SCREWS / 2, HORN_SCREWS / 2):
        c -= cyl_x(ARM_L[0] - 1, ARM_L[1] + 1, hy, 0, 0.8)                      # M2 self-tap pilots
    c -= cyl_x(ARM_R[0] - 1, ARM_R[1] + 1, 0, 0, 1.3)     # M3 pivot screw, self-tapping
    return c

# ---------------- frame ----------------
TAB_X = ARM_L[0] + HORN_INSET - SV_TAB_TO_HORN                       # cheek face that the tabs rest on
CHEEK_T = 6.0                                        # v2: was 4
CHEEK_L = (TAB_X, TAB_X + CHEEK_T)                   # tabs rest on its outer (-x) face
CHEEK_R = (ARM_R[1] + GAP, ARM_R[1] + GAP + 5.0)
sv_y0, sv_y1 = -(SV_LEN - SV_SHAFT_END), SV_SHAFT_END   # servo body: long end down
sv_yc = (sv_y0 + sv_y1) / 2
tab_ys = [sv_yc - SV_TAB_HOLES / 2, sv_yc + SV_TAB_HOLES / 2]
CL_Y = (min(tab_ys) - 6.0, max(tab_ys) + 6.0)        # v2: 6 mm of material beyond each hole (was 3)
BASE_Y = (CL_Y[0], 19.5)
SLOT = (-10.5, 10.5, -16.0, -8.8)                        # ribbon slot in the base
CABLE_SLOT = (-50.0, -40.0, 10.5, 15.5)                  # servo cable + 3-pin plug through the mask (frame coords)

# ---------------- cover (v4) ----------------
COVER_T = 2.0
TILT_LIMIT_DEG = (-25, 25)       # rover_hw.h TILT_MIN/MAX_DEG
COVER_GAP = 0.8
COVER_X = (-50.7 - COVER_GAP - COVER_T, CHEEK_R[1] + 0.6 + COVER_T)   # servo end .. pivot cheek (flush screw)
COVER_Y = (CL_Y[0], 20.1 + COVER_T)                                  # bottom flush with the cheek, top above the base
COVER_Z = 32.0                                                       # inside of the front wall
COVER_SCREWS = [((CHEEK_L[0] + CHEEK_L[1]) / 2, 11.5, AX_Z + SV_WID / 2 + 4.0),   # left cheek front edge (z 29)
                (CHEEK_R[1] - 2.0, 0.0, AX_Z + 7.0)]   # kept outboard of the cradle arm                  # right cheek front edge (z 26)
WIN = None   # set below from the field of view

def frame():
    base = box(CHEEK_L[0], CHEEK_R[1], BASE_Y[0], BASE_Y[1], 0, BASE_T)
    base += box(min(HOLE_XS) - 5.0, CHEEK_L[0] + 0.01, -7.0, 7.0, 0, BASE_T)   # ear for the outer hole
    cheekL = box(CHEEK_L[0], CHEEK_L[1], CL_Y[0], CL_Y[1], 0, AX_Z + SV_WID / 2 + 4.0)
    cheekR = mf.Manifold.batch_hull([box(CHEEK_R[0], CHEEK_R[1], -9, 9, 0, BASE_T),
                                     cyl_x(CHEEK_R[0], CHEEK_R[1], 0, AX_Z, 7.0)])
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
    f -= cyl_x(CHEEK_R[0] - 1, CHEEK_R[1] + 1, 0, AX_Z, 1.7)                     # M3 clearance (bearing)
    f -= mf.Manifold.cylinder(1.8, 1.7, 3.5, SEG).rotate([0, 90, 0]).translate([CHEEK_R[1] - 1.8 + 0.01, 0, AX_Z])  # countersink, flush head
    for (cx, cy, ztop) in COVER_SCREWS:                                           # M3 self-tap for the cover
        f -= cyl_z(ztop - 7.0, ztop + 1, cx, cy, 1.25)
    for hx in HOLE_XS:
        f -= cyl_z(-1, BASE_T + 1.6, hx, 0, 1.3)                                  # M3 self-tap, blind
    f -= box(SLOT[0], SLOT[1], SLOT[2], SLOT[3], -1, BASE_T + 1)                  # ribbon slot
    f -= box(-14.5, 14.5, -18, 16, -1, 0.5)                                       # relief over the old camera pad
    return f

def cover():
    x0, x1 = COVER_X; y0, y1 = COVER_Y; z1 = COVER_Z + COVER_T
    r = 3.0
    outer = mf.Manifold.batch_hull([cyl_z(0, z1 - r, x, y, r) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)] +
                                   [mf.Manifold.sphere(r, SEG).translate([x, y, z1 - r]) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])
    inner = box(x0 + COVER_T, x1 - COVER_T, y0 + COVER_T, y1 - COVER_T, -1, COVER_Z)
    c = outer - inner
    c -= box(x0 - 1, x1 + 1, y0 - 1, y0 + COVER_T + 0.01, -1, BASE_T + 0.3)    # bottom wall rests on the base plate edge
    # bottom wall: open where the cheek and its gusset come down to the base
    c -= box(CHEEK_L[0] - 0.4, CHEEK_L[1] + 5.4, y0 - 1, y0 + COVER_T + 0.5, -1, COVER_Z - 0.01)
    # camera window (rounded rectangle) sized from the field of view
    wx0, wx1, wy0, wy1 = WIN
    rr = 3.0
    c -= mf.Manifold.batch_hull([cyl_z(COVER_Z - 1, z1 + 1, x, y, rr) for x in (wx0 + rr, wx1 - rr) for y in (wy0 + rr, wy1 - rr)])
    for (cx, cy, ztop) in COVER_SCREWS:
        c += cyl_z(ztop + 0.3, COVER_Z + 0.01, cx, cy, 2.7)                       # standoff down to the cheek
        c -= cyl_z(ztop, z1 + 1, cx, cy, 1.7)                                     # M3 clearance
        c -= mf.Manifold.cylinder(1.8, 1.7, 3.5, SEG).translate([cx, cy, z1 - 1.8 + 0.01])   # countersink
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
                        for zp in (COVER_Z, COVER_Z + COVER_T):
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
    return body + tabs + tower + horn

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
    to_tri(cr.translate([0, 0, -pz1]).rotate([180, 0, 0])).export(os.path.join(out, 'tilt_cradle.stl'))
    to_tri(fr).export(os.path.join(out, 'tilt_frame.stl'))
    cv = cover()
    to_tri(cv.translate([0, 0, -(COVER_Z + COVER_T)]).rotate([180, 0, 0])).export(os.path.join(out, 'tilt_cover.stl'))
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
