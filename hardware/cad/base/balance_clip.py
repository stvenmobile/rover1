"""
rover1 LiPo balance-plug clip v1: snap-in clip that sits on the plate top under the nut of one of the battery
holder's front screws (plate holes (80, 22) / (100, 22)).
Plug: 15 mm wide x 8.3 mm thick plastic block. It presses down into a U channel and two chamfered lips snap over
its top edge; pull up to release.
Print as exported: tab flat on the bed, channel open upward, no supports.
Run: python3 balance_clip.py <outdir>
"""
import sys, os, trimesh, manifold3d as mf

PLUG_W, PLUG_T = 15.0, 8.3
CLR_W, CLR_T = 0.2, 0.2      # slack round the plug so the lips do the holding
WALL = 1.8                   # side walls flex outward as the plug goes in (PETG)
BASE = 2.5                   # floor and mounting tab thickness (sits under the nut)
LIP = 0.9                    # how far each lip reaches over the plug
LIP_H = 1.6                  # lip height; top half chamfered for snap-in
LEN = 12.0                   # clip length along the plug
TAB = 11.0                   # tab length beyond the wall
HOLE = 3.4                   # M3

def build():
    iw = PLUG_W + CLR_W
    ih = PLUG_T + CLR_T
    x0, x1 = -iw / 2 - WALL, iw / 2 + WALL
    ytop = BASE + ih + LIP_H
    pts = [(x0 - TAB, 0), (x1, 0), (x1, ytop), (iw / 2 - LIP + 0.0, ytop),
           (iw / 2 - LIP, BASE + ih + LIP_H / 2), (iw / 2, BASE + ih), (iw / 2, BASE),
           (-iw / 2, BASE), (-iw / 2, BASE + ih), (-iw / 2 + LIP, BASE + ih + LIP_H / 2),
           (-iw / 2 + LIP, ytop), (x0, ytop), (x0, BASE), (x0 - TAB, BASE)]
    body = mf.CrossSection([pts]).extrude(LEN)            # profile in XY, length along Z
    hx = x0 - TAB / 2
    body = body - mf.Manifold.cylinder(BASE + 2, HOLE / 2, HOLE / 2, 48).rotate([-90, 0, 0]).translate([hx, -1, LEN / 2])
    body = body.rotate([90, 0, 0])                        # Y up -> Z up for the bed (tab flat)
    bb = body.bounding_box()
    return body.translate([-bb[0], -bb[1], -bb[2]])

if __name__ == '__main__':
    b = build(); mm = b.to_mesh()
    t = trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts)
    print('bbox', [round(v, 2) for v in t.extents], 'watertight', t.is_watertight)
    t.export(os.path.join(sys.argv[1], 'balance_clip_v1.stl'))
