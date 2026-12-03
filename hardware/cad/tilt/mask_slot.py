import sys, trimesh, manifold3d as mf, numpy as np
sys.path.insert(0,'.'); import tilt_mount as T
def M(t): return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices,np.float32), tri_verts=np.asarray(t.faces,np.uint32)))
mask=M(trimesh.load(sys.argv[1]))
x0,x1,y0,y1=T.SLOT
slot=T.box(T.MASK_XC+T.DX+x0, T.MASK_XC+T.DX+x1, T.MASK_YC+y0, T.MASK_YC+y1, 30, 40)
cx0,cx1,cy0,cy1=T.CABLE_SLOT
slot=slot+T.box(T.MASK_XC+T.DX+cx0, T.MASK_XC+T.DX+cx1, T.MASK_YC+cy0, T.MASK_YC+cy1, 30, 40)
out=mask-slot
print('removed', round(mask.volume()-out.volume(),1),'mm3')
T.to_tri(out).export(sys.argv[2])
