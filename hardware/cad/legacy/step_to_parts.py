import sys  # usage: python3 step_to_parts.py <P3766...ENVELOPE.stp> <jetson_parts.stl>  (drops the overall envelope solid)
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopoDS import TopoDS_Compound
from OCP.BRep import BRep_Builder
r=STEPControl_Reader(); r.ReadFile(sys.argv[1]); r.TransferRoots(); s=r.OneShape()
bld=BRep_Builder(); comp=TopoDS_Compound(); bld.MakeCompound(comp); n=0
ex=TopExp_Explorer(s,TopAbs_SOLID)
while ex.More():
  b=Bnd_Box(); BRepBndLib.Add_s(ex.Current(),b,True); p0=b.CornerMin();p1=b.CornerMax()
  if not (p1.X()-p0.X()>101 or p1.Y()-p0.Y()>80): bld.Add(comp,ex.Current()); n+=1
  ex.Next()
print(n)
BRepMesh_IncrementalMesh(comp,0.15,False,0.4,True)
StlAPI_Writer().Write(comp,sys.argv[2])
