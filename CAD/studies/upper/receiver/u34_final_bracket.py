"""First drill-bearing support proxy with actual holes. Do not machine."""
from u32b_mount import *
import u32b_mount as B
import u33_tower_ligament as L
import u33_180 as S
H=((28.5,205.),(39.,209.))
RZ=(184.,198.)
def drill(x,y,z,r,dep):
 return b.Pos(x,y,z)*b.Rot(90,0,0)*b.Cylinder(r,dep)
def outline(s,uncut=False):
 xy=[(12.75,176.5),(25.25,176.5),(25.25,198.),(46.,195.5),(46.,221.),(29.,221.),(22.,211.25),(12.75,218.)]
 p=xzp(xy,-75.999 if s<0 else 70.,5.999)
 if uncut:return p
 p=p.cut(*(drill(x,s*73,z,2.2,12.)for x,z in H),*(drill(19.,s*73,z,3.022,12.)for z in RZ))
 assert p.is_valid and len(p.solids())==1
 return p
if __name__=='__main__':
 v=base();vs=scene(v,'Pollen',0.);data={}
 for s,k in [(-1,'H/Tower_L'),(1,'H/Spine')]:
  T=mv(restore(vs[k]['key']),vs[k]['T'])
  part=outline(s,True)
  out={}
  for x,z in H:
   tr=L.rays(T,x,s*77.715,z)
   bo=L.rays(part,x,s*73,z)
   out[f'm4_{x}_{z}']=[round(tr[0]-2.2,3),round(bo[0]-2.2,3)]
  for z in RZ:
   bo=L.rays(part,19,s*73,z)
   out[f'rexRodSeat_19_{z}']=round(bo[0]-3.022,3)
  seat=outline(s)
  print(k,out,flush=True);data[k]=out
 (p/'u34_final_bracket.json').write_text(json.dumps(data,indent=1)+'\n')
