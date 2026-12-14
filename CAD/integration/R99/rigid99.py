"""Inspect R53 flange clearance with FIELD spherical envelopes, not an overlap claim for a powered nip.
Each sampled ball is centered on the yaw axis. Actual field hole sag reported separately, no stretch assumed.
"""
from assembly98 import *
import fcl
from localview import verts0
def audit(j):
 results={}
 for tag,r in rig.RADII.items():
  sag=.442 if tag=='Pollen' else .713
  fixed=j.group(tag)['fixed'];u=objs(fixed)
  rec={};base=134.585
  for yy in [-1.,0.,1.]:
   row=[]
   for zz in np.unique(np.r_[np.arange(99.,152.01,.25),114.585,134.585]):
    center=np.array([0.,yy,zz])
    point=fcl.CollisionObject(fcl.Sphere(.01),fcl.Transform(center))
    values={n:float(rig.gap(a,point)+.01-r)for n,(a,q)in u.items()}
    v0,k=min((v,n)for n,v in values.items()if '120_5M_9' not in n)
    row.append([zz,k,v0,min(v for n,v in values.items()if '120_5M_9'in n),min(v for n,v in values.items()if '16T'not in n and '120_5M_9'not in n)])
   c=[a[0]for a in row if a[2]<0]
   rec[str(yy)]=dict(samples=len(row),min_hard=min(row,key=lambda a:a[2]),min_other=min(row,key=lambda a:a[4]),intrusion_z=[min(c),max(c)],count=len(c))
  k='F/1_16T_134.585';H=j.solid(fixed[k])
  # Kernel calculation independent of the four omitted triangles on the thread surfaces.
  p=b.Vertex(0,0,base);d=H.distance_to(p)
  witness=H.closest_points(p)
  witness=np.array([list(q)for q in witness])
  rec['native_witness']=dict(name=k,radius=r,Z=base,distance=d,clearance=d-r,field_hole_sag_allowance=sag,reference_gap_if_sag=d-r+sag,closest=witness)
  print(tag,rec,flush=True)
  results[tag]=rec
  report(D/'hard99.json',results)
def witness(j):
 tag='Nectar';g=j.group(tag,yaw=90.)
 cap={**g['fixed'],**g['receiver']}
 for n in cap:cap[n]['col']=('#f67053' if '16T'in n else '#cda86d' if '5M'in n else cap[n]['col'])
 view(cap,'R99  /  Fixed throat and rotating pairs','Nectar at +90° yaw     •     Red pulleys obstruct the centered ball     /     Shafts and supports include envelopes','R99-interface.png',eye=(1.3,.8,.54),dim=(1460,1000))
if __name__=='__main__':
 j=Joined();audit(j);witness(j)
