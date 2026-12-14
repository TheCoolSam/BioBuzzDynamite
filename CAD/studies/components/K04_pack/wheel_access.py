"""Optional guard service-access study only. Does not modify K04A. No structural or physical test."""
import pre,overlay,math,numpy as np,json,fcl
from pathlib import Path
e=pre.e
def T(x=0,y=0,z=0):
 v=np.eye(4);v[:3,3]=[x,y,z];return v
def turn(a):
 c=math.cos(a);s=math.sin(a)
 return np.array([[c,0.,s,0.],[0,1.,0,0],[-s,0.,c,0],[0,0,0,1.]])
def rotated(k,M):
 t=np.eye(4);t[:3]=e.trans(k);u=M@t;v=e.unit(k)
 return fcl.CollisionObject(e.model(k[0],v['id']),fcl.Transform(np.ascontiguousarray(u[:3,:3]),np.ascontiguousarray(u[:3,3])))
def run(rec_path="K04A.json"):
 overlay.combine(e)
 rec=json.load(open(rec_path)); gdr=rec['board']['Guard'];rows=[];axs={}
 for side,s in [('L',1),('R',-1)]:
  for axle,cx,delta in [('F',212.,-16.),('R',-92.,16.)]:
   k='K_'+axle+side+'_';probe=[cx+delta,177.04*s,64.15]
   declared=[(n,rec['tools'][n[2:]])for n in [k+'wheelbolt%d'%i for i in range(4)]]
   first=min(math.hypot(x-probe[0],z-probe[2])-.5*d-5.25 for x,z,d in gdr)
   edge=min(probe[0]+146,266-probe[0],probe[2]-14,(102 if cx<0 else 110)-probe[2])-5.25
   inside=e.bounds(k+'wheel')
   xz=e.pts(k+'wheel')[:,[0,2]]-[cx,48.15]
   R=float(np.linalg.norm(xz,axis=1).max());offset=207.43-max(np.abs(inside[:,1]))
   axs[k]=dict(center_xz=[probe[0],probe[2]],closest_drill_ligament=first,edge_lb=edge,air_to_armor=offset,swept_outer_radius=R)
   for n,(ctr,v,r) in declared:
    dx,dz=ctr[0]-cx,ctr[2]-48.15
    ang=math.atan2(dz,dx)-math.atan2(16.,delta)
    M=T(cx,0,48.15)@turn(ang)@T(-cx,0,-48.15)
    err=np.linalg.norm((M@[*ctr,1.])[:3]-np.array([probe[0],s*177.,64.15]))
    assert err<.0001
    item={}
    for label,h,diam,L in [('driver',177.04,9.,105.),('bolt_head',173.04,7.,85.)]:
     obj,box=pre.driver((probe[0],s*h,probe[2]),v,diam/2,L)
     test=[]
     for other in e.keys('KYPH'):
      if other in (n,'K_Guard_'+side):continue
      group=other.startswith(k+'wheel')
      bounds=e.bounds(other)
      if not group and (np.minimum(bounds[1],box[1])-np.maximum(bounds[0],box[0])< -2.).any():continue
      d=e.dist(obj,rotated(other,M)if group else e.item(other))
      test.append((d,other))
     item[label]=dict(min_pair=min(test),blocked=[o for d,o in test if d<=.001],hole_radial_clearance=5.25-diam/2)
    print(n,'angle',round(math.degrees(ang)%360,2),'driver',item['driver']['min_pair'],'head',item['bolt_head']['min_pair'],flush=True)
    rows.append(dict(name=n,error=err,degrees=math.degrees(ang)%360,**item))
 for a in axs:print(a,axs[a],flush=True)
 Path('wheel_access.json').write_text(json.dumps(dict(axes=axs,bolts=rows),indent=1))
if __name__=='__main__':run()
