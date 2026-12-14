"""HOLD: compare single flat saddle-to-spine ligament paths on the I27 seat plane."""
from handoff21_stock_bearing import *
import scene_i as si
RAY=np.array([-2**-.5,0.,2**-.5])
U=np.array([2**-.5,0.,2**-.5])
def arm(a,c,w=8.):
 x=c-a
 p=b.Plane(origin=tuple((c+a)/2),x_dir=tuple(x),z_dir=tuple(RAY))
 return p.location*b.Box(float(np.linalg.norm(x))+2,w,3.43)
def run():
 j=A.Joined();rows=[]
 guide=b.import_step(str(HERE/'I17-guide-relief-HOLD.step'))
 for name,r in rig.RADII.items():
  worlds=[]
  for pitch in (-20.,0.,20.):
   _,f,z,m,l=A.assemble(j.v,j.R,j.C,name,pitch)
   mm={}
   for side in (-1,1):
    key=f'H/Outlet_{side}'
    add(mm,key,mv(b.import_brep(str(HERE/f'I21-outlet-{side}-local-HOLD.brep')),m[key]['T']))
   add(mm,'I/Guide',mv(guide,T(0.,28. if name=='Nectar'else 0.,0.)))
   worlds.append((pitch,Set({**f,**z,**m,**l,**packed(mm,'I19'+name+str(pitch))})))
  for sign in (-1,1):
   E=np.array([0.,sign,0.]);y0=46.5 if name=='Pollen' else 54.
   C=np.array([10.,sign*y0,216.])+RAY*(22+1.5-3.43/2.)
   for first,mid,finish in product((-5.,0.,5.),(12.,21.,30.),(39.,43.,47.)):
    # Minimum 4.5 mm nominal overlap with the outboard seat wall at arm entry.
    a=C+first*U+E*5.5
    m=C+mid*U+E*(66.-y0)
    e=C+finish*U+E*(72.-y0)
    s=arm(a,m).fuse(arm(m,e)).clean()
    assert s.is_valid and len(s.solids())==1
    patch={}
    tag=f'I28-{name}-{sign}-{first}-{mid}-{finish}'
    add(patch,tag,s)
    # New trial meshes only in RAM. Cached verified fixtures are read unchanged.
    q=patch[tag];vv,ff,no=si.mesh(q['master'],.045,.22)
    si.repo[q['key']]=(vv.astype('float32'),ff)
    g=Set({tag:{k:q[k] for k in ('T','key','unit','col','sku')}})
    near=[]
    for p,world in worlds:
     c=g.cross(world,.01)
     near.append(dict(pitch=p,**c))
    rows.append(dict(mode=name,side=sign,first=first,mid=mid,finish=finish,endpoint=e,nearest=min(t['nearest_mm']for t in near),rigid=near))
   best=sorted([r for r in rows if r['mode']==name and r['side']==sign],key=lambda r:r['nearest'],reverse=True)[:3]
   print(name,sign,[(k['first'],k['mid'],k['finish'],k['nearest'],min(k['rigid'],key=lambda t:t['nearest_mm'])['nearest_pair'])for k in best],flush=True)
   report(HERE/'evidence/upper28_routes.json',dict(scope='Candidate 8mm flat straps to Y±72 only; not bearing-connected, spine-connected or drilled. Three pitch poses, matched fixed hood. No ball, yaw, bolt, dynamic mode or structure clearance in this search.',rows=rows))
if __name__=='__main__':run()
