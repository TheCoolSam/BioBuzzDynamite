"""First two-rod linear rail packaging for the R86 translating inlet, not a landed support or retainer."""
from cad73 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
retired=('Orange_-1','Gray_-1','Sleeve_0','Post_0','Anchor_0_-1','Bearing_0_-1','Roller_spacer_0_-1')
O=np.array([90.,248.])
states={}
for tag,r in RADII.items():
 all=[]
 for pitch in np.linspace(-20,20,9):
  f=scene(v,tag,pitch=pitch)
  all.append((pitch,atlas({n:g for n,g in f.items()if (stock_parts(n) or n.startswith('H/')) and n.split('/')[-1]not in retired},[-123,-60,280],[-29,74,364])))
 states[tag]=all
def sm(z):
 best=(5.,None)
 for tag,r in RADII.items():
  yv=14. if tag=='Pollen'else 42.
  x,a=z
  p0=cyl([x,25.,a],[0,1,0],3.,64.)
  p1=cyl([x,yv,a],[0,1,0],6.5,14.)
  for pitch,q in states[tag]:
   for shape in (p0,p1):
    d=score(shape,q)
    if d[0]<best[0]:best=(d[0],tag+'/'+str(pitch)+'/'+d[1])
  for t in np.linspace(-15.,48.,22):
   phi=np.radians(t);P=O+(48+r-1.55)*np.array([-np.cos(phi),np.sin(phi)])
   M=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([P[0],0.,P[1]])))
   for H in (p0,p1):
    d=gap(H[0],M)
    if d<best[0]:best=(d,tag+' arc ball '+str(t))
 return best
out=[]
for x,z in itertools.product((-113.,-101.,-89.,-77.,-66.,-55.,-44.,-34.),(309.,317.,325.,333.,341.,349.,357.)):
 u=sm((x,z))
 out.append(dict(x=x,z=z,nearest=u,local_offset_distance_to_tie=float(np.hypot(x+61,z-289))))
chosen=[v for v in out if v['nearest'][0]>=2. and v['local_offset_distance_to_tie']<=75.]
pairs=[]
for a,b in itertools.combinations(chosen,2):
 d=np.hypot(a['x']-b['x'],a['z']-b['z'])
 if d>=15.:
  pairs.append([a,b,float(d)])
print('eligible',len(chosen),'pairs',len(pairs),'nearest good',sorted(chosen,key=lambda z:z['local_offset_distance_to_tie'])[:5],flush=True)
(U/'rod89.json').write_text(json.dumps(dict(axes=out,pairs=pairs[:50]),indent=2))
