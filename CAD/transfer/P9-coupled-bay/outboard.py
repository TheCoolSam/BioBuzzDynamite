"""Study one actual-size relocated upright battery bay paired to the short rear paddle drive.
Conservative geometry witness; not a mount/operating release. Uses original CAD fixture bank.
"""
from rear_seed import *
from math import hypot, sin, cos, radians
LABELS=[('P0','Pollen',-20,0),('P+','Pollen',-20,145),('P-','Pollen',-20,-145),
        ('N0','Nectar',20,0),('N+','Nectar',20,145),('N-','Nectar',20,-145)]
omit=('K/Pack','K/Strap','K/Shoe','K/Cable')
def fixtures(v):
 rows=[]
 for label,mode,pitch,yaw in LABELS:
  d=scene(v,mode,pitch=pitch,yaw=yaw)
  rr=atlas(d,[-151,-214,0],[254,214,330])
  rows.extend((label,n,B)for n,B,g in rr if not n.startswith(omit))
 return rows
def distances(A,B):
 return np.linalg.norm(np.maximum(0,np.maximum(A[:,None,0,:]-B[None,:,1,:],B[None,:,0,:]-A[:,None,1,:])),axis=2)
def local_tube(a,b,r,w,count=24):
 p=np.linspace(a,b,count+1);pad=np.array([r,w/2,r])
 return np.stack((np.minimum(p[:-1],p[1:])-pad,np.maximum(p[:-1],p[1:])+pad),axis=1)
def main():
 d=fixtures(updated(base()));B=np.stack([r[2]for r in d]);opts=json.loads((D/'all_rear.json').read_text())['orientations']
 capsules=[];miss=[]
 for axis,sign in [('parallelY+',1.),('parallelY-',-1.)]:
  for row in opts[axis]['top']:
   x,y,z=row['face_XYZ'];plane=y+18*sign
   f=np.array([x,plane,z]);r=np.array([-39.5,plane,37.])
   belt=local_tube(f,r,14.415,9)
   q=distances(belt,B).min(axis=0);i=np.argmin(q)
   entry=dict(pose=row['face_XYZ'],orient=axis,plane=plane,min_belt_gap=float(q[i]),
      nearest=[d[i][0],d[i][1]],nominal_pitch_length=80+2*hypot(x+39.5,z-37.))
   if q[i]<2:miss.append(entry);continue
   capsules.append((entry,np.concatenate([belt,np.array([row['bounds']])])))
 out=[];battery=[]
 # K_033 nominal local [-45.25,-11.50,-90.50] to [45.25,11.50,56.75].
 # A 2 mm pad around pack-case width reserves a thin seat clearance, NOT straps.
 P=np.array([[-47.25,-13.50,-90.50],[47.25,13.50,56.75]])
 for tx,ty,floor,yaw,tilt in product(range(-120,201,16),(-192,-180,-166,-152,152,166,180,192),(56.,72.,88.,106.,120.,136.),(0.,90.),(0.,12.,-12.,24.,-24.,36.,-36.)):
  # Preserve an upright / diagonal long axis, not horizontal. Transformed strip AABBs enclose geometry.
  g=Z(yaw)@Yrot(tilt)
  cuts=np.linspace(P[0,2],P[1,2],12)
  boxes=np.stack([bb(points(vertices(np.array([[P[0,0],P[0,1],a],[P[1,0],P[1,1],b]])),g))for a,b in zip(cuts[:-1],cuts[1:])])
  origin=np.array([tx,ty,floor-boxes[:,0,2].min()]);boxes+=origin
  if boxes[:,0,0].min()<-146 or boxes[:,1,0].max()>244 or max(abs(boxes[:,:,1]).ravel())>209:continue
  # Avoid touching the protected ball volume even when the old intake geometry misses it.
  path=np.concatenate([np.array([(x,0.,91-(x-42.5)*10./192.5)for x in np.arange(0,248.,3.)]),np.array([(0.,0.,z)for z in np.arange(90.,232.,3.)])])
  pathgap=np.linalg.norm(np.maximum(0,np.maximum(boxes[:,None,0,:]-path[None,:,:],path[None,:,:]-boxes[:,None,1,:])),axis=2).min()-47.6
  if pathgap<2:continue
  ext_=ext(boxes);potential=np.flatnonzero(np.all((ext_[0]-2<=B[:,1])&(ext_[1]+2>=B[:,0]),axis=1))
  q=distances(boxes,B[potential]).min() if len(potential) else 2.
  if q<2:continue
  T_=T(*origin)@g
  row={'origin':origin,'tilt_from_vertical':tilt,'orientation_z':yaw,'case_bounds':ext_,'pack_T':T_,'ballpath_gap':float(pathgap)}
  battery.append(row)
  for a,c in capsules:
   gap=float(distances(boxes,c).min())
   if gap>=2:out.append({**row,'rear_drive':a,'pack_to_drive':gap})
 out.sort(key=lambda q:(q['case_bounds'][0,2],abs(q['origin'][1]),abs(q['tilt_from_vertical']),q['rear_drive']['nominal_pitch_length']))
 report(D/'outboard.json',dict(scoped_fixture_boxes=len(d),rear_routes_pass=len(capsules),rear_route_rejects=miss,independent_battery_cases=len(battery),
                          battery_examples=battery[:12],pair_candidates=len(out),best=out[:15],
                          scope='No old battery hardware retained, must replace seat, strap and harness. Conservative strip AABBs, six representative poses only; no motor mount landing, tension or wear certification.'))
 print('routes',len(capsules),'battery',len(battery),'together',len(out),flush=True)
 for row in out[:4]:print(row['origin'],row['tilt_from_vertical'],row['rear_drive'],row['pack_to_drive'],flush=True)
if __name__=='__main__':main()
