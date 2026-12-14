from rig import *
from updateframe import updated
D=Path(__file__).parent
r=updated(base());p=scene(r)['K/Pack']
old=restore(p['key'])
s=loadjson(D/'witness.json'); pack=mv(old,np.array(s['pack_T']))
for mode,pitch in [('Pollen',-20),('Nectar',20)]:
 for yaw in (39,45,50,55,60,70,90,100,110):
  g=scene(r,mode,pitch=pitch,yaw=yaw)['H/DriveGuard']
  if sep(box(pack),bound(g))>0:continue
  obj=pack.intersect(mv(restore(g['key']),g['T']))
  print(mode,pitch,yaw,0 if obj is None else sum(b.volume for b in obj.solids()),flush=True)
