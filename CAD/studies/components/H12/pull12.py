"""Rear rod withdrawal, no yaw alteration, unpowered. Mesh-only collision screen in actual +16 world frame."""
from mechanical12 import *
def check(p):
 M=setup(24.,p)
 B={k:bb(mesh(k,M[k]))for k in P}
 drop=set();r={}
 def pull(k,dist,ignore=[]):
  a=obj(k,M[k]);start=M[k][:3,3];direction=-(M['Yoke'][:3,0]);D=direction*dist
  lo=B[k][0]+np.minimum(D,0);hi=B[k][1]+np.maximum(D,0)
  obstacles={n:obj(n,M[n])for n,b in B.items()if n!=k and n not in drop and n not in ignore and np.all(np.maximum(lo,b[0])-.0005<np.minimum(hi,b[1]))}
  hits={};near={}
  for z in np.linspace(.25,dist,int(4*dist)):
   a.setTranslation(start+direction*z)
   for n,b in obstacles.items():
    if overlap(a,b):hits.setdefault(n,[]).append(z)
  r[k]={'ignored':list(ignore),'collide':{n:[min(q),max(q)]for n,q in hits.items()},'travel':dist}
  drop.add(k)
  if hits:print('blocked',p,k,r[k]['collide'])
 for s in (-1,1):
  k=f'Rear_shoe_{s}';drop.update(a for a in P if a.startswith('GuideFix_'+k+'_'))
  pull(k,50.,[f'Gray_{s}',f'Embed_{k}_0',f'Embed_{k}_1'])
  pull(f'Guide_rod_{s}',106.,[f'Bronze_{s}'])
 return r
if __name__=='__main__':
 r={str(p):check(p)for p in(0.,-20.,20.)};Path('rodservice.json').write_text(json.dumps(r,indent=1))
