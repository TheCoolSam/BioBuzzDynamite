"""Shared CAD derivatives for on-site interference screens and render. Never a source for machining."""
from idler import *
import studio,fcl,hashlib,os
real=rig.verts;repo={};miss={}
cache=HERE/'derived';cache.mkdir(exist_ok=True)
def verts(k):
 return repo[k] if k in repo else real(k)
rig.verts=studio.verts=verts
def packed(m,rev='I01'):
 out={}
 for n,q in m.items():
  key=q['key'] if q['key'].startswith('v')else rev+'_'+q['key']
  z=cache/(key+'.npz')
  if key not in repo:
   if z.is_file():
    f=np.load(z);vv,ff,u=f['v'],f['f'],int(f['missing'])
   else:
    vv,ff,u=mesh(q['master'],.045,.22)
    vv=vv.astype('float32')
    np.savez_compressed(z,v=vv,f=ff,missing=u)
   repo[key]=(vv,ff);miss[key]=u
  out[n]=dict(T=q['T'],key=key,unit=q['unit'],col=q['col'],sku=q['sku'])
 return out
def tr(g,t):
 return {n:rig.placed(q,t@q['T'])for n,q in g.items()}
def picture(g,name,title,subtitle,eye=(1.02,-1.30,.72),size=(1550,1040),**kw):
 im=studio.image(g,eye=eye,size=size,pad=40,aa=2,**kw)
 p=studio.sheet(im,title,subtitle,footer='FTC 9225    /    RAGNAR V2       •       FORK BED')
 p.save(HERE/name)
class Set:
 def __init__(self,g):
  self.g=g;self.names=list(g);self.b=np.array([rig.bound(q)for q in g.values()]);self.objects={}
 def obj(self,i):
  if i not in self.objects:self.objects[i]=rig.obj(self.g[self.names[i]])
  return self.objects[i]
 def cross(self,b,tol=.01,own=False):
  v=np.maximum(0.,np.maximum(self.b[:,None,0]-b.b[None,:,1],b.b[None,:,0]-self.b[:,None,1]))
  d=np.einsum('ijk,ijk->ij',v,v)
  if own:d[np.tril_indices_from(d)]=np.inf
  order=np.argsort(d.ravel());size=len(b.names);best=np.inf;nm=None;flags=[];count=0
  for h in order:
   i,j=divmod(int(h),size)
   if d[i,j]>(max(best,tol)+1e-5)**2:break
   dist=max(0.,rig.gap(self.obj(i),b.obj(j)));count+=1
   if dist<=tol+1e-7:flags.append([self.names[i],b.names[j],dist])
   if dist<best:best=dist;nm=[self.names[i],b.names[j]]
  return dict(pairs=d.size if not own else (size*(size-1))//2,narrow=count,nearest_mm=best,nearest_pair=nm,flags=flags)
def select(d,units):return {n:q for n,q in d.items()if q['unit'] in units}
def site(tag='Pollen',arm=None):
 q=rig.scene(updateframe.updated(rig.base()),tag,arm=arm)
 # Use original interior with the forward battery transform listed in CURRENT. Log the unmounted case and obsolete harness separately.
 gone={n:v for n,v in q.items()if n.startswith(('K/Pack','K/Strap','K/Shoe','K/Cable'))}
 original=q.pop('Y/YawBase')
 for n in gone:q.pop(n)
 q['K/Pack_Forward']=rig.placed(gone['K/Pack'],np.array(loadjson(HERE/'reference/pack.json')['transform']))
 return q,gone,original
def render():
 m=make();j=packed(m)
 print('tessellation omissions',miss,flush=True)
 picture(j,'I01-support.png','I01    /    Rear idler and slotted paddle','P4 at its lower stop     •     Four 64 mm threaded beams     •     Drop-out blocks on a 168 mm REX shaft',eye=(1.26,-.85,-.84))
 picture({n:q for n,q in j.items()if 'StationaryYaw'not in n},'I01-detail.png','I01    /    Bearing and collar layout','Rear idler only     •     Service from below     •     Belts shown as envelopes, front drive omitted',eye=(-1.85,-.93,.95),focus=(10,0,56),span=230.)
 v,g,y=site();st=Set(v);r={};print('body count',len(v),len(g),flush=True)
 for k,U in [('upper',['fixed']),('idler',['drop','remove']),('belts',['belt']),('fork',['fork'])]:
  z={n:h for n,h in select(j,U).items() if n!='J/StationaryYawBase'}
  a=Set(z)
  r[k]=a.cross(st,5.)
  print(k,r[k]['nearest_mm'],r[k]['nearest_pair'],'hits',[(n,h)for n,h,u in r[k]['flags']if u<1e-5],flush=True)
 report(HERE/'evidence/initial01.json',dict(actual_groups=r,meshing=miss,forward_bounds=rig.bound(v['K/Pack_Forward']),removed=sorted(g),original_compare=Set(j).cross(Set(g),1.0)))
if __name__=='__main__':render()
