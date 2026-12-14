"""Use the same CAD datum and projection as the integrated Astra scene, with a private derivative display cache."""
from land94 import *
import rig,studio,hashlib
from scipy.spatial import ConvexHull
from PIL import Image,ImageDraw
import fcl
localdir=D/'derivatives';localdir.mkdir(exist_ok=True)
data={};polys={}
_real=rig.verts
def packed(data0,rev='94'):
 out={}
 for n,q in data0.items():
  std=q['sku'].split('-')[0].isdigit()
  k=('vendor_'+q['sku'])if std else rev+'_'+n
  p=localdir/(k+'.npz')
  if k not in data:
   if p.exists():
    with np.load(p)as z:v=z['v'];f=z['f']
   else:
    v,f,miss=mesh(q['master'],.07,.24)
    if miss:print('missing tessellated faces',n,miss,flush=True)
    np.savez_compressed(p,v=v.astype('float32'),f=f)
   data[k]=(v,f)
  out[n]=dict(key=k,T=q['A'],sku=q['sku'],unit=q['unit'],col=q['col'])
 return out
def verts0(k):
 return data[k]if k in data else _real(k)
rig.verts=studio.verts=verts0
def moved(s,h):
 return {n:{**q,'T':(T(0,h,0)@q['T'] if q['unit']=='slide' else q['T'])}for n,q in s.items()}
def view(R,title,subtitle,file,eye=(-.82,-.55,.64),sel=None,crop=None,dim=(1600,1080)):
 s=R if sel is None else {n:q for n,q in R.items()if sel(n,q)}
 i=studio.image(s,eye=eye,size=dim,pad=36,aa=2,**(crop or {}))
 studio.sheet(i,title,subtitle,footer='9225   /   RAGNAR V2    •    INLET').save(D/file)
def study(R):
 a={n:q for n,q in R.items()if q['unit']=='slide'}
 b0={n:q for n,q in R.items()if n not in a}
 internal=list(rig.pairs(a,a,.35,same=True))+list(rig.pairs(b0,b0,.35,same=True))
 print('Internal contact set',internal,flush=True)
 gaps={};mind=[10.,'','',0.]
 for t in np.arange(0.,28.01,.5):
  s=moved(a,t)
  for n,k,d in rig.pairs(s,b0,4.):
   r=n+'/'+k
   if r not in gaps or gaps[r][0]>d:gaps[r]=[d,t]
 print('minima',gaps,flush=True)
 for k,z in tools(0.):
  probe=packed({k:dict(s=z,master=z,A=mat(),sku=k,unit='slide',col='#ff7722')})
  cand=list(rig.pairs(probe,R,5))
  print(k,cand,flush=True)
 report(D/'scan94.json',dict(fitted=internal,travel=gaps))
if __name__=='__main__':
 a=records();s=packed(a)
 print('ready',len(s),flush=True)
 view(s,'R94b  /  Rail landing study','Pollen     •     OEM 80 mm square beam and twin upright gussets      /      Service check in progress','R94b-dark.png',eye=(-.84,-.43,.61),dim=(1320,940))
 study(s)

