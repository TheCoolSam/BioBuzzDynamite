"""Cross-module only. Static stow, no correctness claim for relative motion or threaded fits."""
from fast06 import *
from functools import lru_cache
def run():
 out={}
 scenes={}
 for model in ('k03','y06','h09','p12'):
  pa=Path('/tmp/rgn_'+model)
  x=json.loads((pa/'parts.json').read_text());ff=np.load(pa/'display.npz')
  scenes[model]=(x,ff)
 @lru_cache(maxsize=6)
 def ob(model,n):
  a,z=scenes[model];p=a[n];v=z['v'+p['id']].astype('float64');f=z['f'+p['id']].astype('int32')
  return solid({'obj':(v,f,np.array(p.get('Stowed',p.get('M'))))})
 def pts(A,B):
  Q=scenes[A][0];U=scenes[B][0]
  b0=np.array([d.get('Stowed_bounds',d.get('bounds')) for d in Q.values()])
  b1=np.array([d.get('Stowed_bounds',d.get('bounds')) for d in U.values()])
  distances=np.maximum(0,np.maximum(b0[:,None,0]-b1[None,:,1],b1[None,:,0]-b0[:,None,1]));d=np.linalg.norm(distances,axis=2)
  hit=list(zip(*np.where(d<.2)))
  i,j=np.unravel_index(d.argmin(),d.shape)
  witness=[list(Q)[i],list(U)[j]]
  print(A,B,len(hit),round(float(d.min()),5),witness,flush=True)
  out[A+'|'+B]=dict(broad_count_lt0p2=len(hit),closest_bbox_mm=round(float(d.min()),5),bbox_witness=witness,near=[])
  for i,j in hit:
   a,b=list(Q)[i],list(U)[j]
   if A=='h09'and B=='y06' and (a.startswith('Foot')and b in ('Deck',)):continue
   x=fcl.distance(ob(A,a),ob(B,b),fcl.DistanceRequest(),fcl.DistanceResult())
   print(a,b,round(x,5),flush=True);out[A+'|'+B]['near'].append([a,b,round(x,5)])
 for A,B in [('p12','h09'),('p12','y06'),('p12','k03'),('h09','k03'),('h09','y06')]:
  pts(A,B)
 Path('exterior06.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':run()
