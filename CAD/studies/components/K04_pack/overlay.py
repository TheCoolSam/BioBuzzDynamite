"""Small, exact placement patch. Apply to a memory copy of the frozen K03 exchange, not the saved files."""
from pathlib import Path
import json, numpy as np
P=Path(__file__).resolve().parent
def make():
 from variant import new_body
 from render import Bridge,Render,COLORS
 from prep import pos
 m=new_body()
 v=json.loads((P/'K04A.json').read_text())
 assert {k:[i.key,i.style,i.M.round(8).tolist()]for k,i in m.parts.items()}==v['placements']
 r=Render(Bridge(m));patch={};numbers={};raw={}
 for n in v['changed']:
  it=m.parts[n]
  if it.key not in numbers:
   key='K04_%d'%len(numbers);numbers[it.key]=key
   p,f=r.mesh(it.part,n)
   raw['v'+key]=p;raw['f'+key]=f
  key=numbers[it.key];M=it.M[:3]
  pts=raw['v'+key]@M[:,:3].T+M[:,3]
  patch[n]=dict(id=key,sku=it.key,tint=it.style,hex=COLORS[it.style],M=M.tolist(),bounds=[pts.min(0).tolist(),pts.max(0).tolist()])
 out={'removed':v['removed'],'changed':patch,'src':json.loads((P/'sweep.json').read_text())['dep']['K']}
 Path('patch.json').write_text(json.dumps(out,indent=1))
 np.savez_compressed('patch.npz',**raw)
 print('patched',len(patch),'records against',len(raw)//2,'distinct shapes',flush=True)
def combine(e):
 alt=json.loads((P/'patch.json').read_text())
 assert e.fingerprint()['K']==alt['src']
 for k in alt['removed']:e.db['K'].pop(k)
 e.db['K'].update(alt['changed'])
 assert len(e.db['K'])==293
 data=dict(np.load(P/'patch.npz',allow_pickle=False));official=e.lib['K']
 class Shelf:
  def __getitem__(self,k):return data[k] if k in data else official[k]
 e.lib['K']=Shelf();e.item.cache_clear()
if __name__=='__main__':make()
