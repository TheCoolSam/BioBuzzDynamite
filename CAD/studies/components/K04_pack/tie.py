"""Exact interference check for rear lower guard brace screw vs rear beam."""
from pathlib import Path
from build123d import import_step
import numpy as np, os,json,sys
import drive14 as d
from functools import lru_cache
K=Path(os.environ.get('K_REPLAY','/tmp/rgn_k03/verified'))
base=json.load(open(K/'K03'/'baseline.json'))['placements']
@lru_cache(None)
def stock(sku):return import_step(K/'assets'/(sku+'.step'))
@lru_cache(None)
def item(k):
 x,s,m=base[k];m=np.array(m);u,S,vt=np.linalg.svd(m[:3,:3]);m[:3,:3]=u@vt
 return d.move(stock(x),m)
def run():
 out={};rail=item('Across0')
 for side,sy in [('L',1),('R',-1)]:
  key='Tie'+side+'1_I';body=item(key)
  hit=d.common(body,rail)
  bounds=d.bo(body,True)
  print(key,base[key][0],bounds,'mm3',hit,flush=True)
  out[key]=dict(collision=hit,original=base[key],bounds=bounds.tolist())
 for x,z in [(-140,20),(-140,36),(-124,20),(-124,36)]:
  probe=d.cyl(1.50,19,(x,133,z),(0,-1,0))
  intersect=d.common(probe,rail)
  print('hole',x,z,intersect,flush=True)
  out['hole_%s_%s'%(x,z)]=intersect
 Path('tie.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':run()
