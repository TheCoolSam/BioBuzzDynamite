"""Static OEM shape comparison. No claim about actual preload; retain optional .5 shim tuning kit."""
from pathlib import Path
import hashlib,json,numpy as np
from build123d import import_step
import drive14 as d
import os
B=Path(os.environ.get('K_REPLAY','/tmp/rgn_k03/verified'))
here=Path(__file__).resolve().parent
fn='2807-0811-1000';old='2807-0811-0500'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
p1=here/(fn+'.step');p0=B/'assets'/(old+'.step')
raw=json.loads(p1.with_suffix('.json').read_text());source=json.loads((B/'K03'/'inputs.json').read_text())[old]
assert sha(p1)==raw['files'][p1.name]['sha256'] and sha(p0)==source[3]
a,b=import_step(p0),import_step(p1)
print(d.bo(a,True),d.bo(b,True),a.volume,b.volume,flush=True)
dp=json.load(open(B/'K03'/'baseline.json'))['placements']
out={'sha0':sha(p0),'sha1':sha(p1),'corners':{},'source1':raw['url'],'source0':source[0]}
for side in ['FL','FR','RL','RR']:
 k=side+'_clipshim'
 assert dp[k+'0'][0]==old and dp[k+'1'][0]==old
 M0=np.array(dp[k+'0'][2]);M1=np.array(dp[k+'1'][2])
 for M in (M0,M1):
  u,s,vt=np.linalg.svd(M[:3,:3]);assert max(abs(s-1))<1e-7;M[:3,:3]=u@vt
 v0=d.move(a,M0);v1=d.move(a,M1);v2=d.move(b,M0)
 lo=np.minimum(d.bo(v0,True)[0],d.bo(v1,True)[0]);hi=np.maximum(d.bo(v0,True)[1],d.bo(v1,True)[1])
 target=(hi+lo)/2-d.bo(v2,True).mean(0)
 m=M0.copy();m[:3,3]+=target
 repl=d.move(b,m)
 assert repl.is_valid and v0.is_valid and v1.is_valid
 both=v0.fuse(v1)
 same=d.common(both,repl)
 extra=repl.volume-same;missing=both.volume-same;bounds_error=np.max(np.abs(d.bo(repl,True)-[lo,hi]))
 print(side,'translation',target,'bounds',bounds_error,'extra',extra,'missing',missing,flush=True)
 out['corners'][side]=dict(translation=target.tolist(),newM=m.tolist(),old_keys=[k+'0',k+'1'],bounds=np.array([lo,hi]).tolist(),old_vol=both.volume,new_vol=repl.volume,overlap=same,extra=extra,missing=missing,max_bound_error=bounds_error)
Path('shim.json').write_text(json.dumps(out,indent=1))
