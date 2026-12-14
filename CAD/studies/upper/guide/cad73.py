"""Build and screen exact native inlet split pairs for each size; no claim of a common selector."""
import json,sys
from pathlib import Path
import numpy as np
U=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_u45')
from pair_util57 import *
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from u31 import vec,O
from u31_parts import xzp
import build123d as b
from cadbank import mesh,box as cb
U=Path(__file__).parent
def model(s):
 v,f,mis=mesh(s,.08,.31);h=fcl.BVHModel();h.beginModel(len(f),len(v));h.addSubModel(v.astype(float),f);h.endModel()
 return fcl.CollisionObject(h),bb(v),mis
def shape(s,rec):
 y,rr,entry=[rec[x]for x in ('guideY','radius','start')]
 th=np.arange(entry,25.00001,.25);dir=vec(th)
 body=np.vstack((O+rr*dir,(O+(rr+3)*dir)[::-1]))
 return xzp(body,s*y if s>0 else s*y-4.,4.)
def parts(r,T):
 Q0=alter(0.,169.,r,90.,0.,16.,7.2)
 Q1=alter(7.,200.,r,T,45.,24.,8.)
 out=[]
 for s,Q in Q0.items():
  A=Q['axis'];r0=Q['at']
  out.extend([('32T wheel',Q['wheel']),('32T bearing',cyl(r0+21.*A,A,7.5,5.)),('32T shaft',cyl(r0+13.*A,A,4.66,24.))])
 for s,G in Q1.items():
  out.extend((f'48T {s} {k}',g) for k,g in G.items()if k in ('wheel','axle','brg'))
 return out
def solve():
 out={}
 for tag,r in RADII.items():
  T=118. if tag=='Pollen'else 114.
  B=parts(r,T)
  env0=scene(v,tag);q=atlas({n:g for n,g in env0.items()if stock_parts(n)},[-60,-54,176],[51,54,314])
  res=[];seen=set();improved=[]
  for j in json.loads((U/'path70.json').read_text())[tag]:
   key=(j['guideY'],j['radius'],j['start'])
   if key in seen:continue
   seen.add(key)
   if j['guideY']<12:continue # guarantee >=2 to all U31 moving outlet rails from disjoint axial intervals.
   result=[]
   for sign in (-1,1):
    M=shape(sign,j)
    o,X,mi=model(M)
    for k,(u,P) in B:
     if sep(P,X)<4.:result.append((gap(o,u),k,sign))
    result.extend((gap(o,ob(n,g)),n,sign)for n,P,g in q if sep(X,P)<4.)
   w=min(result,default=(4.,'>=4',None));D=dict(j,clearance=w)
   if w[0]>=2.:
    improved.append(D)
   res.append(D)
  res.sort(key=lambda x:(-x['clearance'][0],x['max_loaded_intrusion']))
  print(tag,'pass',len(improved),'all',len(res),'best',[(x['guideY'],x['radius'],x['start'],x['clearance'])for x in res[:8]],flush=True)
  if improved:
   picked=improved[0]
   M=b.Compound(children=[shape(i,picked)for i in (-1,1)]);b.export_brep(M,str(U/f'R73-{tag}-separate-inlet-HOLD.brep'))
  else:picked=None
  out[tag]=dict(picked=picked,all=res)
 (U/'cad73.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':solve()
