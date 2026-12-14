"""Check the temporary P10 intake roller motion against actual fixture bounds (HOLD).
Zero bounds are interference candidates only. The unaffected robot fixtures remain in the model.
"""
from rig import *
from updateframe import updated
from diagonal_feed import atlas
from pathlib import Path
import math,itertools
D=Path(__file__).parent
def mins_for(A,B):
 return np.linalg.norm(np.maximum(0,np.maximum(A[0]-B[:,1],B[:,0]-A[1])),axis=1)
def arm(x,z,A,L,y):
 # Representative stock arm thickness and breadth envelope, not a machined plate.
 return np.array([[min(x,A[0])-4,y-4,min(z,A[1])-4],[max(x,A[0])+4,y+4,max(z,A[1])+4]])
def screen(x,z,A,L):
 wheel=[(f'48mm Gecko {i}',np.array([[x-24,i-8,z-24],[x+24,i+8,z+24]]))for i in (-12,12)]
 shaft=('8mm REX shaft',np.array([[x-4.66,-44,z-4.66],[x+4.66,44,z+4.66]]))
 arms=[(f'8mm support arm {i}',arm(x,z,A,L,i))for i in (-33,33)]
 bearing=('pivot shaft reserve',np.array([[A[0]-4.66,-44,A[1]-4.66],[A[0]+4.66,44,A[1]+4.66]]))
 return [*wheel,shaft,*arms,bearing]
def main():
 v=updated(base());world={}
 for mode,pitch,yaw in itertools.product(('Pollen','Nectar'),(-20,0,20),(-145,-75,0,75,145)):
  data=atlas(scene(v,mode,pitch=pitch,yaw=yaw),[-36,-52,92],[134,52,232])
  world[(mode,pitch,yaw)]=([n for n,_,_ in data],np.stack([B for _,B,_ in data]))
 d=json.loads((D/'floating.json').read_text())
 result=[]
 for rec in d['witnesses'][:8]:
  A=rec['anchor'];L=rec['span'];links={}
  for ext_mode,ang in [('normal feed',None),('65 degree escape',65),('85 degree escape',85)]:
   rows=[]
   for (mode,p,yaw),(N,B) in world.items():
    if ang is None:
     typ=rec['samples'][mode][::5]
     source=[(q[2],q[3],q[4])for q in typ]
    else:
     m=math.radians(ang);source=[(A[0]-L*math.cos(m),A[1]+L*math.sin(m),ang)]
    for x,z,t in source:
     for part,U in screen(x,z,A,L):
      ds=mins_for(U,B)
      for i in np.flatnonzero(ds<2.):rows.append([float(ds[i]),part,N[i],mode,p,yaw,t])
   links[ext_mode]={'near_pairs_count':len(rows),'distinct_named_pairs':[list(q)for q in sorted({(r[1],r[2])for r in rows})],'examples':rows[:18]}
  result.append(dict(anchor=A,span=L,states=links))
 report(D/'clearance.json',dict(states_per_posture=len(world),results=result,meaning='conservative AABB candidate flags only; no FCL/OCC narrowphase claim'))
 for q in result:print(q['anchor'],q['span'],[(k,v['near_pairs_count'])for k,v in q['states'].items()],flush=True)
if __name__=='__main__':main()
