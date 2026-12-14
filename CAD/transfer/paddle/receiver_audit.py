from rig import *
from updateframe import updated
from pathlib import Path
import build123d as b
D=Path(__file__).parent
def mk(g):
  xyz,fs,_=mesh(g,.14,.33); h=fcl.BVHModel();h.beginModel(len(fs),len(xyz));h.addSubModel(xyz.astype(float),fs);h.endModel();return fcl.CollisionObject(h),bb(xyz)
gg=b.import_brep(str(D/'Conditional-yaw-receiver-HOLD.brep'))
ll=[mk(g)for g in b.import_brep(str(D/'Paddle-centered-HOLD.brep')).solids()]
V=updated(base());res={}
for s in RADII:
  rows=[]
  for yaw in (-145,-90,-45,0,45,90,145):
   R=gg.rotate(b.Axis.Z,yaw)
   q=[mk(g)for g in R.solids()]
   for p in (-20,0,20):
    names=[];count=0
    for name,k in scene(V,s,pitch=p,yaw=yaw).items():
     B=bound(k)
     near=[p for p,P in q if sep(P,B)<2]
     if near:
       g=obj(k)
       for a in near:
        count+=1
        if gap(g,a)<0:names.append(name)
    local=[(i,j)for i,(g,B) in enumerate(q)for j,(a,K)in enumerate(ll)if sep(B,K)<.1 and gap(g,a)<0]
    rows.append(dict(pitch=p,yaw=yaw,comparisons=count,collision_names=sorted(set(names)),paddle_local_collisions=local))
  res[s]=rows
(D/'receiver_audit.json').write_text(json.dumps(res,indent=2))
for s,row in res.items():print(s,sorted({n for e in row for n in e['collision_names']}), 'pose with local collision',[(e['yaw'],e['pitch']) for e in row if e['paddle_local_collisions']])
