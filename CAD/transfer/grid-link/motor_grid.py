"""A real-body placement search, independent of nominal cylinder passes. All results HOLD."""
from rig import *
from updateframe import updated
from diagonal_feed import atlas,ob,cyl,box as fbox
from functools import lru_cache
from pathlib import Path
import itertools
U=Path(__file__).parent
W=updated(base()); cache={}
for size in ('Pollen','Nectar'):
 d={n:g for n,g in scene(W,size,pitch=-20).items()if n[0] in 'KYP'}
 cache[size]=atlas(d,[-187,-132,6],[211,132,174])
A=Path('/opt/ragnar-workbench/staging/ragnar_opt_paddle/paddle.py')
import os
os.environ['PADDLE_FORWARD']='1'
scope={'__file__':str(A)};exec(A.read_text().split('comp=b.Compound')[0],scope)
def convert(g):
 vv,ff,_=mesh(g,.26,.44)
 m=fcl.BVHModel();m.beginModel(len(ff),len(vv));m.addSubModel(vv.astype(float),ff);m.endModel()
 return m,bb(vv)
M={k:convert(restore(id_)) for k,id_ in [('body','K_000'),('shaft','K_001'),('stock motor block','K_002')]}
paddle=[(k,fcl.CollisionObject(h),B)for k,s in scope['m'].items()if k!='low_motor_reserve' for h,B in (convert(s),)]
@lru_cache(maxsize=180)
def pt(key,mode):
 return ob(key,next(g for n,bb,g in cache[mode]if n==key))
dummy_path=[(f'protected ball route {z}',*cyl([130.,0.,z],[1.,0.,0.],47.5,188.)) for z in (50.,77.)]
# Keep conservative fore-aft ball corridor protected before chute is designed.
def evaluate(p,n):
 o,A=p;c=0;mins=(7.,None)
 if A[0,2]<8.:return (-1.,'below Z8'),c
 for oid,O,B in (*paddle,*dummy_path):
  if sep(A,B)>=mins[0]:continue
  d=gap(o,O);c+=1
  if d<2:return (d,oid),c
  mins=min(mins,(d,oid))
 for key,row in cache.items():
  for label,B,_ in row:
   if sep(A,B)>=mins[0]:continue
   d=gap(o,pt(label,key));c+=1
   if d<2:return (d,key+':'+label),c
   mins=min(mins,(d,key+':'+label))
 return mins,c
out=[];reject={};trials=0
for side,y,direc,links,degree in itertools.product((-1,1),(37.,47.,57.,67.),(-1,1),(26,32,38,44,50,56),(0,10,20,30,40,45,50,55,60,65,70,85,100,120,135,150,165,180)):
 C=4*(links-10);t=np.deg2rad(degree); x=-39.5+C*np.cos(t);z=37.+C*np.sin(t)
 if not (-132.<x<162. and 35.<z<141.):continue
 face=side*y+direc*13.;T_=T(x,face,z)@X(180 if direc==1 else 0)
 trials+=1
 counts=0;record=[]
 for n,(o,B) in M.items():
  b_=bb(points(np.array(list(itertools.product(*B.T))),T_))
  p=fcl.CollisionObject(o,Ftr(T_)),b_
  q,c=evaluate(p,n);counts+=c
  if q[0]<2: reject[str(q[1])]=reject.get(str(q[1]),0)+1;break
  record.append([n,q])
 else:
  out.append(dict(x=x,z=z,side=side,chain_y=side*y,body_to=direc,links=links,angle=degree,comparison_count=counts,nearest=record))
ref=sorted(out,key=lambda c:(c['links'], -min(x[1][0]for x in c['nearest'])))
(U/'motor_grid.json').write_text(json.dumps(dict(trials=trials,pass_count=len(ref),shortlist=ref[:35],rejections=reject),indent=1))
print(trials,len(ref),ref[:3],sorted(reject.items(),key=lambda a:-a[1])[:10],flush=True)
