from assembly98 import Joined
from rig import *
from diagonal_feed import cyl
from pathlib import Path
D=Path(__file__).parent
A=Joined()
bounds={}
for mode in ('Pollen','Nectar'):
 for pitch in (-20.,0.,20.):
  g=A.group(mode,pitch)
  # Intentional removal only of two transfer groups, slider and the matching old outlet.
  # Shooter structure and raised hood remain installed; old outlet requires a replacement, not a clear claim.
  g={n:q for k in ('hood','tower','frame') for n,q in g[k].items() if n not in ('H/Outlet_-1','H/Outlet_1') }
  Q=[]
  for n,o in g.items():
   bb_=bound(o)
   if not ((bb_[1]<[-45,-100,170])|(bb_[0]>[95,100,275])).any(): Q.append((n,bb_,o))
  bounds[mode,pitch]=Q
def hardware(x,z,deg,rr,th=33.,diam=48):
 tt=np.deg2rad(deg);axis=np.array([-np.sin(tt),0.,np.cos(tt)])
 rad=diam/2
 ans=[]
 for s in (-1,1):
  c=np.array([x,s*(th+rad),z])
  for name,C,w,r in [('roller',c,16.,rad),('stub',c+14.*axis,18.,4.65),('bearing',c+23.*axis,5.,7.5)]:
   ans.append((name,cyl(C,axis,r,w)))
 return ans
def score(x,z,deg,delta,diam):
 w=(6.,None,None); count=0
 for mode in ('Pollen','Nectar'):
  hg=hardware(x,z,deg,0,33.+(delta if mode=='Nectar' else 0),diam)
  for p in (-20.,0.,20.):
   for k,(m,B) in hg:
    for n,F,g in bounds[mode,p]:
     if sep(B,F)>=w[0]:continue
     count+=1
     w=min(w,(gap(m,obj(g)),n,k),key=lambda a:a[0])
     if w[0]<0:return (*w,count)
 return (*w,count)
R=[]
for d in (32,48):
 for x in (0.,5.,10.,15.,20.):
  for z in (205.,211.,217.,223.,229.):
   for angles in (40.,55.,70.):
    for delta in (0.,6.):
     q=score(x,z,angles,delta,d)
     R.append([d,x,z,angles,delta,*q])
     if q[0]>1.2:print('Q',R[-1],flush=True)
text=json.dumps(R,indent=1);(D/'search.json').write_text(text)
