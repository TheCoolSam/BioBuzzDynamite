"""One shared flat 34mm-pitch module and an all-yaw lower elevator terminal witness.
Finish hold: drive connections, actual brackets, size setting, and hardware endurance.
"""
from route29 import *
from updateframe import updated
from scipy.spatial import cKDTree
def nose(r):
 h={}
 for s in (-1,1):
  sn=8.05;y=s*(r-6.5+sn);L=149.-sn;zl=123.
  dims={
  'nose':cyl([0,y,L],[1,0,0],sn,12.),
  'low pulley':cyl([0,y,zl],[1,0,0],sn,12.),
  'front span':box([0,s*(r-6.5+1.1),(L+zl)/2],[9,2.2,L-zl]),
  'back span':box([0,s*(r-6.5+2*sn-1.1),(L+zl)/2.],[9,2.2,L-zl]),
  'upper shaft':cyl([0,y,L],[1,0,0],3.2,23.),
  'support':box([12,y,L-3],[4,16,16])}
  h.update({str(s)+ ' '+k: g for k,g in dims.items()})
 return h
def path(r):
 t=np.arange(255.,0.,-.24)
 z=np.array([xyz(r,u)[0]if u<30. else r+7. for u in t])
 elez=np.arange(r+37.,155.001,.24)
 return np.vstack((np.column_stack([t,np.zeros(len(t)),z]),np.column_stack([np.zeros(len(elez)),np.zeros(len(elez)),elez])))
def record(r,pt,i,z,q,phi=68.,theta=0.,hole=.45,finish=None):
 p=np.array([i,0.,z])
 X=make_station(p,theta,phi,r,q)
 if X is None:return None
 v,h=X
 a=cov(r,pt,v,hole)
 hgain=np.flatnonzero(a>=1.5)
 if not len(hgain)or hgain[-1]-hgain[0]+1!=len(hgain):return None
 if finish is not None and clash(h,finish):return None
 k=abs(pt-p).sum(axis=1).argmin()
 return [k,p,theta,phi,[int(hgain[0]),int(hgain[-1])],h]
def solve():
 out={};v=updated(base())
 for tag,r in RADII.items():
  path0=path(r);d0=scene(v,tag);hq=atlas({n:g for n,g in d0.items() if n.startswith(('K/','Y/','P/'))},[-48.,-100.,-3.],[290.,100.,198.])
  finished=nose(r);hole=.442 if tag=='Pollen'else .713
  straight=[record(r,path0,float(x),r+7.,hq,hole=hole)for x in (246,212,178,144,110,76,42)]
  if None in straight:raise RuntimeError([i for i,d in zip((246,212,178,144,110,76,42),straight)if d is None])
  windows=[]
  for i,s in enumerate(straight):
   windows.append(s[4])
   if i:
    assert windows[i][0]<=windows[i-1][1]
    assert not clash(s[-1],straight[i-1][-1])
  ext=[];total=0
  for i in range(straight[-1][0]+5,len(path0),8):
   pt=path0[i];xx,zz=pt[[0,2]]
   angle=90. if xx<.01 else max(0.,xyz(r,xx)[1])
   if xx>30:continue
   for phi in (18.,24.,30.,36.,42.,48.,54.,60.,66.,72.,78.,84.,90.):
    # All under-throat stationary wheels/axles must clear BOTH exact yaw base/gear
    # and the separate stationary short-belt return, not merely their own stand.
    got=record(r,path0,xx,zz,hq,phi=phi,theta=angle,hole=hole,finish=list(finished.values()))
    if got is None:continue
    ext.append(got)
  a0=straight[-1]
  valid=[]
  for z in ext:
   if z[4][1]<=a0[4][1] or clash(z[-1],a0[-1]):continue
   valid.append(z)
  # Place search origin after the last pinned center but preserve its overlap.
  endpoint=a0[4][1];m=[]
  # Use 1.5mm model residual on the actual 5M fixed lower strand; it starts at Z123.
  belt=r-.5+8.05-np.hypot(r-6.5+1.5+8.05,np.maximum(0.,path0[:,2]-(149.-8.05)))
  J=np.where((path0[:,0]<.01)&(path0[:,2]>=123.)&(belt>=1.5))[0]
  # Optimize for continuity and shortest feasible tail.
  P=[]
  for a in valid:
   if a[4][0]<=endpoint:P.append((a[4][1],[a]))
  seen=set()
  for c in range(1,5):
   new=[]
   win=[(j,s)for j,s in P if j>=J[0]]
   if win:
    end,route=max(win,key=lambda k:k[0]);m=route;break
   for j,route in P:
    for can in valid:
     k=can[0]
     if k<=route[-1][0] or can[4][0]>j or can[4][1]<=j:continue
     if any(clash(o[-1],can[-1])for o in route[-2:]):continue
     if (k,can[3],can[4][1])in seen:continue
     seen.add((k,can[3],can[4][1]))
     new.append((can[4][1],route+[can]))
   P=new
   if not P:break
  enc=lambda l:[[a[0],a[1].tolist(),a[2],a[3],a[4]]for a in l]
  hard=test_ball(path0[(path0[:,0]<208.)],r,hq)
  assert not hard
  chosen=enc(m)
  out[tag]=dict(straight=enc(straight),elbow_and_throat=chosen,terminal_belt_Z=path0[J[[0,-1]],2].tolist(),
   terminal_belt_support_fixture={n:score(g,hq)for n,g in finished.items()},viable_tail_stations=len(ext),
   belt_touches_last=path0[max(J[0],m[-1][4][0]):min(J[-1],m[-1][4][1])+1,2].tolist()if m else [],
   accepted_axle_path_constraint='shapes clear fixed belt return including small support at x12; no modeled drive belt teeth/no integrated transmission',
   mode_size_constraint='two independently pinned placements of elbow and throat while horizontal same X rail stage. Not automatic mixed cargo; force and actuation open.')
  print(tag,'straight',windows,'tail',chosen,'stock nose floor overlap',out[tag]['belt_touches_last'][::10],len(ext),flush=True)
 report(str(D/'direct33.json'),out)
if __name__=='__main__':solve()
