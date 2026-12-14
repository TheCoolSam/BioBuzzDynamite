"""Delay fixed guide engagement until ball clears the entry lip. Require continued powered pair support.
Comparative geometry only, no force, mount, spin or fallback substitution."""
import numpy as np,itertools,json,sys
from pathlib import Path
U=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_u45')
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from pair_util57 import *
from u31 import vec,angle,O
U=Path(__file__).parent
R=[]
for n,(r,ze,xe,sq,T) in {'Pollen':(35.56,212.5,16.,1.4853389,118.),'Nectar':(45.974,207.5,7.,1.6200613,114.)}.items():
 a0=float(angle(np.array([xe,ze])-O));zz=np.arange(147.,ze+.01,.25);xx=np.interp(zz,[147.,170.,188.,201.,ze],[0,0,0,4,xe]);F=np.column_stack((xx,np.zeros(len(xx)),zz))
 tq=np.arange(a0,26.001,.25)
 C=O+(48+r-sq)*vec(tq)
 P=np.column_stack((C[:,0],np.zeros(len(C)),C[:,1]))
 S=alter(7.,200.,r,T,45.,24.,8.)
 c=cP(r,S,P,24.)
 mask=np.flatnonzero(c>=1.5)
 R.append((n,r,a0,F,P,tq,c,mask))
 print(n,'supported after capture until deg',float(tq[mask[-1]])if len(mask)else None,'coverage angle start',a0,flush=True)
def prox(Q,C,ay):
 return np.hypot(np.linalg.norm(Q[:,None]-C[None],axis=2).min(axis=1),ay)
all={}
for Y,R0,D0,a_start,a_end,ramp in itertools.product((1.,6.,11.,16.,21.,26.,29.),np.arange(101.,119.01,1.5),(18.,20.,22.,24.),(-30.,-26.,-22.,-18.,-14.,-10.),(25.,28.),(0.,4.)):
 flags=[];failQ=[]
 for n,r,a0,F,P,t,c,im in R:
  if not len(im):break
  y=Y+(5. if n=='Nectar' and Y>=20. else 0.)
  th=np.arange(a_start,a_end+.01,1.)
  yshift=D0*vec(.5)if n=='Nectar'else 0.
  sym=np.clip((a_start+5-th)/5.,0,1)
  cv=O+yshift+(R0+ramp*sym)[:,None]*vec(th)
  # Include six mm backing edge in feed clearance, not just tangent curve.
  ext=np.vstack((cv,cv+3*vec(th),cv+6*vec(th)))
  sweep=prox(F[::2][:,[0,2]],ext,max(0,y-1.))
  before=F[::2,2]<F[-1,2]-1.
  peak=max(float(np.max(r-sweep[before])),0.)
  rail=r-(.442 if n=='Pollen'else .713)-prox(P[:,[0,2]],cv,y+1.)
  contact=np.maximum(rail,c)
  if np.any(contact<1.5):
   gg=np.flatnonzero((c<1.5)&(rail>=1.5))
   firstbad=np.flatnonzero(contact<1.5)
  else:
   gg=np.where(rail>=1.5)[0];firstbad=np.array([],int)
  inter=np.where((c>=1.5)&(rail>=1.5))[0]
  flags.append(dict(size=n,penetration=peak,to_guide_overlap_deg=float(t[inter[-1]]-t[inter[0]])if len(inter)>1 else 0.,gap_count=len(firstbad),rail_overtravel=float(np.max(r-prox(P[:,[0,2]],cv,max(0,y-1.))))))
 if len(flags)!=2:continue
 score=max(max(0,a['penetration']-5.)+float(a['gap_count'])/4+max(0.,1.-a['to_guide_overlap_deg'])+max(0.,a['rail_overtravel']-6.)for a in flags)
 all[str((Y,R0,D0,a_start,a_end,ramp))]=dict(score=score,metrics=flags)
ranked=sorted(all.items(),key=lambda v:v[1]['score'])
print('best',ranked[:8],flush=True)
(U/'trim69.json').write_text(json.dumps(ranked[:80],indent=2))
