"""Find one actual guide profile shared by both sizes, with a rigid translation only."""
from pathlib import Path
import numpy as np,itertools,json,sys
U=Path(__file__).parent
p70=(U/'path70.py').read_text().split('ALL={}')[0]
exec(p70)
OUTLET={}
R={}
for n,(r,ze,xe,sq,T) in modes.items():
 R[n]=path(n,r,ze,xe,sq,T)
 C=R[n][-3]
 Out=[]
 for pitch in np.linspace(-20,20,9):
  th=np.arange(1.,43.01,.5)+pitch
  offset=20.7*vec(22+pitch) if n=='Nectar' else 0
  rail=O+offset+115*vec(th)
  Out.append(r-(.442 if n=='Pollen'else .713)-clear(C,rail,6.))
 OUTLET[n]=np.array(Out)
def screen(n,r,xe,vecs,zv,xv,Q,an,CX,f,c,y):
 g0,back=vecs
 L=r-(.442 if n=='Pollen'else .713)-clear(CX,g0,y+1.)
 H=r-clear(CX,g0,max(0,y-1.))
 if np.any(np.maximum(np.maximum(L,c)[None,:],OUTLET[n])<1.5) or float(np.max(H))>6.:return
 Ix=np.flatnonzero(np.minimum(L,c)>=1.5)
 if len(Ix)<5:return
 d=r-clear(Q,back,max(0,y-1.)).reshape(len(zv),len(xv))
 prm=f&(d<=5.)
 A=reach(zv,xv,prm,xe)
 if A is None:return
 ir=np.array([np.argmin(abs(xv-v[0]))for v in A]);worst=max(d[i,k]for i,k in enumerate(ir))
 return dict(max_loaded_intrusion=worst,overlap_deg=float(an[Ix[-1]]-an[Ix[0]]),max_arc_int=float(np.max(H)),centerPath_Full=A)
out=[]
for y,r0,st,tail,taper in itertools.product((14.,18.,20.,24.,26.),np.arange(99.,111.1,2.),(-21.,-18.,-15.),(1.5,),(-2.,0.,2.)):
 th=np.arange(st,25.01,.75);s=vec(th)
 aa=O+(r0+(th-0.)*taper/25.)[:,None]*s
 bb=np.vstack((aa,aa+tail*s,aa+2*tail*s))
 rn,ze,xe,sq,T=modes['Pollen']
 pm=screen('Pollen',rn,xe,(aa,bb),*R['Pollen'],y)
 if not pm:continue
 for dx,dz,dy,trim in itertools.product((-25.,-22.,-19.,-16.),(-6.,-3.,0.,3.,6.),(0.,2.,4.),(-9.,-6.,-3.,0.,3.,6.,9.)):
  u=np.array([dx,dz]);rn,ze,xe,sq,T=modes['Nectar']
  T=np.radians(trim);rx=np.array([[np.cos(T),-np.sin(T)],[np.sin(T),np.cos(T)]])
  nm=screen('Nectar',rn,xe,((aa-O)@rx.T+O+u,(bb-O)@rx.T+O+u),*R['Nectar'],y+dy)
  if not nm:continue
  K=dict(guide_y=y,profile_R=r0,start=st,end=25.,radial_back_thickness=tail*2,taper=taper,Nectar_trim_deg=trim,
         Nectar_relative_world_XYZ=[dx,dy,dz],P=pm,N=nm)
  out.append(K)
out.sort(key=lambda v:(v['Nectar_relative_world_XYZ'][1]!=0.,abs(v['Nectar_relative_world_XYZ'][2]),max(v['P']['max_loaded_intrusion'],v['N']['max_loaded_intrusion']),-min(v['P']['overlap_deg'],v['N']['overlap_deg'])))
print('common profiles',len(out),flush=True)
for r in out[:5]:print({k:v for k,v in r.items()if k not in 'PN'},[(z,r[z]['max_loaded_intrusion'],r[z]['overlap_deg'])for z in 'PN'],flush=True)
(U/'one77.json').write_text(json.dumps(out[:80],indent=2))
