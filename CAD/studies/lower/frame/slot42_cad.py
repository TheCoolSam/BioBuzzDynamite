import json,sys
from pathlib import Path
import numpy as np,build123d as b
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import box as bounds
D=Path(__file__).parent
R=json.loads((D/'d42_landing.json').read_text())['candidates'][0]
p,q=np.asarray(R['p']),np.asarray(R['q'])
d=q-p;L=np.linalg.norm(d);d/=L
A=np.array([1.,0.,0.])
def cyl(o,ax,r,l):
 return b.Plane(origin=tuple(o),z_dir=tuple(ax)).location*b.Cylinder(r,l)
def capsule(r,t):
 c=(q+p)/2
 k=np.cross(d,A)
 return (b.Plane(origin=tuple(c),x_dir=tuple(k),z_dir=tuple(A)).location*b.Box(2*r,L,t)) + cyl(p,A,r,t) + cyl(q,A,r,t)
def rib(p,q,sz,sy):
 m=(p+q)/2
 v=q-p;L=np.linalg.norm(v);v/=L
 k=np.cross(A,v);k/=np.linalg.norm(k)
 return b.Plane(origin=tuple(m),x_dir=tuple(k),z_dir=tuple(v)).location*b.Box(sy,sz,L+1.2)
P=np.asarray(R['geom'])
p0=np.array(R['bolts']).mean(0)
foot=b.Pos(p0[0],132.-3.43/2,p0[1])*b.Box(26.,3.43,11.)
# Thinner ribs in X so the demonstration shoulder moves freely along the slot.
S=foot+capsule(5.25,3.43)+rib(P[0],P[1],6.,5.)+rib(P[1],P[2],7.,5.)
S=(S & (b.Pos(0,0,60)*b.Box(600,264,150)))-capsule(2.2,24.)
for x,z in R['bolts']:S-=cyl([x,130.2,z],[0,1.,0],2.2,20.)
assert S.is_valid and len(S.solids())==1
S.label='D42 low profile positive slot bracket'
b.export_brep(S,str(D/'D42-L_rear-slot-bracket-HOLD.brep'))
P=q-p
rw=[]
for t in np.linspace(0.,1.,11):
 Q=p+t*P
 W=cyl(Q,A,2.0,10.)+cyl(Q+3.75*A,A,4.,2.)+cyl(Q-3.75*A,A,4.,2.)
 W.label=f'stroke {t:.2f} pin envelope'
 o=S&W
 err=0 if not hasattr(o,'volume') else o.volume
 rw.append([float(t),err])
 if t in (0.,1.):b.export_brep(b.Compound(children=[S,W]),str(D/f'D42-L_rear-slot-{t:.0f}-HOLD.brep'))
J=b.import_brep(str(D/'D42-L_rear-slot-bracket-HOLD.brep'))
err=float(abs(bounds(J)-bounds(S)).max())
result=dict(key=R['key'],bolt_axes=R['bolts'],solid_count=len(J.solids()),roundtrip_error_mm=err,body_mm=bounds(S).tolist(),vol_mm3=S.volume,shaped_shoulder_penetration_mm3=rw)
(D/'cad42.json').write_text(json.dumps(result,indent=2))
print(result)
