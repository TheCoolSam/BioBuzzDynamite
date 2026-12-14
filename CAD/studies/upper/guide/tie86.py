"""One-piece two-position physical guide shuttle, with no actuator/retainer or chassis landing. HOLD."""
import sys,json,numpy as np
from pathlib import Path
U=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from u31 import vec,O
from u31_parts import xzp
from cadbank import box as bounds
import build123d as b
R=json.loads((U/'brace82.json').read_text())[0]
P,N=R['shapeP'],R['shapeN'];L=R['travel'];P0=R['angles'];xb=R['x'];zb=R['z']
def arc_strip(angA,angB,r0,r1,y,w):
 a=np.arange(angA,angB+.001,.25)
 c=vec(a);p=np.vstack((O+r0*c,(O+r1*c)[::-1]))
 return xzp(p,y,w)
def beam(p,t,sx,sy):
 p=np.array(p);t=np.array(t);a=t-p;l=np.linalg.norm(a);a/=l
 x=np.cross([0.,1.,0.],a);x/=np.linalg.norm(x)
 return b.Plane(origin=tuple((p+t)/2),z_dir=tuple(a),x_dir=tuple(x)).location*b.Box(sx,sy,l+2.)
pieces=[]
for j,A,id in [(P,P0[0],'Pollen'),(N,P0[1],'Nectar')]:
 y=j['guideY']-(0 if id=='Pollen'else L)
 rad=j['radius'];a=j['start']
 off=9.5 if id=='Pollen' else 13.5
 guide=arc_strip(a,25,rad,rad+3.,y,off+1.)
 # Added outer/back land overlaps first strip, preserving ball-facing radius and entry edge.
 cleat=arc_strip(A-2.75,A+2.75,rad+2.2,rad+11.,y+off-.5,4.)
 x,z=O+(rad+9.5)*vec(A)
 join=beam([x,y+off+1.,z],[xb,y+off+1.,zb],6.,3.43)
 S=guide+cleat+join
 assert S.is_valid and len(S.solids())==1,(id,len(S.solids()))
 pieces.append(S)
y0=N['guideY']-L+14.5;y1=P['guideY']+10.5
B=b.Pos(xb,(y0+y1)/2.,zb)*b.Box(6.,y1-y0+7.,7.)
G=B+pieces[0]+pieces[1]
assert G.is_valid and len(G.solids())==1
out={}
for name,m in [('Pollen',0),('Nectar',L)]:
 E=b.Pos(0.,m,0.)*G
 ff=U/f'R86-{name}-shuttle-not-loaded.brep'
 b.export_brep(E,str(ff))
 J=b.import_brep(str(ff))
 zz=float(abs(bounds(E)-bounds(J)).max())
 assert abs(J.volume-E.volume)<.00001
 out[name]=dict(bounds=bounds(J).tolist(),count=len(J.solids()),vol=J.volume,roundtrip=zz)
print(out,flush=True)
(U/'tie86.json').write_text(json.dumps(out,indent=2))
