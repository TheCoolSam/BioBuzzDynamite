"""D41 native CAD: two packing candidates and reimport. Boss is closed bore with no axle-retention proof."""
import json,sys,math
from pathlib import Path
import numpy as np, build123d as b
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import box as bounds, mesh
D=Path(__file__).parent
size=(9.,10.)
A=json.loads((D/'support41b.json').read_text())
def cylinder(p,d,r,L):
 return b.Plane(origin=tuple(p),z_dir=tuple(d)).location*b.Cylinder(r,L)
def rib(p,q,qx,qy):
 p=np.asarray(p);q=np.asarray(q);m=(p+q)/2
 d=q-p;L=np.linalg.norm(d);d/=L
 return b.Plane(origin=tuple(m),z_dir=tuple(d)).location*b.Box(qx,qy,L+.6)
def combo(row,tag):
 s=row['side']; p=np.array(row['boss_center']);d=np.array(row['axis']);c=np.array(row['foot'])
 stile=row['style']=='vertical';fs=[11.,3.43,24.] if stile else [24.,3.43,11.]
 foot=b.Pos(c[0],s*(132.-3.43/2),c[2])*b.Box(*fs)
 ferrule=cylinder(p,d,row['boss_radius'],4.5)
 # End of beam lands inside the flange, not a suspended jump.
 q=np.array(row['route']);q[-1][1]=s*129.
 sweep=[rib(q[i],q[i+1],7.5,8.)for i in (0,1)]
 # Trim any extension beyond the baseplate's seating face.
 limit=b.Pos(0,0,60)*b.Box(600,264,150)
 body=(foot+ferrule+sweep[0]+sweep[1])&limit
 body=body-cylinder(p,d,3.05,14)
 for x,z in row['bolt_axes']:body=body-cylinder([x,c[1],z],[0.,1.,0.],2.2,16.)
 assert body.is_valid and len(body.solids())==1
 body.color=b.Color('#42a7ac');body.label=tag+' single bracket geometry'
 p0=np.array(row['rod_P']);p1=np.array(row['rod_N']);shaft=cylinder((p0+p1)/2+.5*d,d,3.,row['span']+25)
 shaft.color=b.Color('#8caac8');shaft.label='6 mm plain guide rod'
 sleevs=[]
 for f,label in [(0.,'Pollen'),(1.,'Nectar')]:
  u=p0+(p1-p0)*f;r=cylinder(u,d,6.5,12.)-cylinder(u,d,3.10,16.)
  r.label=f'{label} dummy sliding bushing';r.color=b.Color('#c6ab57')
  sleevs.append(r)
 return body,shaft,*sleevs
seen={}
for key in ('R_front',):
 v=A[key]['candidates'][0];parts=combo(v,key);body=parts[0]
 f=D/f'D41-{key}-bracket-HOLD.brep';b.export_brep(body,str(f))
 C=b.Compound(children=list(parts));b.export_brep(C,str(D/f'D41-{key}-with-size-poses-HOLD.brep'))
 reread=b.import_brep(str(f))
 err=abs(bounds(reread)-bounds(body)).max()
 assert err<1.e-5 and abs(reread.volume-body.volume)<1.e-4
 seen[key]=dict(bolt_axes=v['bolt_axes'],body_volume=body.volume,body_mm=bounds(body).tolist(),error_mm=err,solid_count=len(reread.solids()))
 print(key,seen[key],flush=True)
(D/'bracket_cad41b.json').write_text(json.dumps(seen,indent=2))
