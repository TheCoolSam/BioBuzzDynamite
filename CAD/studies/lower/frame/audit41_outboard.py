from support41 import *
import build123d as b
from cadbank import mesh
def shape_mesh(o):
 v,f,n=mesh(o,.08,.28)
 m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(v.astype(np.float64),f);m.endModel()
 return fcl.CollisionObject(m),np.array([v.min(0),v.max(0)]),n
def clear(o,B,q):
 return sorted((gap(o,ob(n,g)),n)for n,p,g in q if sep(B,p)<8)[:4]
out={}
A=json.loads((U/'support41.json').read_text())
v=updated(base())
for case in ('R_rear','L_front'):
 row=A[case]['candidates'][0]; s=row['side'];x=row['rod_x']
 bracket=b.import_brep(str(U/f'D41-{case}-bracket-HOLD.brep'));O,B,n=shape_mesh(bracket)
 res={'mesh_faces_missing':n}
 for tag in RADII:
  d=scene(v,tag);q=atlas({n:g for n,g in d.items()if n.startswith(('K/','P/','Y/'))},[x-45,-136,4],[x+45,136,136])
  q=[j for j in q if j[0] not in ['K/Inner_L','K/Inner_R']]
  res[tag]=dict(actual_body=clear(O,B,q))
  for xx,zz in row['bolt_axes']:
   # Body seating plane is |Y|128.57. Flange normal tool slides toward the bolt head from INSIDE.
   y=(135.43+.25+22)*s
   tool,Bx=cyl([xx,y,zz],[0.,1.,0.],4.2,44.)
   res[tag][f'mount driver {xx},{zz}']=dict(fixtures=clear(tool,Bx,q),bracket_gap=gap(O,tool))
  # Axial blank slides from corridor then seats through boss, no pre-cleared bolt assumptions.
  railp=np.array(row['rod_P']);railn=np.array(row['rod_N']);ax=np.array(row['axis']);L=row['span']+25.
  c=(railp+railn)/2+.5*ax
  bad=[]
  for dist in np.arange(0.,1.1*L,1.):
   a,C=cyl(c-dist*ax,ax,3.,L)
   near=clear(a,C,q)
   if near and near[0][0]<2:bad.append([dist,*near[0]])
  res[tag]['rod_pull_limit']=dict(fails=bad[:2],failed_count=len(bad))
 out[case]=res
 print(case,json.dumps(res),flush=True)
(U/'audit41_outboard.json').write_text(json.dumps(out,indent=2))
