from fixed46 import *
import build123d as b
from cadbank import mesh
U=Path(__file__).parent
out={}
# BREP may not preserve assembly labels after exact readback; positional geometry uses source cheeks explicitly.
src=(U/'fixed53_cad.py').read_text().split('kk={}')[0]
scope={'__file__':str(U/'fixed53_cad.py')}
exec(src,scope)
for tag,r in RADII.items():
 ref=scene(v,tag);q=atlas({k:g for k,g in ref.items()if k.startswith(('Y/','P/','K/'))and g['unit']!='tower'},[-44,-79,90],[44,79,155])
 cur={}
 for sx,sy in itertools.product((-1,1),repeat=2):
  C=scope['cheek'](sx,sy*(r-6.5+14.415),sy)
  vv,f,miss=mesh(C,.08,.31);b=bb(vv)
  model=fcl.BVHModel();model.beginModel(len(f),len(vv));model.addSubModel(vv.astype(float),f);model.endModel()
  A=fcl.CollisionObject(model)
  c=sorted((gap(A,ob(n,g)),n)for n,p,g in q if sep(b,p)<8)[:5]
  solidball=min((gap(A,fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([0.,0.,Z])))),float(Z))for Z in np.arange(97.,151.51,.25))
  cur[f'{sx}/{sy}']=dict(fnm=miss,frame=c,ball=solidball)
 print(tag,cur,flush=True);out[tag]=cur
(U/'fixed53_audit.json').write_text(json.dumps(out,indent=2))
