from support41 import *
import build123d as b
from cadbank import mesh
v=updated(base());out={}
s=json.loads((U/'d42_landing.json').read_text())['candidates'][0]
if __name__=='__main__':
 body=b.import_brep(str(U/'D42-L_rear-slot-bracket-HOLD.brep'))
 pts,tri,n=mesh(body,.08,.28)
 m=fcl.BVHModel();m.beginModel(len(tri),len(pts));m.addSubModel(pts.astype(float),tri);m.endModel();O=fcl.CollisionObject(m);B=np.array([pts.min(0),pts.max(0)])
 for n,r in RADII.items():
  q=atlas({k:g for k,g in scene(v,n).items() if k.startswith(('K/','Y/','P/'))},[44,63,6],[77,138,55])
  q=[it for it in q if it[0] not in ('K/Inner_L','K/Inner_R')]
  desc=sorted((gap(O,ob(k,g)),k)for k,p,g in q if sep(p,B)<8)[:6]
  # 44mm access from outboard; outer sacrificial guard remains above or is removable as model dictates.
  tools=[]
  for xx,zz in s['bolts']:
   F,C=cyl([xx,135.43+.25+22,zz],[0,1.,0.],4.2,44)
   tools.append([xx,zz,[(w,k)for w,k in sorted((gap(F,ob(k,g)),k)for k,p,g in q if sep(p,C)<8)[:4]]])
  out[n]=dict(body=desc,mount_tools=tools)
 # Verify against bank at five mode positions incl lower gears, just local.
 p0=np.array(s['p']);p1=np.array(s['q']);rp=RADII['Pollen'];rn=RADII['Nectar']
 out['local_gear']=[]
 for t in np.linspace(0,1,5):
  r=rp+t*(rn-rp);g=[]
  for X in (42.,76.):
   w=np.array([X,0,r+7])+(r+16-7.2)*N
   g.extend([('wheel',cyl(w,M,16.,16.)),('shaft',cyl(w+20.5*M,M,4.66,47.)),('24T',cyl(w+32*M,M,10.4,14.))])
   if X==42.:g.append(('20T',cyl(w+[17,0,0]+32*M+OP*N,M,8.8,14.)))
  out['local_gear'].append([float(t),min((gap(O,k[0]),n)for n,k in g)])
 print(out,flush=True);(U/'audit42.json').write_text(json.dumps(out,indent=2))
