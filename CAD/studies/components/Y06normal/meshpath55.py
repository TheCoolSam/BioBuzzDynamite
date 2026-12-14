"""Independent true helical tooth tessellation along the same straight radial install line.
This is a screening mesh; do not interpret nominal gaps as validation of printed tooth geometry.
"""
from fast06 import *
import hashlib
def inspect():
 d=scene('y06teeth')
 R=solid(d['YawGear']);P=solid(d['YawPin'])
 nn=np.array([cos(radians(180.-17*360/140)),sin(radians(180.-17*360/140)),0.])
 M=d['YawPin']['obj'][2];ctr=M[:,3]
 assert np.linalg.norm(ctr[:2]-124.5*nn[:2])<1.e-5
 edges=[];faces=[]
 for r in np.linspace(5.5,0.,111):
  Q=M[:3,3]+r*nn;P.setTransform(fcl.Transform(M[:3,:3],Q))
  res=fcl.DistanceResult();v=fcl.distance(R,P,fcl.DistanceRequest(enable_nearest_points=True),res)
  s=[round(float(r),4),round(v,6)]
  edges.append(s)
  if r<.22:faces.append([r,[a.tolist() for a in res.nearest_points]])
 print('min',min(edges,key=lambda j:j[1]),'poses',len(edges),flush=True)
 gear={k:len(d[k]['obj'][1])for k in ('YawGear','YawPin')}
 sig={k:hashlib.sha256((Path('/tmp/rgn_y06teeth')/k).read_bytes()).hexdigest()for k in ('parts.json','display.npz')}
 Path('meshpath55.json').write_text(json.dumps(dict(unit=nn.tolist(),mesh_counts=gear,matrix=M.tolist(),centers=[(ctr+5.5*nn).tolist(),ctr.tolist()],minimum_mesh=min(edges,key=lambda j:j[1]),distances=edges,closest=faces,hashes=sig),indent=1))
if __name__=='__main__':inspect()
