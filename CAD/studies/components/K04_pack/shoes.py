"""Actual shoe orientation and STL topology only. Intended for a single fit coupon, not structural or restraint approval."""
import build123d as b,struct,numpy as np,json
from pathlib import Path
from battery import shoe
from prep import bo
def details(s):
 q=shoe(s)
 sh=b.Rot(X=-90*s)*q  # put the fence and base on the bed together, no midair fence
 lo,hi=bo(sh,True);u=b.Pos(*(-lo))*sh
 planar=[]
 for f in u.faces():
  if f.geom_type!=b.GeomType.PLANE:continue
  n=f.normal_at()
  if n.Z<-.1:planar.append(dict(n=list(n),box=bo(f,True).round(5).tolist(),area=f.area))
 assert all(max(row['box'][1][2],0)<0.0001 for row in planar)
 edge='L' if s==1 else 'R'
 path=Path('K04B')/('K04B_FIT_ONLY_Shoe_'+edge+'.stl')
 b.export_stl(u,path,tolerance=.018,angular_tolerance=.12)
 raw=path.read_bytes();n=struct.unpack_from('<I',raw,80)[0]
 assert len(raw)==84+50*n
 rec=np.frombuffer(raw,offset=84,dtype=[('normal','<3f'),('tri','<f4',(3,3)),('flags','<u2')])
 tri=rec['tri'].astype('float64')
 _,indices=np.unique(tri.reshape(-1,3),axis=0,return_inverse=True)
 ix=indices.reshape(-1,3)
 edges=np.concatenate([ix[:,[0,1]],ix[:,[1,2]],ix[:,[2,0]]])
 allE=np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)
 assert np.min(allE[1])==2 and np.max(allE[1])==2
 assert len(np.unique(edges,axis=0))==len(edges)
 v=float((np.cross(tri[:,0],tri[:,1])*tri[:,2]).sum()/6)
 assert abs(v-u.volume)<.001*u.volume
 rr=dict(name=edge,shape_size=(hi-lo).round(5).tolist(),bore=4.4,number=2,triangles=int(n),watertight_by_edge=True,exact_volume=u.volume,mesh_volume=v,unsupported_flat_faces=planar)
 print(edge,rr,flush=True)
 return rr
if __name__=='__main__':
 rows=[details(s)for s in (1,-1)]
 Path('K04B/shoes.json').write_text(json.dumps(rows,indent=1))
