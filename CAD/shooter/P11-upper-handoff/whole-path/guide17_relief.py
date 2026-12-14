"""I17: preserve the whole guide's seat, screen the minimum throat relief. HOLD."""
from handoff16_hood import *
from handoff16_native import run as native
def capsule(a,c,r):
 a=np.array(a,float);c=np.array(c,float);u=c-a
 head=b.Solid.make_sphere(r,b.Plane(origin=tuple(a)))
 tail=b.Solid.make_sphere(r,b.Plane(origin=tuple(c)))
 mid=cyl(tuple(a),tuple(u/np.linalg.norm(u)),r,float(np.linalg.norm(u)))
 return mid.fuse(head,tail).clean()
def run():
 j=A.Joined()
 _,s,z,I,l=A.assemble(j.v,j.R,j.C,'Pollen',0.)
 q=j.solid(l['I/Guide']);f=loadjson(HERE/'evidence/handoff16_native.json')
 prereq=loadjson(HERE/'evidence/upper_height_seed.json')
 paths=[]
 for name,r in rig.RADII.items():
  v=next(q for q in prereq[name]['trials']if q['receiver_z']==216.)
  Y=28. if name=='Nectar' else 0.
  Z=v['ball_z'];E=v['required_lateral_mm'];H=v['arrival_Z']
  path=[(0.,-Y,165.),(0.,-Y,Z),(E,-Y,H)]
  for a,c in zip(path,path[1:]):paths.append((name,capsule(a,c,r+2.)))
 for margin in (0.,):
  z=q.cut(*[d for name,d in paths]).clean()
  solids=sorted(z.solids(),key=lambda p:p.volume,reverse=True)
  print('I17 mass',q.volume,[d.volume for d in solids],flush=True)
  block=boundsbox(np.array([-78,-38,286]),np.array([-44.,38.,310]))
  before=common(q,block);after=common(z,block)
  tests=[]
  for name,uu in f['witnesses'].items():
   for t in uu:
    c=np.array(t['witness']['xyz']);c[1]-=28. if name=='Nectar'else 0.
    tests.append(dict(mode=name,witness=t['pitch'],ball_overlap_mm3=common(z,b.Pos(*c)*b.Sphere(rig.RADII[name])),gap_mm=z.distance_to(b.Vertex(*c))-rig.RADII[name]))
  note=dict(original_volume=q.volume,result_volumes=[s.volume for s in solids],valid=z.is_valid,seat_box_retention_mm3=[before,after],native_ball_witnesses=tests,scope='Relief feasibility only. Cut subtracts +2 mm path overbounds in guide-local coordinates of both size modes. Both mode strips and attachments will require a new strength and end-to-end feed check. No part gets silently removed. HOLD.')
  report(HERE/'evidence/guide17_relief.json',note)
  if z.is_valid and len(solids)==1:
   m={};add(m,'I/R95 original',q,'original','#676f7e');add(m,'I17/R95 relief',z,'relieved','#2db6b4')
   bd.export_step(z,str(HERE/'I17-guide-relief-HOLD.step'))
   picture(packed({'I17/R95 relief':m['I17/R95 relief']},'I17'),'I17-guide-dark.png','I17   /   Throat relief feasibility','Original rail seat retained    •    Guides, stops and load not qualified    •    HOLD',eye=(1.25,-1.4,1.04),focus=(-40,18,262),span=173.)
if __name__=='__main__':run()
