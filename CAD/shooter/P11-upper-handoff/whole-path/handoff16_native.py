"""Confirm the raised carriage guide's sphere overlap natively, not a mesh flag."""
from handoff16_hood import *
def run():
 j=A.Joined();data=loadjson(HERE/'evidence/handoff16_hood.json')
 out={}
 for name,r in rig.RADII.items():
  out[name]=[]
  for track in [data['modes'][name][0],data['modes'][name][-1]]:
   p=track['pitch']; row=track['results']['any_except_Rhino']['min']
   _,s,z,I,l=A.assemble(j.v,j.R,j.C,name,p)
   q=j.solid({**s,**z,**I,**l}[row['part']]);c=row['xyz']
   w=b.Pos(*c)*b.Sphere(r)
   qbox=box(q);cp=common(q,w)
   ans=dict(pitch=p,witness=row,target_bbox=qbox,exact_distance_to_ball_center_minus_radius_mm=q.distance_to(b.Vertex(*c))-r,solid_overlap_mm3=cp)
   print(name,ans,flush=True);out[name].append(ans)
   report(HERE/'evidence/handoff16_native.json',dict(witnesses=out,scope='Exact positive volumes confirm CAD interference to the nominal hard ball across modes at sampled pitch extremes. Guide is a retained structural part, not permission to remove it. HOLD.'))
if __name__=='__main__':run()
