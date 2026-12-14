"""One actual 8 mm pitch chain roller witness. No mesh interior assumptions. HOLD."""
from chain03 import *
def verify():
 sources=row();e={}
 for mode,r in rig.RADII.items():
  z=Zbed(r,0.)
  i=5 if mode=='Pollen'else 7
  k='Rise/1/%02d'%i
  # Inner link at Z81 or 97. One roller stock geometry, compare its box corners and native common volume independently.
  s=sources[k]['s'].solids()
  roll=min([s[0],s[4]],key=lambda v:abs(box(v).mean(0)[2]-z))
  a,d=box(roll); c=np.array([0.,0.,z])
  furthest=np.linalg.norm(np.maximum(abs(a-c),abs(d-c)))
  g=roll.distance_to(b.Vertex(*c))-r
  V=common(roll,b.Pos(*c)*b.Sphere(r))
  print('audit',mode,a,d,furthest,r,roll.volume,V,flush=True)
  assert V>1 and V<=roll.volume+1.e-4
  e[mode]=dict(center=c,part=k,roller_bbox=[a,d],roller_volume=roll.volume,common_mm3=V,furthest_box_corner_radius=furthest,nearest_intrusion=g)
  print(mode,e[mode],flush=True)
 report(HERE/'evidence/pins03.json',e)
if __name__=='__main__':verify()

