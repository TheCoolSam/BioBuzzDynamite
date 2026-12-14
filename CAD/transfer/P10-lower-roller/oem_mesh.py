"""Real stock Gecko vs named fixtures at one feed, one escape posture. HOLD."""
from rig import *
from updateframe import updated
from diagonal_feed import ob
from pathlib import Path
from math import sin,cos,radians
D=Path(__file__).parent
def run():
 wheel=bd.import_brep(str(CACHE/'3632-4008-0048.brep'))
 rotor=updated(base());world=scene(rotor,'Pollen',pitch=-20,yaw=-145)
 out={};entries=[]
 for i,angle in enumerate((-19.39248846081545,65.,85.)):
  name=('feed','escape65','escape85')[i]
  x,z=72-56*cos(radians(angle)),152+56*sin(radians(angle))
  bodies=[mv(wheel,T(x,y,z))for y in (-12.,12.)]
  targets=('Y/Deck','Y/RingInner') if i==0 else ('H/Post_0','H/Sleeve_0','H/Rhino_L')
  rows=[]
  for w in bodies:
   vv,ff,_=mesh(w,.14,.29);o=fcl.BVHModel();o.beginModel(len(ff),len(vv));o.addSubModel(vv.astype(float),ff);o.endModel()
   wobj=fcl.CollisionObject(o)
   for key in targets:
    p=world[key]
    value=gap(wobj,ob(key,p))
    rows.append([key,float(value)])
  out[name]=dict(pair_origin_XZ=[x,z],angle=angle,scoped_OEM_mesh_gap_mm_negative_is_surface_contact=rows)
  entries.extend(bodies)
 # Isolated local exact assembly snapshot, fixture assets not in the public repository.
 f=D/'P10-roller-witness-HOLD.step'
 model=bd.Compound(children=entries);bd.export_step(model,str(f))
 assert len(bd.import_step(str(f)).solids())==len(model.solids())
 report(D/'oem_mesh.json',out);print(out,flush=True)
if __name__=='__main__':run()
