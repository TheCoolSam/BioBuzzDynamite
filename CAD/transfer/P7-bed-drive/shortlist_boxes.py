"""CAD envelope exports and nonbelt broad phase of two conservative P7 leads. Run after quick.py."""
from bed_drive import *
def run():
 v=updated(base()); cases={size:atlas({k:g for k,g in scene(v,size,pitch=0.).items() if k.startswith(('P/','K/','Y/'))},[20,-130,-5],[255,130,161]) for size in ('Pollen','Nectar')}
 output={}
 for name,center,y in [('front',F,72.),('rear',R,55.)]:
  track=drive(A,center,y)
  shafttips={part:local(*[a[0],(y+20)/2,a[1]],4.66,y-14)
          for part,a in [('input stub envelope',A),('bed stub envelope',center)]}
  parts={'single belt':track,'pivot pulley':local(A[0],y,A[1],RW,12.),'bed pulley':local(center[0],y,center[1],RW,12.),**shafttips}
  for k,p in parts.items():p.label=k+' HOLD'
  test={}
  for key,p in parts.items():
   if key=='single belt':continue
   B=box(p);r=[]
   for size,s in cases.items():
    for n,Q,g in s:
     dist=sep(B,Q)
     if dist<=4.:r.append([round(dist,4),size,n])
   test[key]=sorted(r)
  instance=D/('P7-'+name+'-envelopes-HOLD.step')
  model=bd.Compound(children=list(parts.values()));bd.export_step(model,str(instance));assert len(bd.import_step(str(instance)).solids())==5
  L=hypot(center[0]-A[0],center[1]-A[1])
  output[name]={'output_XZ':center,'plane_Y':y,'center_distance_mm':L,'equivalent_equal_16T_belt_pitch_length_mm':2*L+80,'nonbelt_AABB_pairs_within_4_mm':test}
  print(name,output[name],flush=True)
 report(D/'shortlist_boxes.json',output)
if __name__=='__main__':run()
