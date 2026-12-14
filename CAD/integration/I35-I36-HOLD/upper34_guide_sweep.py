"""HOLD: native swept bearing keepout against the retained I17 guide."""
from upper33_motion import *
from guide17_relief import boundsbox
def run():
 g=b.import_step(str(HERE/'I17-guide-relief-HOLD.step'))
 _,_,_,bearing,_=make(1,21.,56.5)
 c=np.array([10.,46.5,216.])+RAY*22.
 delta=np.array([0.,-20.5,0.])
 keepbox=boundsbox(np.array([-78,-38,286]),np.array([-44.,38.,310]))
 before=common(g,keepbox)
 out=[]
 for margin in (1.5,2.0):
  radius=7.5+margin; thick=5+2*margin
  plane=b.Plane(origin=tuple(c+delta/2),x_dir=(0,1,0),z_dir=tuple(RAY))
  sweep=A.cylinder(c,RAY,radius,thick).fuse(A.cylinder(c+delta,RAY,radius,thick),plane.location*b.Box(20.5,2*radius,thick)).clean()
  assert len(sweep.solids())==1
  t=g.cut(sweep).clean()
  assert t.is_valid and len(t.solids())==1
  after=common(t,keepbox)
  gaps=[float(t.distance_to(mv(bearing,T(*(delta*f))))) for f in np.linspace(0.,1.,42)]
  row=dict(target_margin=margin,orig_vol=g.volume,revised_vol=t.volume,rail_before=before,rail_after=after,min_bearing_gap=min(gaps),samples=len(gaps),valid=t.is_valid)
  out.append(row);print(row,flush=True)
  if margin==2. and abs(before-after)<.001:
   b.export_brep(t,str(HERE/'I34-guide-sweep-HOLD.brep'))
 report(HERE/'evidence/upper34_guide_sweep.json',dict(scope='Native +Y receiver bearing 42 local relative positions; cylinder sweep covers all intermediate Y. This is a guide trim study, not a check of opposed guide contact, negative side, hardware or fabrication.',results=out))
if __name__=='__main__':run()
