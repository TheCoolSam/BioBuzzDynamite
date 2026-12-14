"""Check proposed receiver bearing/shaft against the actual combined I17+R103 hard hood."""
from handoff18_combined import *
def run():
 j=A.Joined()
 _,_,_,m0,_=A.assemble(j.v,j.R,j.C,'Pollen',-20.)
 guide=b.import_step(str(HERE/'I17-guide-relief-HOLD.step'))
 path=Path(os.environ['RAGNAR_R103_DIR'])
 outlets={}
 for side in (-1,1):
  n='H/Outlet_'+str(side)
  outlets[n]=mv(b.import_brep(str(path/f'R103-rear-outlet-{side}-HOLD.brep')),np.linalg.inv(m0[n]['T']))
 rows=[]
 ray=np.array([-2**-.5,0.,2**-.5])
 for nm in ('Pollen','Nectar'):
  for pitch in (-20.,-10.,0.,10.,20.):
   _,f,z,m,l=A.assemble(j.v,j.R,j.C,nm,pitch)
   world={**f,**z,**m,**l};replace={}
   add(replace,'I/Guide',mv(guide,T(0.,28. if nm=='Nectar'else 0.,0.)))
   for n,g in outlets.items():add(replace,n,mv(g,m[n]['T']))
   world.update(packed(replace,'B20_'+nm+str(pitch)))
   # Include all rotating hood hardware; bearings, shafts themselves are provisional until grounded.
   f=Set(world)
   for h in (19.,21.,23.,25.):
    cand={}
    for sgn in (-1,1):
     c=np.array([10.,sgn*(46.5 if nm=='Pollen'else 54.),216.])
     for name,pos,L,r in [('bearing',h,5.,7.5),('shaft',(h+8.5)/2.,h-1.5,4.65)]:
      add(cand,f'B20/{sgn}/{name}',A.cylinder(c+ray*pos,ray,r,L))
    a=Set(packed(cand,'B20_'+nm+str(h))).cross(f,.01)
    rows.append(dict(mode=nm,pitch=pitch,bearing_axial_mm=h,**a))
    print(nm,pitch,h,round(a['nearest_mm'],5),a['nearest_pair'],a['flags'][:4],flush=True)
   report(HERE/'evidence/bearing20_fit.json',dict(rows=rows,scope='Actual represented raised hood with I17 and existing R103 notch, against proposed shaft and bearing cylinders. Wear, stock fit, mounts, service, wires and arm actuation remain HOLD.'))
if __name__=='__main__':run()
