"""Native-shape verification of small margins, overtravel limit and idler flange clearances."""
from stroke import *
def stop_pair(z0=182.95):
 # Confine contact to the flat top at the root. Avoid links and the side rails. Mounting not modeled.
 w={}
 dx=-39.5+8/(2*tan(pi/10))
 for y in (-26.,26.):
  add(w,'Stops/Head'+str(int(y)),bx(dx+8.9,y,z0+1.5,7.,5.,3.),'block','#f2c45f')
 return w
def Zbed(r,x,y=0.,W=9.,R=G.R):
 E=sqrt(r*r-(G.TRACK-W/2-abs(y))**2)+R
 a=math.atan2(ZR-G.FRONT_Z,G.FRONT_X-XR)
 if x-XR>=E*math.sin(a):return ZR-math.tan(a)*(x-XR)+E/math.cos(a)
 return ZR+sqrt(E*E-(x-XR)**2)
def run(m):
 p=HERE/'evidence/native02.json';out={}
 a=sweeps(m);sp=rotating();blade=a['Sweep/Blade']['s'];fork=m['J/Fork']['s']
 out['blade_spin_envelope_mm']={n:blade.distance_to(s['s']) for n,s in sp.items()}
 print('spin',out['blade_spin_envelope_mm'],flush=True)
 t=stop_pair();hits={}
 for h in [134.,135.,135.45,135.55,136.]:
  hits[str(h)]={}
  for k,s in select(m,['fork']).items():
   j=mv(s['s'],T(0,0,h))
   pair=[t['s']for t in t.values()]
   d=min(j.distance_to(y) for y in pair)
   v=sum(common(j,y)for y in pair) if d<1.e-5 else 0.
   hits[str(h)][k]=[d,v]
 out['illustrative_relocated_stops_gap_mm_and_common_mm3']=hits
 out['stop_datum']=dict(lower_face=182.95,contact_stroke=135.45,remaining_to_wrap_mm=.55,material='unmounted landing witness only')
 print('stop',hits['135.0'],hits['135.45'],hits['135.55'],flush=True)
 report(p,out)
 flange=m['J/Rear16T_L']['s'].solids()[6]
 out['flange_check']={}
 for nm,r in rig.RADII.items():
  results=[]
  for y in (-1.,0.,1.):
   x=0.;z=Zbed(r,x,y);d=math.hypot(x-XR,z-ZR)
   bottom=b.Vertex(x,y,z);contact=flange.distance_to(bottom)-r
   Rf=.5*(box(flange)[1,0]-box(flange)[0,0])
   g=hypot(d-Rf,9.-y)-r
   results.append(dict(y=y,z=z,outer_cylinder_bound=g,annular_flange_mm=contact))
  out['flange_check'][nm]=results;print('annular',nm,results,flush=True)
 out['scope']='Nominal reference only. Conservative swept blade partially fills the slot-end rounds. Bearing fits and tracking require measurement. Lower contact considered on smooth envelope only, no belt deflection. Flange contour taken from the inward 3417 annular solid. Relocated P4 upper stop pads are unsupported space claims and may conflict with receiver.'
 report(p,out)
if __name__=='__main__':run(make(False))

