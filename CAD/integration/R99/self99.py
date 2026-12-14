"""R53. Both axes on each side are 20 mm apart. Test true common interior of two metal pulley assemblies.
Separately, the shaft envelope is an azimuthal bound and expected to intersect bearing bore/hex teeth, not a real shaft.
"""
from assembly98 import *
def check():
 out={}
 for tag,f in [('Pollen',0.),('Nectar',1.)]:
  m=feeders(f);p=packfeed(m)
  k0,k1='F/1_16T_114.585','F/1_16T_134.585'
  S=[m[n]['s'] for n in (k0,k1)]
  yc=float(m[k0]['A'][1,3])
  print(tag,len(S[0].solids()),len(S[1].solids()),flush=True)
  grip=[]
  for x in [0.,-5.5,5.5,2.]:
   q=(x,yc,124.585)
   inside=[[i for i,a in enumerate(s.solids())if a.is_inside(q,1e-6)]for s in S]
   if all(inside):grip.append([q,inside])
  print('interior witnesses',grip,flush=True)
  g=rig.gap(*[rig.obj(p[n])for n in (k0,k1)])
  assert grip and g<0.
  out[tag]=dict(center_distance_mm=20.,diametral_pitch_mm=80./np.pi,pitch_circle_overlap_mm=80./np.pi-20.,simultaneous_native_interior=grip,mesh_contact=True)
 report(D/'self99.json',out)
if __name__=='__main__':check()
