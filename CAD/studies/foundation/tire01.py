"""Roller contact witnesses, real stock at all shaft phases. No stiffness or force inferred."""
from cadbank import *
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder,GeomAbs_Sphere
import math
def ballrecords():
 out={}
 for name in ('Pollen','Nectar'):
  part=bd.import_brep(str(CACHE/(name+'.brep')))
  d=[BRepAdaptor_Surface(x.wrapped)for x in part.faces()]
  holes=[x.Cylinder().Radius()for x in d if x.GetType()==GeomAbs_Cylinder]
  radii=[x.Sphere().Radius()for x in d if x.GetType()==GeomAbs_Sphere]
  r=max(radii);h=max(holes);assert len(holes)==26 and len(radii)==3
  out[name]=dict(count_holes=len(holes),radius=r,inner=min(radii),opening=h,sag=r-math.sqrt(r*r-h*h))
 return out
def tire(k):
 a=stock(k)
 sol=sorted(a.solids(),key=lambda t:-t.volume);assert len(sol)==2
 out=[]
 for i,x in enumerate(sol):
  v,f,miss=mesh(x,.034,.16);r=np.hypot(v[:,0],v[:,2])
  q=dict(volume=x.volume,radial=float(r.max()),axial=[float(v[:,1].min()),float(v[:,1].max())],samples=len(v),miss=miss)
  print(k,i,q,flush=True);out.append(q)
  if i:continue
  R=round(q['radial']);assert R in (16,24) and abs(q['radial']-R)<.002
  act=v[r>=R-.3];rr=np.hypot(act[:,0],act[:,2]);p=np.arctan2(act[:,2],act[:,0])
  # Measure the largest polar gap among full-radius witnesses for each physical strip.
  # Angle error from any requested azimuth is <= one half this gap.
  strips=[]
  for level in [.025,.05,.10,.15,.225,.30]:
   for y in np.arange(-7,7.01,.5):
    for width in [.5,1.,1.5,2.,2.5]:
     ok=(rr>=R-level)&(abs(act[:,1]-y)<=width)
     if ok.sum()<40:continue
     ang=np.sort(p[ok]);gap=float(np.diff(np.r_[ang,ang[0]+math.tau]).max())
     if gap>.7:continue
     strips.append([float(y),float(width),level,gap/2])
  print('strips',len(strips),flush=True)
  q['strips']=strips
 assert out[1]['radial']<6.005
 return out
def generate():
 b=ballrecords();print(b,flush=True)
 out={'balls':b}
 for diam in [32,48]:
  out[str(diam)]=tire(f'3632-4008-{diam:04d}');report('tire01.json',out)
if __name__=='__main__':generate()

