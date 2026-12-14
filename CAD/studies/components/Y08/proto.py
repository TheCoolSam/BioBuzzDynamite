"""RAGNAR Y08 passive FTC encoder on independent fixed deck. CAD study, not a fabrication release.
Units mm. Z0 tile. One printed +Z-face-down follower, passive bearing case and lid. No changes to 26T CR drive.
"""
import os,sys,math,json,hashlib
from pathlib import Path
import build123d as b
import numpy as np
from herring import gear
from functools import lru_cache
from math import cos,sin,sqrt,radians
HERE=Path(__file__).resolve().parent
OEM=HERE/'oem'
CACHE=Path(os.environ.get('RAGNAR_CACHE','/tmp/rg15'))
TEETH=32;RING=140; DRIVE=26; M=1.5; DIST=M*(RING+TEETH)/2
AZ=-13*360/140; ROT=0.;AF=12.52
BIAS=.25;TRAVEL=8.;DIST+=BIAS
C=np.array([DIST*cos(radians(AZ)),DIST*sin(radians(AZ)),0.])
U=C/DIST; ZDECK=104.57;TOP=108.
PORT=[(-19.05,-6.35),(19.05,-6.35)]
FOOT=[(-31.8,-6.35),(31.8,-6.35)]
PIN=[(x,y-8.5) for x,y in FOOT]
TIE=[(73.,-114.),(73.,-125.)]
T=b.Pos
def X(a):return b.Rot(a,0,0)
def Z(a):return b.Rot(0,0,a)
def move(o,tr):return b.Compound.cast(o.wrapped.Moved(tr.wrapped))
def rad(x):return radians(x)
def vc(x,y,z,r,h):return b.Solid.make_cylinder(r,h,b.Plane(origin=(x,y,z)))
def hole(x=0,y=0,r=2.2):return vc(x,y,70,r,110)
def plane(pts,z,t):return b.Solid.extrude(b.Face(b.Wire.make_polygon([(x,y,z)for x,y in pts],close=True)),(0,0,t))
def capsule(x,y,r,z,h,angle,length):
 u=np.array([cos(rad(angle)),sin(rad(angle))]);v=np.array([-u[1],u[0]]);p=np.array([x,y]);q=p+length*u
 return vc(*p,z,r,h).fuse(vc(*q,z,r,h),plane([p-r*v,p+r*v,q+r*v,q-r*v],z,h))
def shift(x,y,z):return T(x,y,z)
def hexp(af,z,h,phase):
 return plane([(af/sqrt(3)*cos(rad(phase+i*60)),af/sqrt(3)*sin(rad(phase+i*60)))for i in range(6)],z,h)
def bearingcap(z,h):
 # Main round shoulder and two tangent ears, connected by web; first version for fit check.
 R=14.25;r=5.8
 s=vc(0,0,z,R,h)
 for x,y in PORT:
  a=math.atan2(y,x);g=math.acos((R-r)/math.hypot(x,y))
  e=np.array([[cos(a+p*g),sin(a+p*g)]for p in (-1,1)])
  t=plane([R*e[0],R*e[1],np.array([x,y])+r*e[1],np.array([x,y])+r*e[0]],z,h)
  s=s.fuse(t,vc(x,y,z,r,h))
 return s.solids()[0]
def shaft(full=True):
 # Same transverse family, phase + mirrored helix as the Y06 YawPin teeth02 generator.
 p=gear(32,width=11.).moved(X(90)) if full else vc(0,0,-5.5,25.5,11.)
 p=move(p,T(0,0,141.5)*Z(AZ-ROT))
 stem=hexp(AF,104.27,19.08,30.3048)
 # Light M4 heat-set pilot; insert depth and grip need a real coupon.
 p=p.fuse(vc(0,0,131.4,9.15,4.75),vc(0,0,123.18,8.46,8.40),stem)
 p=p.cut(vc(0,0,103.27,2.85,9.2),b.Solid.make_cone(3.35,2.85,.5,b.Plane(origin=(0,0,104.27))))
 assert len(p.solids())==1
 return p.solids()[0]
def collar():
 c=bearingcap(123.4,10.60)
 cuts=[hole(0,0,10.30),vc(0,0,123.0,11.54,8.50)]
 for x,y in PORT:
  cuts+=[vc(x,y,123.2,2.85,8.6),b.Solid.make_cone(3.35,2.85,.5,b.Plane(origin=(x,y,123.4)))]
 return c.cut(*cuts).solids()[0]
def lid():
 # Bed face: z123.4 downward, legs print upright; match through-stock case ears.
 c=bearingcap(121.,2.4)
 for x,y in FOOT:
  q=math.copysign(19.05,x)
  c=c.fuse(capsule(q,y,5.8,121.,2.4,0. if x>0 else 180.,abs(x-q)),
           capsule(x,y,5.5,108.,14.75,-90.,8.5),vc(x,y-8.5,106.,2.5,2.2))
  c=c.cut(vc(x,y,107.8,2.85,8.60),b.Solid.make_cone(3.35,2.85,.5,b.Plane(origin=(x,y,108))))
 c=c.cut(hole(0,0,10.30),*[hole(x,y)for x,y in PORT],*[hole(x,-17.9605,5.9) for x in (-17.9605,17.9605)])
 assert len(c.solids())==1
 return c.solids()[0]
def world(o):return move(o,T(*C)*Z(ROT))
def trims():
 # The 5 mm pins limit inward drift; the Ø4.4 slots allow a 0.30 nominal radial adjustment.
 h=[world(capsule(0,0,9.10,100,10,AZ-ROT,TRAVEL))]
 h+=[world(capsule(x-U[0]*.15,y-U[1]*.15,2.20,100,10,AZ-ROT,.30))for x,y in FOOT]
 h+=[world(capsule(x,y,2.65,100,10,AZ-ROT,TRAVEL))for x,y in PIN]
 h+=[hole(x,y)for x,y in TIE]
 # Shallow plan-view, same-tool, R2.2 edge scallop at -Y. Paint the matching ring tooth only, not its flanks.
 h+=[hole(0,-131.)]
 return h
def modify_fixed_plate(plate):
 # Keep metal at front-right edge of one and the same flat K03/Y06 fifth plate.
 a=b.Solid.make_box(54.,46.,3.43,b.Plane(origin=(100.,-100.,104.57)))
 a=a.fillet(5.,[e for e in a.edges().filter_by(b.Axis.Z) if e.center().X>140.])
 a=plate.fuse(a)
 e=[e for e in a.edges().filter_by(b.Axis.Z) if abs(e.center().X-108)<1e-3 and abs(e.center().Y+77)<=23.01]
 assert len(e)==2
 a=a.fillet(4.,e)
 a=a.cut(*trims())
 assert len(a.solids())==1 and a.is_valid
 return a.solids()[0]
@lru_cache
def load(sku):
 f=(OEM/(sku+'.step')) if (OEM/(sku+'.step')).is_file()else CACHE/(sku+'.step')
 if sku=='am5200':f=HERE/'am5200.step'
 target=HERE/(sku+'.tmp.brep')
 if target.is_file() and sku!='am5200':return b.import_brep(str(target))
 part=b.import_step(str(f))
 if sku!='am5200':b.export_brep(part,str(target))
 return part
def am():
 main=HERE/'housing.tmp.brep'
 if not main.exists():
  s=load('am5200')
  body=b.Compound([q for i,q in enumerate(s.children) if i!=3]);b.export_brep(body,str(main));b.export_brep(s.children[3],str(HERE/'hexwheel.tmp.brep'));b.export_brep(s.children[4],str(HERE/'6703.tmp.brep'))
 return [b.import_brep(str(HERE/(n+'.tmp.brep')))for n in ('housing','hexwheel','6703')]
def model(full=True):
 sku1='2800-0004-0010';sku2='2802-0004-0008';sku3='2800-0004-0016'
 a={}
 def add(n,s,clr,kind,sku=None,tr=None):
  if tr is not None:s=move(s,tr)
  a[n]=(s,clr,kind,sku or n)
 h,rotor,s =am()
 add('Housing',h,'#465874','OEM','am-5200',T(0,0,108.30))
 add('Hexrotor',rotor,'#ecba68','OEM','am-5200',T(0,0,108.30))
 add('Rotor',shaft(full),'#4de6cc','print')
 add('Body',collar(),'#6d97bf','print')
 add('Lid',lid(),'#97acc0','print')
 for j in range(2):add('Bearing'+str(j),s,'#dce7ef','OEM derivative','6656K189',T(0,0,122.4+4*j))
 add('Disc',vc(0,0,102.47,12,1.80).cut(hole()),'#f2d173','print')
 add('Axial',load(sku2),'#bdc9de','OEM',sku2,T(0,0,102.47-2.20)*X(180))
 # Inserts shown at pilot envelope, not modeled threads or knurling.
 for j,(x,y) in enumerate([(0.,0.)]+PORT+FOOT):
  z=104.27 if j==0 else 123.4 if j<3 else 108.
  add('Insert'+str(j),vc(x,y,z,2.85,6).cut(hole(x,y,2.001)),'#d9a652','fit reserve','M4 insert 6mm pilot envelope')
 for j,(x,y) in enumerate(FOOT):
  add('Clamp'+str(j),load(sku1),'#aebccc','OEM',sku1,T(x,y,ZDECK+10.))
 for j,(x,y) in enumerate(PORT):
  add('Seat'+str(j),load(sku3),'#ced8df','OEM',sku3,T(x,y,114.30+16.))
 return a
def B(o):
 bb=o.bounding_box(optimal=True)
 return np.array([list(bb.min),list(bb.max)])
def gap(a,b):return np.linalg.norm(np.maximum(0,np.maximum(a[0]-b[1],b[0]-a[1])))
def common(a,c):
 from OCP.BRepGProp import BRepGProp
 from OCP.GProp import GProp_GProps
 from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
 from OCP.TopTools import TopTools_ListOfShape
 alg=BRepAlgoAPI_Common();alg.SetNonDestructive(True)
 tops=[TopTools_ListOfShape(),TopTools_ListOfShape()];tops[0].Append(a.wrapped);tops[1].Append(c.wrapped)
 alg.SetArguments(tops[0]);alg.SetTools(tops[1]);alg.Build()
 if not alg.IsDone():raise RuntimeError('OCCT intersection failed')
 sh=alg.Shape()
 if sh.IsNull():return 0.
 gp=GProp_GProps();BRepGProp.VolumeProperties_s(sh,gp);return gp.Mass()
def render_exchange(a):
 mats={};ps={}
 for j,(n,(s,c,k,sku))in enumerate(a.items()):
  v,f=s.tessellate(.024 if n=='Rotor' else .05,.14 if n=='Rotor' else .2);v=np.array([tuple(i)for i in v]);f=np.array(f,dtype=np.int32)
  i=str(j);mats['v'+i]=v;mats['f'+i]=f
  m=T(*C)*Z(ROT);q=m.wrapped.Transformation()
  M=np.array([[q.Value(j,i)for i in (1,2,3,4)]for j in (1,2,3)])
  w=v@M[:,:3].T+M[:,3]
  ps[n]=dict(id=i,hex=c,kind=k,sku=sku,M=M.tolist(),bounds=[w.min(0).tolist(),w.max(0).tolist()],unit='idler' if n in ('Rotor','Disc','Axial','Hexrotor','Insert0')else 'fixed')
  print('meshed',n,len(f),flush=True)
 np.savez_compressed('display.npz',**mats)
 Path('parts.json').write_text(json.dumps(ps,indent=1))
def run(full=True,mesh=True):
 a=model(full)
 bs={};rep={};print('pose',C.tolist(),AZ,ROT,flush=True)
 for n,(v,c,k,sk)in a.items():
  bs[n]=B(v);ok=bool(v.is_valid)
  rep[n]=dict(bbox=bs[n].tolist(),volume=v.volume,valid=ok,nsolids=len(v.solids()),kind=k,sku=sk)
  print(n,np.round(bs[n],4).tolist(),round(v.volume,4),len(v.solids()),ok,flush=True)
 Path('dimensions.json').write_text(json.dumps(rep,indent=1))
 if mesh:render_exchange(a)
 results=[]
 for n,(v,*_) in a.items():
  for m,(q,*_)in a.items():
   if m<=n or gap(bs[n],bs[m])>.02:continue
   x=common(v,q);results.append((n,m,x));print('HIT'if x>1e-4 else '-',n,m,round(x,5),flush=True)
 Path('contacts.json').write_text(json.dumps(results,indent=1))
if __name__=='__main__':run('--smooth'not in sys.argv)
