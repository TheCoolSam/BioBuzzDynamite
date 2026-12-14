"""U31 editable inspection solids; not a complete receiver or fabrication release."""
import json,os,itertools,math
from pathlib import Path
import build123d as b
from u30 import *
from cadbank import CACHE,restore,mesh
from u31 import O,vec
from scipy.spatial import ConvexHull
from xc_scan import fcl,Ftr # inherited actual FCL and rig constants
p=Path(__file__).resolve().parent
R0,R1=8.05,14.25
Z0,Z1=161.1,222.5
X0,SQ,W=6.,6.,9.
def box(pt,Q):
 return b.Pos(*pt)*b.Box(*Q)
def cylinder(center,r,wide):
 return b.Pos(*center)*b.Rot(0,90,0)*b.Cylinder(r,wide)
def xzp(poly,y,w):
 chain=b.Wire.make_polygon([(x,y,z)for x,z in poly],close=True)
 return b.Solid.extrude(b.Face(chain),(0,w,0))
def yzp(poly,x,w):
 chain=b.Wire.make_polygon([(x,y,z)for y,z in poly],close=True)
 return b.Solid.extrude(b.Face(chain),(w,0,0))
def rails(n,pitch):
 rows=json.loads((p/'u31.json').read_text())
 RR,stroke=rows['radii'],rows['size_stroke']; results={}
 for i,(base,R,d,y,w,th) in enumerate([('inlet',RR[0],stroke[0],15,6,0.),('outlet',RR[1],stroke[1],4,6,pitch)]):
  if i==0:
   tht=np.r_[np.arange(-32,-24,.25),np.arange(-24,25.001,.25)]
   rad=np.r_[np.interp(np.arange(-32,-24,.25),[-32,-24],[9.0,0.])+R,np.full(197,R)]
  else:
   tht=np.arange(1,43.001,.25);rad=np.full(len(tht),R)
  c=O+(d*vec((.5 if i==0 else 22)+th)if n=='Nectar' else 0)
  I=c+rad[:,None]*vec(tht+th)
  E=c+(rad+6)[:,None]*vec(tht+th)
  for s in (-1,1):
   R1=xzp(np.vstack([I,E[::-1]]),s*y-w if s<0 else y,w)
   assert R1.is_valid and len(R1.solids())==1
   name=f'{base}_{s}';R1.label=name;results[name]=R1
 return results
def pulse(o,r,wr,z):
 u=np.linspace(0,2*np.pi,361,endpoint=False)
 h=np.vstack([np.c_[o+r*np.cos(u),z[0]+r*np.sin(u)],np.c_[wr[0]+wr[1]*np.cos(u),z[1]+wr[1]*np.sin(u)]])
 return h[ConvexHull(h).vertices]
def side(n,s):
 r=balls[n];u=r-SQ;Y0,Y1=s*(u+R0),s*(u+R1)
 idler=b.import_step(str(p/'3418-0006-0008.STEP'))
 pin=b.import_step(str(CACHE/'3417-4008-0016.step'))
 arr=[b.Pos(X0,Y0,Z0)*b.Rot(0,0,-90)*idler,b.Pos(X0,Y1,Z1)*b.Rot(0,90,0)*pin]
 outer=pulse(Y0,R0,(Y1,R1),[Z0,Z1])
 inner=pulse(Y0,R0-3.05,(Y1,R1-3.05),[Z0,Z1])
 belt=yzp(outer,X0-W/2,W).cut(yzp(inner,X0-W/2-.25,W+.5))
 arr.append(belt)
 arr.extend([
  cylinder([X0-1,Y0,Z0],3,23),cylinder([X0+3,Y1,Z1],4.15,26),
  cylinder([X0+11,Y1,Z1],7.1,5.1),
  cylinder([X0+14,Y1,Z1],6.25,4.),
  box([X0,s*(u+3.6),(Z1+Z0)/2],[7,3.,Z1-Z0-27]),
  box([X0+11,s*(u+14),(Z1+Z0)/2],[4,14.,Z1-Z0+12.]),
 ])
 names=['stock_3418_8T_idler','stock_3417_16T_drive','5M_BELT_ENVELOPE_NO_TEETH','6mm_AXLE_ENVELOPE','8REX_AXLE_ENVELOPE','BEARING_ENVELOPE','LOCK_ENVELOPE','BACKER_HYPOTHESIS','SPINE_ENVELOPE_NO_MOUNT']
 for x,k in zip(arr,names):x.label=k+' '+str(s)
 return dict(zip([k+'_'+str(s)for k in names],arr))
def cf(q):
 V,F,m=mesh(q,.15,.6);f=fcl.BVHModel();f.beginModel(len(F),len(V));f.addSubModel(V.astype(float),F);f.endModel()
 return fcl.CollisionObject(f),np.array([V.min(0),V.max(0)])
def retain(name):
 if name.startswith('Y/'):return True
 # C23/H12 moving path and pitch transmitting structure are superseded by U31 rail
 # concept. Keep underlying Rhino, bearing towers, REV drive and yaw deck exact.
 return name.split('/')[1].startswith(('Rhino','Fly','Weight','Hub','Axle','Journal_LRotor','Journal_RRotor','JournalBearing_LRotor','JournalBearing_RRotor','Tower','Foot','Spine','Drive','Can','Output','Motor','Belt','Collar_LRotor','Collar_RRotor','Retain_LRotor','Retain_RRotor','SeatBolt_LRotor','SeatBolt_RRotor','BearingFace_LRotor','BearingFace_RRotor'))
def audit():
 v=base();out={};assets={}
 for n in balls:
  a0={**side(n,-1),**side(n,1)}
  for th in (-20.,0.,20.):
   cand={**a0,**rails(n,th)}
   check=atlas(v,[n],[th],((-90.,-78.,145),(60.,78.,390.)))[n]
   obs=[y for y in check if retain(y[0])]
   red=[(a,k,d)for a,k,_,d in pairs_list({h:cf(q)for h,q in cand.items()},obs,2.)]
   o=cand.copy(); R=o.pop('5M_BELT_ENVELOPE_NO_TEETH_-1');R2=o.pop('5M_BELT_ENVELOPE_NO_TEETH_1')
   rw={k:cf(t)for k,t in o.items()if k.startswith(('inlet_','outlet_'))}
   cassettes=[(nm,th,q,ob)for nm,x in cand.items()if not nm.startswith(('inlet_','outlet_'))for ob,q in [cf(x)]]
   rr=[(k,j,d)for k,j,_,d in pairs_list(rw,cassettes,2.)]
   out[n+str(th)]=dict(retained_parts=len(obs),collisions_retained_exact_mesh=red,collisions_internal=rr)
   if th==0:
    fn=p/('u31_'+n+'_inspection.step')
    b.export_step(b.Compound(list(cand.values())),str(fn))
    assets[n]=fn.stat().st_size
   print(n,th,red,rr,assets,flush=True)
 (p/'u31_cad_audit.json').write_text(json.dumps(out,indent=2)+'\n')
if __name__=='__main__':audit()
