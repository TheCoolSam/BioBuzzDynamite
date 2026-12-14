"""I13 candidate. Check inboard access and a separated motor module after loosening pinion. HOLD."""
import mount11 as i
from mount11 import *
def newplate():
 old=i.buildplate()
 heel=boundsbox([i.HX-6,i.FACE,i.Z0-21],[i.X0-17,i.FACE+i.TH,i.Z0+21])
 q=old.fuse(heel).clean()
 for z in i.LB:q=q.cut(i.hole(i.HX,z,i.FACE-1.))
 assert q.is_valid and len(q.solids())==1
 return q.clean()
def run(x,span):
 i.HX=x;i.LB=(48-span,48+span)
 w=i.assembly();w.pop('Mount/Flat6061')
 add(w,'Mount/HeelPlate',newplate(),'plate','#27bdb1')
 p=packed(w,'I13');F=prep();fm=build((170.,i.FACE,i.X0,0.),70.,True);fm['Drive/5M_Belt']['key']='I11Belt0.0';d=packed(fm,'I11')
 f={n:q for n,q in F.items()if n!='K/RL_bridge'}
 o={}
 fmount=Set(f)
 for k in ('posts','plate','bracebolts'):
  test=Set(select(p,[k])).cross(fmount,.01)
  print('FIXED',k,test,flush=True);o[k]=test
 # Fixed square posts remain installed. For routine motor removal the driver enters from inboard.
 # The drive wheel and launcher remain installed. A separate set-screw access test is required.
 r={};arc={}
 for z in i.LB:
  add(r,'Tool/Inboard'+str(z),hole(x,z,i.FACE-112.,3.8,108.),'tools')
  add(arc,'Tool/Outer'+str(z),hole(x,z,i.FACE+i.TH+32.+i.TH+4.,3.8,85.),'tools')
 tt=packed(r,'I13');aa=packed(arc,'I13')
 o['inner_tool']=detail(tt,{**f,**d},.01);o['outer_tool']=detail(aa,{**f,**d},.01)
 # Unbelted, pinion disengaged; grip is represented only by the component's envelope.
 # Test direction carefully: front is +X, shaft forward side is +Y, motor withdraws inboard in -Y.
 fixed={**f,**select(p,['posts']),**{n:v for n,v in d.items()if n in ('Drive/Pulley_Lift','Drive/REX168')}}
 Q=Set(fixed);moving={**select(p,['plate']),**select(d,['motor'])};scores=[]
 for y in (1.,2.,4.,6.,8.,10.,12.,16.,20.,24.,30.,36.,42.):
  m=tr(moving,T(0.,-y,0.))
  test=Set(m).cross(Q,.01)
  scores.append(dict(inboard_retraction_mm=y,**test))
  print('PULL',y,test['nearest_mm'],test['nearest_pair'],test['flags'],flush=True)
 o['retraction']=scores
 # Grounding stays, but the far side screws are inaccessible with the wheel installed.
 o['scope']='Candidate must be installed before drive wheel. Unbelted partial retraction checks with fixed structure, not full removal from robot. No motor bolt stack, no slot extremes for changed heel, no dynamically released testing. HOLD.'
 report(HERE/'evidence/mount13.json',o)
 picture({**p,**d,**{n:v for n,v in F.items()if n in ('K/RL_bridge','K/RL_barrel','K/RL_inpost2','K/RL_inpost3','K/RL_axle','J/Backstop')}},'I13-inboard-motor-dark.png','I13   /   Service from the inboard side','Flat aluminum motor plate, two stock square beams    •    HOLD',eye=(-1.25,1.25,.96),focus=(-60,56,42),span=219.)
if __name__=='__main__':
 import sys
 run(float(sys.argv[1]),float(sys.argv[2]))
