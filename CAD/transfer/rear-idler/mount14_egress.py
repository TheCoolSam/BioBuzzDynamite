"""I14 power-off egress witnesses after controlled pinion removal. HOLD."""
import mount11 as i
from mount13 import newplate
from mount11 import *
def run():
 i.HX=-95.5;i.LB=(34.,62.)
 raw=i.assembly();raw.pop('Mount/Flat6061');add(raw,'Mount/HeelPlate',newplate(),'plate','#22b7a4')
 p=packed(raw,'I13');F=prep()
 pack=build((170.,i.FACE,i.X0,0.),70.,True);pack['Drive/5M_Belt']['key']='I11Belt0.0';d=packed(pack,'I11')
 sb={n:v for n,v in F.items()if n!='K/RL_bridge'}
 # Keep the fixed bridge in its nominal exact form as a conservative removal witness.
 q=Set({**F,**select(p,['posts']),**{n:v for n,v in d.items()if n in ('Drive/Pulley_Lift','Drive/REX168')}})
 moving={**select(p,['plate']),**select(d,['motor'])}
 tests={
  'stand_down':[(0,-24,-j)for j in np.arange(2.,90.,2.)],
  'up_25':[(0,-24,j)for j in np.arange(2.,26.,2.)],
  'to_rear':[(j,-24,0)for j in np.arange(-2.,-124.,-2.)],
  'to_front':[(j,-24,0)for j in np.arange(2.,104.,2.)],
 }
 out={}
 for k,v in tests.items():
  history=[]
  for shift in v:
   g=Set(tr(moving,T(*shift))).cross(q,.015)
   history.append(dict(delta=shift,**g))
   if g['flags']:
    print(k,'BLOCKED',shift,g['nearest_pair'],g['flags'][:3],flush=True)
    break
  if not history[-1]['flags']:print(k,'nominally clear',len(history),min(h['nearest_mm']for h in history),flush=True)
  out[k]=history
  report(HERE/'evidence/mount14-egress.json',dict(paths=out,scope='Two rigid parts together on a sampled path after manual power-off pinion removal and 24 mm inboard retraction. No wiring, gripping envelope or instrumented bench test. Existing bridge retained as a conservative body. HOLD.'))
if __name__=='__main__':run()
