"""Optional 180-mm OEM shorter loop: length and six no-tooth fits. No purchase or release."""
import scipy.optimize as so
from u32b_mount import *
import u31_cad as U
from u31 import hard,B
def stockz(length):
 r,R=40/(2*math.pi),80/(2*math.pi);d=R-r
 def L(z):
  Di=math.hypot(z,d)
  return 2*math.sqrt(Di*Di-d*d)+math.pi*(r+R)+2*d*math.asin(d/Di)
 return U.Z0+so.brentq(lambda v:L(v)-length,30,100)
def act():
 U.Z1=stockz(180)
 trial=json.loads((p/'u31.json').read_text())
 print('OEM 180 mm closed-loop ideal drive center',U.Z1,flush=True)
 out={}
 v=base()
 for n,(r,sag) in B.items():
  X=hard((n,r,sag),trial['radii'],trial['size_stroke'],6.,U.Z1)
  print('entry with shorter head',n,{k:y['match']for k,y in X.items()},flush=True)
  a0={**U.side(n,-1),**U.side(n,1)}
  armed={x:q for x,q in a0.items()if not x.startswith(('SPINE_ENVELOPE','BACKER_HYPOTHESIS'))}
  for th in (-20.,0.,20.):
   ca={**armed,**rails(n,th)}
   FF=[q for q in atlas(v,[n],[th],((-90,-92,145),(75,92,370)))[n]if retain(q[0])]
   rt={}
   for s in (-1,1):
    u=[(k,th,B,g)for k,t in ca.items()for g,B in [cf(t)]]
    sat={'bracket':bracket(s),'rod1':shaft(s,184.),'rod2':shaft(s,198.),'shoe1':shoe(n,s,184.),'shoe2':shoe(n,s,198.)}
    rt[s]=list(pairs_list({k:cf(t)for k,t in sat.items()},u+FF,2.))
    rt[s]=[r for r in rt[s]if not(r[0]=='bracket' and r[1] in ('H/Tower_L','H/Spine'))]
   out[str((n,th))]=rt
   print(n,th,rt,flush=True)
 (p/'u33_180.json').write_text(json.dumps(out,indent=1)+'\n')
if __name__=='__main__':act()
