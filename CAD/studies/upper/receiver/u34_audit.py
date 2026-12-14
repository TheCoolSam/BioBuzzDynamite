"""Integrated compact bracket cross check without machine release."""
from u34_final_bracket import *
import u31_cad as U
def audit():
 U.Z1=S.stockz(180);v=base();r={}
 for n in balls:
  m={**U.side(n,-1),**U.side(n,1)}
  m={k:q for k,q in m.items()if not k.startswith(('SPINE_ENVELOPE','BACKER_HYPOTHESIS'))}
  d={k:cf(q)for k,q in m.items()}
  for t in (-20.,0.,20.):
   f=[a for a in atlas(v,[n],[t],((-85.,-105.,150.),(75.,105.,365.)))[n] if retain(a[0])]
   p0=[(k,t,B,g)for k,(g,B)in d.items()]
   p1=[(k,t,B,g)for k,Q in rails(n,t).items()for g,B in [cf(Q)]]
   o={}
   for s in (-1,1):
    a={'drilled_mirror':outline(s),'rod1':shaft(s,184),'rod2':shaft(s,198),'shoe1':shoe(n,s,184),'shoe2':shoe(n,s,198)}
    b={kind+f'_{x}_{z}':v for x,z in H for kind,v in [('hex',qa(x,s*107.2,z,3.5,52.)),('head',qa(x,s*81.5,z,4.,4.))]}
    z=list(pairs_list({k:cf(t)for k,t in a.items()},p0+p1+f,2))
    z=[(k,j,d)for k,j,_,d in z if not(k=='drilled_mirror'and j in ('H/Tower_L','H/Spine'))]
    t1=[(k,j,d)for k,j,_,d in pairs_list(b,p0+p1+f,2)]
    t1=[(k,j,d)for k,j,d in t1 if not(k.startswith('head_')and j in ('H/Tower_L','H/Spine'))]
    o[s]=[z,t1]
   r[str((n,t))]=o
   print(n,t,o,flush=True)
 (Path(__file__).resolve().parent/'u34_audit.json').write_text(json.dumps(r,indent=1)+'\n')
if __name__=='__main__':audit()
