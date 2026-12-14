"""Stock-driven belt short variant: continuation screen using conservative hard pack envelopes."""
from u31_cad import *
def drive(n,x,z,bare=False):
 r=balls[n];y=r-SQ+14.25
 o={'common_8REX':qa(x,0,z,4.1,2*(y+20),axis=1)}
 if not bare:
  # Two exact family constraints, not a vendor solid placement. Bevels use 20mm crossing axis to back face.
  for s in (-1,1):
   o['axle'+str(s)]=qa((x+X0)/2,s*y,z,4.15,X0-x+5.)
   o['bevel_forward'+str(s)]=qa(x+13,s*y,z,10.7,14.)
   o['bevel_spreader'+str(s)]=qa(x,s*(y+13),z,10.7,14.,axis=1)
   o['bearing_outer'+str(s)]=qa(x,s*(y+25.),z,8.,7.,axis=1)
   o['bearing_intermediate'+str(s)]=qa((x+X0)/2+5.,s*y,z,7.,7.)
 return o
def audit():
 v=base();data=[]
 for x in range(-80,-45,2):
  q={}
  for n in balls:
   r=balls[n];obs=atlas(v,[n],[-20.,0.,20.],((-90.,-95.,200),(35,95.,245.)))[n]
   h=[x for x in obs if retain(x[0])]
   for a in (-20.,0.,20.):
    cvs=[(k,a,B,g)for k,t in rails(n,a).items()for g,B in [cf(t)]]
    z=[(k,j,d)for k,j,_,d in pairs_list(drive(n,x,Z1),h+cvs,2.)]
    q[(n,a)]=z
  data.append([x,[len(q[k])for k in q],{str(k):z for k,z in q.items()}])
  print(x,data[-1][1],{j for z in q.values()for k,j,d in z},flush=True)
 (p/'u31_drive.json').write_text(json.dumps(data,indent=1)+'\n')
if __name__=='__main__':audit()
