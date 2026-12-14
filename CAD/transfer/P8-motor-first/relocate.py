"""P8 seat-package trade: rotate the real pack bounding envelope vertical, then test paired local drive.
No mount/strap/cables yet. Report conservative packaging only.
"""
from rear_pack_removed import *
from route import *
from math import hypot
def run():
 v=updated(base())
 d={}
 for label,s,p,y in [('P0','Pollen',-20,0),('P+','Pollen',-20,145),('P-','Pollen',-20,-145),
                      ('N0','Nectar',20,0),('N+','Nectar',20,145),('N-','Nectar',20,-145)]:
  rows=atlas(scene(v,s,pitch=p,yaw=y),[-149,-165,0],[16,165,264])
  d[label]=[(n,b,g)for n,b,g in rows if not n.startswith(('K/Pack','K/Strap','K/Shoe','K/Cable'))]
 L=vertices(np.array([[-45.25,-11.5,-90.5],[45.25,11.5,56.75]]))
 ready=[]
 for tx,ty,floor,zrot in product((-133.,-125.,-117.,-109.,-101.),(-86.,-70.,-54.,-38.,0.,38.,54.,70.,86.),(41.,49.,57.,65.),(0.,90.)):
  t=T(tx,ty,floor+90.5)@Z(zrot);B=bb(points(L,t))
  if B[0,0]<-146 or B[1,0]>-51 or max(abs(B[:,1]))>130:continue
  gap=min((sep(B,q),key,n)for key,r in d.items()for n,q,_ in r)
  if gap[0]>=2.:ready.append((t.tolist(),B,gap))
 rr=json.loads((D/'rear_pack_removed.json').read_text())['orientations'];sol=[]
 for name,sgn in [('parallelY+',1),('parallelY-',-1)]:
  for c in rr[name]['top']:
   x,y,z=c['face_XYZ'];planes=y+sgn*18.;lo=np.array([x,planes,z]);hi=np.array([-39.5,planes,37.]);pad=np.array([14.415,4.5,14.415])
   q=[[np.minimum(k,j)-pad,np.maximum(k,j)+pad]for k,j in zip(np.linspace(lo,hi,32)[:-1],np.linspace(lo,hi,32)[1:])]
   Q=np.array(q)
   geom=list(c['bounds']) # validated as combined axis-aligned motor and block.
   nom=sorted((sep(b,A),mode,n)for mode,r in d.items() for n,b,_ in r for A in Q)[0]
   for t,b,pg in ready:
    bto_motor=sep(b,np.array(geom));bto_belt=min(sep(b,A)for A in Q)
    if min(bto_belt,bto_motor,nom[0])<2.0:continue
    sol.append(dict(motor=c,pack_T=t,pack_bounds=b,pack_known_fixtures_min=pg,pack_to_drive_mm=min(bto_motor,bto_belt),
                    belt_existing_bounds=nom,belt_plane=planes,nominal_pitch_length=80+2*hypot(x+39.5,z-37.)))
 report(D/'relocation.json',dict(vertical_pack_positive_cases=len(ready),pair_positive_cases=len(sol),shortlist=sol[:10],
                            limitations=['New anchor strap containment and cable are not yet modeled','No drive-shaft extension check, reversibility test or plate load check','All distances are conservative box lower bounds at six discrete poses']))
 print('pack locations',len(ready),'combined pairs',len(sol),flush=True)
 for row in sol[:4]:print(row['motor']['face_XYZ'],row['pack_bounds'],row['belt_existing_bounds'],row['pack_to_drive_mm'],row['nominal_pitch_length'],flush=True)
if __name__=='__main__':run()
