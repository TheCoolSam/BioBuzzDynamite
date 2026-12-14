"""Flat drive packaging alternative: 24T/20T positive spur row using the same diagonal station shafts.
Stock MOD 0.8 tooth counts from goBILDA 2303-4008-0024 and 2303-4008-0020.
No manufacturing recommendation. Thickness reserve/envelope, not actual tooth or hardware tolerance.
"""
from direct33 import *
N=np.array([0.,math.sin(math.radians(68.)),math.cos(math.radians(68.))])
M=np.array([0.,math.cos(math.radians(68.)),-math.sin(math.radians(68.))])
SC=[246.,212.,178.,144.,110.,76.,42.]
C=17.6 # (24+20)*0.8/2
OP=math.sqrt(C*C-17.*17.)
def run():
 out={}
 v=updated(base())
 for tag,r in RADII.items():
  ss=scene(v,tag);q=atlas({n:g for n,g in ss.items() if n.startswith(('K/','Y/','P/'))},[-48.,-100.,-3.],[290.,100.,198.])
  o=[]
  for gear_a,side in itertools.product((32.,34.,36.,38.,40.),(-1.,1.)):
   dz=r+7.
   sweep=[]
   for s in (-1,1):
    axis=M*s
    b0=np.array([0,0,dz])+s*(r+16-7.2)*N+gear_a*axis
    gs=[]
    for x in SC:
     g=cyl(b0+[x,0,0],axis,10.8,13.)
     gs.append(('drive',x,score(g,q),g))
    for x,y in zip(SC,SC[1:]):
     c=b0+[.5*(x+y),0,0]+side*s*OP*N
     g=cyl(c,axis,9.2,13.)
     gs.append(('idler',.5*(x+y),score(g,q),g))
    # Distances here exclude intended tooth overlap between meshing neighbors.
    for a,x,dd,g in gs:
     sweep.append([a,x,s,dd])
   worst=min(sweep,key=lambda r:r[3]);o.append(dict(gear_axial_land=gear_a,idler_branch=side,worst=worst))
  print(tag,o,flush=True);out[tag]=o
 report(str(D/'gear_flat34.json'),dict(axle_pitch=34.,driver=24,idler=20,m=.8,spacing=C,idler_normal_offset=OP,cases=out))
if __name__=='__main__':run()
