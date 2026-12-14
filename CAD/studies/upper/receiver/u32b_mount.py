"""U32 early cassette support stop-bracket prototype. Diagnostic designs only."""
from u31_cad import *
from u31_arc import B
def bracket(s,postX=19.0,faceZ=220.):
 # Mount attaches on inside flat side of the existing tower close to leading edge
 # above the upper end of the front-foot gusset. Mating tower fasteners intentionally not cut.
 xy=[(16.25,176.5),(21.75,176.5),(21.75,201.),(44.,199.),(44.,221.),(29.,221.),(22.,211.25),(16.25,218.)]
 return xzp(xy,70.0*s-5.999 if s<0 else 70.,5.999)
def shaft(s,z,span=(51.,72.)):
 mid=sum(span)/2;L=span[1]-span[0]
 return b.Pos(19.0,s*mid,z)*b.Rot(90,0,0)*b.Cylinder(3.,L)
def holes(zs=((27,205),(38,209)),s=1):
 # Six millimeter total tool spec envelope up to bare interior at y>76, not proof of preload.
 return {f'fastener{z}':qa(x,s*77,z,2.2,8.,axis=1)for x,z in zs}, {f'hex{z}':qa(x,s*105.,z,3.5,49.5,axis=1)for x,z in zs}
def shoe(n,s,z):
 r=balls[n];y=r-SQ+14.25
 # Moving keeper anchored to cassette outboard, Pollen/narrow setting retains 6 mm
 # sliding-rod axial engagement even though the ball corridor forbids a deeper fixed rod.
 pc=box((19.0,s*(y+2.5),z),(10.,10.,11.))
 wy=54. if n=='Pollen' else 64.414
 st=box((19.0,s*((y+2.5+wy)/2),z),(8.,abs(wy-y-2.5)+4.,8.))
 band=box((19.0,s*wy,z),(11.,7.,11.))
 part=pc.fuse(st,band)
 rod=b.Pos(19.0,s*56.,z)*b.Rot(90,0,0)*b.Cylinder(3.12,43.)
 assert len(part.solids())==1
 return part.cut(rod)
def fcd(q):
 return {n:cf(x)for n,x in q.items()}
def audit():
 v=base();res={}
 for n in balls:
  baseC={**side(n,-1),**side(n,1)}
  targets={k:cf(x)for k,x in baseC.items()if not k.startswith(('SPINE_ENVELOPE','BACKER_HYPOTHESIS'))}
  dep=[(j,0,B,g)for j,(g,B)in targets.items()]
  ff=atlas(v,[n],[-20.,0.,20.],((-80,-100,151),(70,100,280)))[n];ff=[f for f in ff if retain(f[0])]
  for s in(-1,1):
   stat={'bracket':bracket(s),'rod1':shaft(s,184.),'rod2':shaft(s,199.)}
   slide={'shoe1':shoe(n,s,184.),'shoe2':shoe(n,s,199.)}
   hl,access=holes(s=s)
   z=list(pairs_list(fcd({**stat,**slide}),ff+dep,1.5))
   d=list(pairs_list(access,ff,2.0))
   ht=list(pairs_list(hl,ff,1.0))
   row=[n,s,z,d,ht];res[str((n,s))]=row
   print(row,flush=True)
 (p/'u32b_mount.json').write_text(json.dumps(res,indent=1)+'\n')
if __name__=='__main__':audit()
