"""P17A isolated stop-only variant; does not overwrite P17 scripts."""
from pathlib import Path
d=Path(__file__).resolve().parent
src=(d.parent/'stock.py').read_text().split('U=b.import_step')[0]
g={'__file__':str(d.parent/'stock.py')};exec(src,g);globals().update(g)
dest=d
A=math.asin(-46.88/82.5);D=45.;R=22+2.975
xb=211.-D*math.cos(A)-R*math.sin(A)
zb=136.-D*math.sin(A)+R*math.cos(A)
print('BACK',xb,zb)
MX=247.;MZ=136.+sqrt(82.5**2-36.**2)
pins=((239.,96.5),(258.,96.5),(258.,80.5))
basearm=smoothbox(41.25,0,1.25,122.5,4,41.5,18)
tab=smoothbox(-22,0,12.,68.,4,20.,6.)
arm=basearm.fuse(tab)
for x in (0.,82.5):
 arm=arm.cut(cut(x,0,7.05),cut(x,-15),cut(x,17.5))
print('arm delta volume mm³',round(arm.volume-basearm.volume,3))
for s,k in ((1,'L'),(-1,'R')):
 pts=[(193,94),(227,74),(264,74),(264,107)]
 if s==-1:pts +=[(272,166),(272,236),(221,236),(210,193)]
 else:pts +=[(260,172),(228,172),(204,193)]
 pts +=[(178,193),(178,170),(193,138)]
 pl=trapezoid(pts,4,4).cut(cut(xb,zb),cut(250.,160.975),cut(211,136.,7.05),*[cut(a,t)for a,t in pins])
 if s==-1:pl=pl.cut(cut(MX,MZ,19.45),*[cut(MX+i,MZ+j,2.2)for i in (-16,16)for j in (-16,16)])
 emit(k+'Foot',mv(pl,T(0,130*s-2,0)))
 bridge=trapezoid([(178.,193.),(178.,172.),(200.,122.),(221.,122.),(260.,153.),(260.,170.),(198.,193.)],3.43,4.).cut(cut(xb,zb),cut(250.,160.975),cut(211.,136.,7.05))
 emit(k+'Bridge',mv(bridge,T(0,173.715*s-3.43/2,0)))
 emit(k+'Arm',mv(arm,T(211.,s*195.,136.)*Y(-deg(A))))
np.savez_compressed(dest/'tail_mesh.npz',**items)
