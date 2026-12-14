"""3x48 concept. Real H12B/Deck fixtures. Includes gears, bearing cartridges and retaining collar envelopes.
All dimensions are external upper bounds for the rotating stock at an undeformed state. Both sides mirrored in Y.
"""
from xc_scan import *
def bank48(x=8.,y=48.56,z0=182.,side=1,step=50.,count=3,r=24.,stubs=(-19,33),offset=0.,drive=1):
 out={}
 z1=z0+(count-1)*step
 for i in range(count):
  z=z0+i*step;Y0=side*y
  def a(n,D,x0,x1,dz=0):
   out[n+str(i)]=qa(x+drive*(x0+x1)/2,Y0,z+dz,D,x1-x0)
  a('T',r,-8,8);a('A',4.1,*stubs);a('R',6.2,-15.7,-15);a('F',10.1,23.5,33)
  a('G',12.1,15,23.5)
  if i:
   a('I',15.1,15,23.5,-step/2.);a('D',4.,9,28,-step/2.)
 for k,d in [('fore',11.),('aft',-11.)]:
  out[k]=qb(x+d,side*(y+3.),(z0+z1)/2,4.,24.,z1-z0+19.)
 return out
def main():
 v=base();angles=list(np.arange(-20.,20.01,4.));fixtures=atlas(v,list(RADII),angles,((-70.,-95.,140.),(66.,95.,330.)))
 answers={}
 for x in [-4.,0.,4.,8.,12.,16.]:
  rec={}
  for name,r in RADII.items():
   for s in [-1,1]:
    q=bank48(x,r+24-10.75,side=s)
    for tag,n,a,d in pairs_list(q,fixtures[name],1.5):
     l=rec.setdefault(n,{}).setdefault(tag,[]);l.append([name,a,d])
  answers[str(x)]=rec
  print(x,len(rec),{n:','.join(q.keys())for n,q in rec.items()if not n.startswith('H/Gray')and not n.endswith('_-1')},flush=True)
 report('cross48.json',answers)
if __name__=='__main__':main()

