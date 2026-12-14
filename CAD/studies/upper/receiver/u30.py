"""Stock 8T lower/16T upper variant. Exact part fixture meshes, bounded hardened envelopes."""
from tracks import *
from xc_scan import coords,scene
from cadbank import restore,mat,mv,T,Yrot
from scipy.spatial import ConvexHull
def candidate(n,s,x=6.,z0=162.,z1=283.,sq=5.75,drive=0,axlen=26.):
 r=balls[n];y=r-sq
 R0,R1,Rb0,Rb1=8.05,14.25,7.547,13.98
 Y0,Y1=s*(y+R0),s*(y+R1)
 w,h=9,z1-z0
 q=dict(lower_pulley=qa(x,Y0,z0,Rb0,12),upper_pulley=qa(x,Y1,z1,Rb1,12),
        lower_belt_wrap=qa(x,Y0,z0,R0,9),upper_belt_wrap=qa(x,Y1,z1,R1,9),
        lower_shaft=qa(x-1.,Y0,z0,3.2,23.),upper_shaft=qa(x+3.,Y1,z1,4.15,axlen),
        upper_brg=qa(x+11,Y1,z1,7.1,5.1),upper_lock=qa(x+14,Y1,z1,6.25,4.),
        lower_wall=qb(x+11,Y0,z0+8.,4.,18.,31.),
        upper_wall=qb(x+11,Y1,z1-8.,4.,18.,31.),
        in_belt=qb(x,s*(y+1.1),(z0+z1)/2,9,2.2,h),
        backer=qb(x,s*(y+4.2),(z0+z1)/2,7,4.,h-20.),
        spine=qb(x+11,s*(y+14),(z0+z1)/2,4.,14,h))
 # Approximate outward return contact with 10 mm long envelopes every 8mm.
 # Increased thickness pads x/z and conservatively spans exact tangent ray.
 for i,Z in enumerate(np.linspace(z0,z1,1+math.ceil(h/8))):
  Y=s*(y+2*(R0+(R1-R0)*(Z-z0)/h))
  q['seal'+str(i)]=qb(x,Y,Z,9,3.6,11.)
 if drive:
  q['bevelAxle']=qa((drive+x)/2,Y1,z1,4.15,abs(drive-x)+5.)
  q['bevelCrown']=qa(drive,Y1,z1,11.5,16,axis=1)
  q['bevelPinion']=qa(drive+13,Y1,z1,9.5,13.)
 return q
def checkpath(x,zo,z1,sq):
 out={}
 for name,r in balls.items():
  a=feed_paths(name);xx=a[:,0];zz=a[:,1];R0,R1=8.05,14.25
  u=np.where(zz<zo,np.hypot(r-sq+2+R0,zz-zo)-R0,np.where(zz>z1,np.hypot(r-sq+2+R1,zz-z1)-R1,r-sq+2))+.2
  j=r-SAG[name]-np.hypot(np.maximum(0,abs(xx-x)-4.5+.25),u)
  i=j.argmin()
  out[name]=[float(j[i]),a[i].tolist()]
 return out
if __name__=='__main__':
 v=base(); obs=atlas(v,list(balls),list(np.arange(-20,20.01,2)),((-90.,-90.,145.),(75.,90.,320.)))
 oo=[]
 for x,z,z1,sq in itertools.product((2.,4.,6.,8.,10.),(161.1,162.5,164.),(280.,282.5,285.),(5.5,6.)):
  ck=checkpath(x,z,z1,sq)
  if min(d[0]for d in ck.values())<1.5:continue
  for drv in (0.,-52.,-60.,-68.):
   cs=[]
   for n in balls:
    for s in (-1,1):
     cs.extend([[n,s,tag,part,a,float(d)]for tag,part,a,d in pairs_list(candidate(n,s,x,z,z1,sq,drv),obs[n],2)])
   oo.append(dict(geometry=[x,z,z1,sq,drv],coverage=ck,clashes=cs))
 def rank(p):return (sum('Gray' not in c[3]and c[-1]<0 for c in p['clashes']),sum('Gray'not in c[3] for c in p['clashes']),len(p['clashes']))
 import collections
 for v in (0.,-52.,-60.,-68.):
  q=min([r for r in oo if r['geometry'][-1]==v],key=rank)
  print(v,len(oo),q['geometry'],q['coverage'],rank(q),collections.Counter((c[2],c[3])for c in q['clashes'] if 'Gray' not in c[3]),flush=True)
 Path('u30.json').write_text(json.dumps(oo,indent=1)+'\n')
