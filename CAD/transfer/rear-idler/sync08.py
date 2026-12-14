"""Corrected 10T indexing. Both rising 05B legs on Y±50. 46 pitches, five angular links per half turn. HOLD."""
from lift07 import *
from lift07 import carrier as carrier07
def carrier():
 # 2802 button-head origin is the dome face. 2800 socket-head origin is the tip.
 d=carrier07()
 for n,k in d.items():
  if k['unit']!='tabfix':continue
  y=int(n.split('Tab')[1])
  t=T(B0-.74,y,41.)@Yrot(90.)@X(180.)@T(0,0,2.2)
  k.update(T=t,s=mv(k['master'],t))
  a,m=box(k['s'])
  assert abs(a[0]-(B0-.74-2.2))<1.e-5 and abs(m[0]-(B0-.74+8.))<1.e-5
 return d
def move_chain(z,link=False):
 dx,ang=phase(z);u=(z+4.)%8.-4.;a=asin(u/PITCH)
 shift=int(round((z-u)/8.))
 assert abs(u+8*shift-z)<1e-9
 path=[]
 for i in range(18):path.append([LX+PITCH*cos(a),LZ+u+8*i])
 for i in range(5):path.append([LX+PITCH*cos(a+i*pi/5),HZ+PITCH*sin(a+i*pi/5)])
 for i in range(18):path.append([LX-PITCH*cos(a),HZ-u-8*i])
 for i in range(5):path.append([LX+PITCH*cos(a+pi+i*pi/5),LZ+PITCH*sin(a+pi+i*pi/5)])
 p=np.asarray(path);v=np.roll(p,-1,axis=0)-p
 assert abs(np.linalg.norm(v,axis=1)-8.).max()<1.e-8
 centers=p+.5*v
 assert np.linalg.norm(centers[shift]-[GX+dx,41+z])<1.e-8
 q={}
 for h in [-1,1]:
  for i,((x,Z0),(vx,vz))in enumerate(zip(centers,v)):
   k='outer'if (i-shift)%2==0 else 'inner'
   if i==shift:
    if not link:continue
    k='grid'
   t=T(x,h*LY,Z0)@Yrot(degrees(math.atan2(vz,-vx)))
   loadcomp(q,f'05B/{h}/{i:02}',t,k,'3308-0008-0003' if k=='grid'else None)
  # For +Y the actual teeth are 4 mm INBOARD of the OEM bounding center. Mirror the other hub outward.
  for zz in [37.,181.]:
   t=T(LX,h*(LY+4.),zz)@Yrot(-ang)@X(-90.*h)@T(-37.81052,-17.00513,-34.72869)
   loadcomp(q,f'Sprocket/{h}/{int(zz)}',t,'10T','3307-4008-0010','wheel','#607b95')
 return q
def carrier08(z=0.):
 dx,a=phase(z);t=T(dx,0,z)
 d=carrier()
 return {n:dict(**{**q,'T':t@q['T'],'s':mv(q['s'],t)})for n,q in d.items()}
def diag():
 d=carrier();p=move_chain(0.)
 print('shaft motion',[(z,phase(z))for z in [0.,3.,4.,5.,8.,12.,135.]],flush=True)
 k=chain_masters()
 for s in ['grid','inner','outer','10T']:
  for i,a in enumerate(k[s].solids()):
   print(s,i,[p for p in cylinders(a,1.)if p[1]<5.][:12],flush=True)
 j=packed(d,'I08');g=packed(p,'I08');out={}
 def chk(n,u,v,tol=.015):
  r=Set(u).cross(Set(v),tol);out[n]=r
  print(n,r['nearest_mm'],r['nearest_pair'],len(r['flags']),r['flags'][:5],flush=True);report(HERE/'evidence/engage08B.json',out)
 chk('moving_vs_sprockets',j,select(g,['wheel']))
 chk('moving_except_grid_vs_links',select(j,['fork','beam','forkfix','tabfix']),select(g,['chain']))
 chk('wheel_vs_links',select(g,['wheel']),select(g,['chain']))
 chk('tabfix_vs_grid',select(j,['tabfix']),select(j,['grid']))
 chk('grid_vs_adjacent',select(j,['grid']),select(g,['chain']))
 w={**d,**p};q={}
 for l,r in [('Lift/Grid1','05B/1/01'),('Lift/Grid1','05B/1/45'),('Lift/Grid1','Lift/Tab42'),('Lift/Grid1','Sprocket/1/37'),('05B/1/45','Sprocket/1/37'),('05B/1/43','Sprocket/1/37')]:
  m,n=w[l]['s'],w[r]['s']
  dis=m.distance_to(n);cp=common(m,n)if dis<1.e-4 else 0.
  print('native',l,r,dis,cp,flush=True);q[l+' ↔ '+r]=[dis,cp];out['native']=q;report(HERE/'evidence/engage08B.json',out)
if __name__=='__main__':diag()

