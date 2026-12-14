from pair_util57 import *
U=Path(__file__).parent
def val(q,r,route,rr):
 s=cP(r,q,route,rr)
 core=[]
 for side in q.values():
  R=route-side['at'];a=side['axis'];u=R@a;rho=np.linalg.norm(R-u[:,None]*a,axis=1)
  core.append(np.hypot(np.maximum(0,rho-(6 if rr==16 else 9)),np.maximum(0,abs(u)-8))-r)
 d=np.min(core,axis=0);return np.where(d>=2,s,-100),d
out={}
for tag,r in RADII.items():
 capture=(212.5,16.) if tag=='Pollen' else (207.5,7.)
 z=np.arange(147.,capture[0]+.001,.025);s0=169.;Q0=alter(0,s0,r,90,0,16.,7.2)
 m=[]
 for twoX,twoZ,TH,phi,mid in itertools.product((4.,5.,6.,7.,8.),(196.,197.,198.,199.,200.),(112.,114.,116.,118.,120.,122.),(42.,43.5,45.),(4.,8.)):
  X=np.interp(z,[147.,170.,188.,201.,capture[0]],[0.,0.,0.,mid,capture[1]])
  route=np.column_stack((X,np.zeros(len(X)),z))
  pp,dp=val(Q0,r,route,16.);Q1=alter(twoX,twoZ,r,TH,phi,24.,8.0)
  nn,dn=val(Q1,r,route,24.)
  in2=np.where(nn>=1.5)[0];shared=np.where((pp>=1.5)&(nn>=1.5))[0]
  if not len(in2) or in2[-1]<len(z)-1 or len(shared)<61:continue
  G0=[a for v in Q0.values()for k,a in v.items()if k in ('wheel','axle','brg')]
  G1=[a for v in Q1.values()for k,a in v.items()if k in ('wheel','axle','brg')]
  if clash(G0,G1) or any(a[1][0,2]<152.5 for a in G1):continue
  d=scene(v,tag);q=atlas({n:g for n,g in d.items()if stock_parts(n)},[-101,-117,150],[101,117,281])
  ll=min(score(a,q)for a in G1)
  if ll[0]<2:continue
  jjJ=np.flatnonzero(nn>=1.5);jc=np.min(dn[jjJ]);ph=np.hypot(X-90.,z-248.)
  # until initial capture, allow up to 4 mm intentional Rhino tread compression only.
  if np.max(48+r-ph)>4:continue
  m.append(dict(first=[0.,s0,90.,0.,16.],second=[twoX,twoZ,TH,phi,24.],guide_x_at_Z201=mid,overlap=float(z[shared[-1]]-z[shared[0]]),minimum_core=jc,hard_fixture=ll,front_end_compression=float((48+r-ph)[-1])))
 m.sort(key=lambda k:-min(k['overlap'],k['minimum_core'],k['hard_fixture'][0]))
 out[tag]=m
 print(tag,len(m),m[:6],flush=True)
(U/'shared60.json').write_text(json.dumps(out,indent=2))
