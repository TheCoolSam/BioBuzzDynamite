"""Delete the tall L2 detour: check direct pickup-to-diagonal floor transfer."""
from route29 import *
def check():
 v=base();res={}
 for size,r in RADII.items():
  d=scene(v,size)
  # The distributed pickup current P12/J211 geometry remains. P17 L1/L2 overlay
  # is intentionally not part of the simple direct-to-diagonal concept.
  q=atlas({n:g for n,g in d.items() if n.startswith(('K/','Y/','P/'))},[214.,-100.,-5.],[311.,100.,155.])
  z0=r+7.;samples={}
  th=INTAKE0 if size=='Pollen'else INTAKEN
  x0,y0,zi=bank(th)
  # The floor capture and a small toe. This reports desired ball path and no
  # toe manufacture. x282→260 gains ~7mm under the already powered intake.
  xx=np.arange(303.,217.,-.1)
  zz=r+7.*np.clip((282.-xx)/22.,0.,1.)
  pts=np.column_stack((xx,np.zeros(len(xx)),zz))
  hole=.442 if size=='Pollen'else .713
  before=[]
  for ytol in (-1.,0.,1.):
   # One central 48x16 Gecko; physical shaft-width and port holes accounted
   # same as the diagonal contact calculation. Radius envelope only.
   rel=pts-[x0,-ytol,zi];eff=np.sqrt(np.maximum(0,(r-hole)**2-np.maximum(0,abs(rel[:,1])-7.8)**2))
   radial=np.hypot(rel[:,0],rel[:,2]);before.append(eff+23.5-radial-.4)
  intake=np.min(before,axis=0)
  for x in np.arange(237.,263.,1.):
   for slant in (55.,58.,60.,62.,64.,66.,68.,70.):
    for sq in (6.8,7.2):
     P=spatial(x,z0,0.,0.,slant,r,squeeze=sq,armspan=21.)
     minhard=min((score(e,q),sn,k)for sn,dd in P.items()for k,e in dd.items()if k not in ('at','axis'))
     H=cov(r,pts,P,hole)
     idx=np.flatnonzero(np.minimum(H,intake)>=1.5)
     if len(idx)and minhard[0][0]>=2.:
      samples[(float(x),slant,sq)]=dict(common=xx[idx[[0,-1]]].round(3).tolist(),travel=float(xx[idx[0]]-xx[idx[-1]]),hard=minhard)
  # At X303 path sweeps mechanism that is meant to touch, so only separate rigid
  # frame fixture components from the wheel/shell contact models.
  pz=pts[(pts[:,0]>=249.)&(pts[:,0]<=281.)]
  hard=[(n,b,gg)for n,b,gg in q if 'Gecko'not in n and 'Vector'not in n]
  ct=test_ball(pz,r,hard)
  z=[(A,B) for A,B in samples.items()];z.sort(key=lambda a:-a[1]['travel'])
  rr=sorted((x,a,s,w)for (x,a,s),w in samples.items() if any(abs((x-42)%34-d)<.01 for d in (0,34)) )
  print(size,'common direct entry options',len(z),'top',z[:5],'share 42+34*n datum',rr[:5], 'rigid ball hit',ct[:5],flush=True)
  res[size]=dict(ups=z,share=rr,hard_existing_hits=ct,tire_axis=[x0,y0,zi])
 report(str(D/'low_entry31.json'),res)
if __name__=='__main__':check()
