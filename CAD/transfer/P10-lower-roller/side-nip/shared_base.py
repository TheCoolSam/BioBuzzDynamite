"""Compare sideways adjustment vs common-width vertical cartridge."""
from side_nip import *
def main():
  p=argparse.ArgumentParser(description=__doc__);p.add_argument("--wander",type=float,default=0.);w=p.parse_args().wander
  ret=[]
  for dia,W in ((32,16),(48,16),(72,24)):
    R=dia/2
    yy=np.arange(29+2+R,78.01,.25)
    zz=np.arange(49.,101.,.50)
    pts=np.array(list(product(yy,zz)))
    modes={}
    for m,r in RADIUS.items():modes[m]=(*route(r),r)
    for ax in np.linspace(12.,22.,21):
      opts={}
      for m,(x,z,r)in modes.items():
        Y,Z=pts[:,0,None],pts[:,1,None]
        qlo=cyl_score(ax,Y+w,Z,R,W,(x[None,:],z[None,:],r));qhi=cyl_score(ax,Y-w,Z,R,W,(x[None,:],z[None,:],r))
        zup=47.5+r+np.arange(0,34,.5)[None,:]
        h=cyl_score(ax,Y-w,Z,R,W,(0,zup,r))
        min_=qlo.min(axis=1);max_=qhi.max(axis=1);u=np.max(np.diff(h,axis=1),axis=1)
        release=np.where(h<=-1,np.broadcast_to(zup-zup[0,0],h.shape),np.inf).min(axis=1)
        ok=(min_>=1.50)&(max_<=6.00)&(u<.01)&(release<=26.0)
        if not np.any(ok):break
        opts[m]={float(y):[] for y in pts[ok,0]}
        for (y,z),a,b,c in zip(pts[ok],min_[ok],max_[ok],release[ok]):opts[m][float(y)].append((float(z),float(a),float(b),float(c)))
      if len(opts)!=2:continue
      A,B=(opts[k] for k in RADIUS)
      for y in sorted(A.keys()&B.keys()):
        (u,v)=min(product(A[y],B[y]),key=lambda q:(abs(q[0][0]-q[1][0]),max(q[0][3],q[1][3])))
        ret.append(dict(diameter=dia,width=W,axis_X=float(ax),fixed_Y=y,Pollen=u,Nectar=v,stroke_mm=abs(u[0]-v[0])))
  ret.sort(key=lambda q:(q['stroke_mm'],q['diameter'],max(q['Pollen'][3],q['Nectar'][3])))
  d=dict(wander_mm=w,cases=len(ret),options=ret[:24],best_by_diameter={dia:next((q for q in ret if q['diameter']==dia),None) for dia in (32,48,72)},scope='Same ideal geometric gate as side_nip.py. Holds X/Y while allowing all wheel shafts to move vertically together. Does not model guide seating, transmissions, clearance or size-detection choice.')
  (D/('shared_base.json' if not w else f'shared_base_wander{w:g}.json')).write_text(json.dumps(d,indent=2)+'\n')
  print(ret[:4],flush=True)
if __name__=='__main__':main()
