"""Continuous analytic carriage/feeding margin and shot isolation study. Not physical verification."""
from u31 import *
Z0=161.1;Z1=222.5;x0=6;sq=6
p=Path(__file__).resolve().parent
def pieces(R,M,n,th):
 a=np.r_[np.arange(-32,-24,.1),np.arange(-24,25.01,.1)]
 R0=R[0]+np.interp(a,[-32,-24],[9.,0.])
 f=O+R0[:,None]*vec(a)+(M[0]*vec(.5)if n=='Nectar' else 0)
 g=O+R[1]*vec(np.arange(1,43.01,.1)+th)+(M[1]*vec(22+th)if n=='Nectar' else 0)
 return f,g
def dist(P,pieces,dy):
 w=(P[:,None,:]-pieces[None,:,:])
 return np.sqrt(np.square(w).sum(-1).min(1)+dy*dy)
def execute(n,r,sag,R,M,part):
 a=np.arange(-29,77.001,.1);rc=48+r-1.4
 P=O+rc*vec(a)
 gap={}
 for th in np.arange(-20,20.001,.5):
  f,g=pieces(R,M,n,th)
  clip=lambda z,y:dist(P,z,y)
  # For two mirrored rails a 2mm lateral centering error determines both worst
  # positive overlap on far side and biggest local squeeze on nearer side.
  far=r-sag-np.minimum(clip(f,17.),clip(g,6.))
  near=r-np.minimum(clip(f,13.),clip(g,2.))
  i=np.flatnonzero(far>=1.5)
  ta=max(23,th+43)
  expected=np.searchsorted(a,ta)
  travel4=math.degrees(4/rc)
  false_negative=np.where((a>=-21.)&(a<=ta)&(far<1.5))[0]
  w=np.hypot(r-sq+14.25,np.maximum(0,P[:,1]-Z1))-14.25
  bel=r-np.hypot(w,np.maximum(0,abs(P[:,0]-x0)-4.5))
  out={str(j):float(bel[min(len(a)-1,np.searchsorted(a,ta+j*travel4))])for j in (0,1,2)}
  gap[str(th)]=dict(positive_interval=[float(a[i[0]]),float(a[i[-1]])],minus_gap_deg=a[false_negative].tolist(),
       min_usable_far=float(far[(a>=-21)&(a<=ta)].min()),worst_near=float(near.max()),belt_at_anticipated_exit_and_after_4_8mm=out)
 return gap
if __name__=='__main__':
 v=json.loads((p/'u31.json').read_text())
 o={n:execute(n,r,sag,v['radii'],v['size_stroke'],v['analytical_coverage'][n])for n,(r,sag) in B.items()}
 for n,data in o.items():
  f=list(data.values())
  print(n,'min far',min(d['min_usable_far']for d in f),'near max',max(d['worst_near']for d in f),
    'largest exit overlap from belt nominal',max(d['belt_at_anticipated_exit_and_after_4_8mm']['0']for d in f),
    'largest launch coverage hole (degrees)',max(.1*len(d['minus_gap_deg'])for d in f),
    'edge-at-minmax pitch',data['-20.0'],data['20.0'],flush=True)
 (p/'u31_arc.json').write_text(json.dumps(o,indent=1)+'\n')
