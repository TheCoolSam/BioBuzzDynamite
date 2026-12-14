"""Conservative vertical service clearance, unpowered manual service pose. 
For each body take its XY convex hull over every Z; take separate disk for teeth.
Check pairwise separating-axis lower bounds at chosen service yaw; also report no-go yaw.
A nonpositive bound alone cannot prove obstruction because hulls fill concavities.
"""
from space import *
from scipy.spatial import ConvexHull
import inspect
def hull(v):
 h=ConvexHull(v[:,:2]);return v[h.vertices,:2],h.equations
def rotate(h,r):
 a,b=h;return a@r.T,np.c_[b[:,:2]@r.T,b[:,2]]
def sat(a,b):
 av,ae=a;bv,be=b
 return max((bv@ae[:,:2].T+ae[:,2]).min(axis=0).max(),(av@be[:,:2].T+be[:,2]).min(axis=0).max())
def grid(wall=True,offset=8.0,archive=False):
 pod={}
 rotor=C('Rotor')[:,3];delta=offset*rotor/129.25
 for n,d in scn('sense')[0].items():
  if n in ['Disc','Axial','Clamp0','Clamp1']:continue
  if n=='Rotor':
   ang=np.arange(256)*2*pi/256.;v=rotor[:2]+delta[:2]+np.array([np.cos(ang),np.sin(ang)]).T*25.507
  else:
   vs,fs,m,t=ent(('sense',n));v=dot(vs,m)+delta
  pod[n]=hull(v)
 if archive:
  raw=json.loads(Path('recovery_data/service_hulls.json').read_text())
  mh,sh=[{k:hull(np.array(xy))for k,xy in d.items()} for d in raw]
 else:
  mh={};sh={}
  for q in ('y06','k03','h12','p12'):
   for n,d in scn(q)[0].items():
    b=B(d)
    if n=='YawBase' or b[1,2]<=104.27:continue
    move=q=='h12' or (q=='y06' and d.get('unit')=='tower')
    if not move and gap(b[:,:2],np.array([[69,-111],[155,-46]]))>12:continue
    if move and np.linalg.norm(np.abs(b[:,:2]).max(axis=0))<100:continue
    a=mh if move else sh;v,f,m,t=ent((q,n));w=dot(v,m)
    a[q+':'+n]=hull(w)
  if Path('recovery_data').is_dir():
   target=Path('recovery_data/service_hulls.json')
   if not target.exists():target.write_text(json.dumps([{n:h[0].tolist()for n,h in group.items()}for group in (mh,sh)]))
 print('projected',len(mh),len(sh),flush=True)
 data={}; pad=0
 print('fixed nearest',sorted([(float(sat(h,hp)),n,m) for n,h in sh.items() for m,hp in pod.items()])[:4],flush=True)
 for i in range(-56,57):
  alpha=i*360./140
  # Rather than spin 284 upper parts, spin the withdrawn idler by -yaw.
  dr={n:rotate(s,R(-alpha)[:2,:2])for n,s in pod.items()}
  def compare():
   for n,h in mh.items():
    for m,hp in dr.items():
     if gap(np.array([h[0].min(0),h[0].max(0)]),np.array([hp[0].min(0),hp[0].max(0)]))>14:continue
     v=float(sat(h,hp))
     if v<14.:yield (round(v,4),n,m)
  out=sorted(compare())
  data[str(i)]={'angle':alpha,'closest':out[:6],'min':out[0][0] if out else 14.,'h12':([x for x in out if 'h12:' in x[1]]+[[14.]])[0][0],'deck':([x for x in out if x[1]=='y06:Deck']+[[14.]])[0][0]}
  if i%10==0:print(i,round(alpha,3),out[:2],flush=True)
 print('best',sorted([(x['min'],x['h12'],x['deck'],i)for i,x in data.items()],reverse=True)[:10],flush=True)
 Path('withdraw_'+str(int(10*offset))+'.json').write_text(json.dumps(data,indent=1))
if __name__=='__main__':grid(offset=8.0)
