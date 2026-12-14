from support41 import *
S=json.loads((U/'d42_slot.json').read_text())
v=updated(base())
fixed={n:atlas({k:g for k,g in scene(v,n).items() if k.startswith(('K/','Y/','P/'))},[15,60,7],[99,136,113])for n in RADII}
valid=[]
for key in ('54.0/49.0/-18.0/5.25','55.0/49.0/-18.0/5.25','55.0/52.0/-18.0/5.25','59.0/56.0/-20.0/5.25'):
 if key not in S: continue
 s=S[key];p,q=np.array(s['p']),np.array(s['q']);x=p[0];d=q-p;d/=np.linalg.norm(d)
 # Tangent to outside of slot, so an 8mm washer can pass at all five guide states.
 n=np.array([0,d[2],-d[1]])
 for station,step,hx,hz in itertools.product((0.,.25,.5,.75,1.),(8.,10.,12.),(-12.,0.,12.),(23.,27.,31.,35.,39.)):
  rail=p+(q-p)*station;toe=rail+4.5*n
  bridge=rail+step*n
  cx=x+hx;target=np.array([cx,128.8,hz])
  fs=box([cx,130.26,hz],[26.,3.43,11.])
  bolts=np.array([[cx-7,hz],[cx+7,hz]])
  le=min(float(np.min(np.linalg.norm(B-old[:,:2],axis=1)-old[:,2]/2.-2.2))for B in bolts)
  if le<3.5:continue
  trim={k:[f for f in a if f[0] not in ('K/Inner_L','K/Inner_R')]for k,a in fixed.items()}
  if min(score(fs,f)[0]for f in trim.values())<2:continue
  if min(score(cyl([u,153.,z],[0,1,0],4.2,34.),f)[0]for u,z in bolts for f in trim.values())<2: continue
  ribs=[prism(toe,bridge,6.,5.),prism(bridge,target,7.,5.)]
  lower=min((score(bb,f),i)for i,bb in enumerate(ribs)for f in trim.values())
  if lower[0][0]<2:continue
  can=[]
  for u in np.linspace(0,1,11):
   cc=p+(q-p)*u
   h=cyl(cc,[1,0,0],4.0,11)
   can.append((min(gap(h[0],j[0])for j in ribs),u))
  margin=min(can)
  if margin[0]<=.5: continue
  valid.append(dict(key=key,p=s['p'],q=s['q'],package_radius=5.25,bolts=bolts.tolist(),geom=[toe.tolist(),bridge.tolist(),target.tolist()],fixture=lower,hole_ligament=le,own_head=margin))
valid.sort(key=lambda a:(-a['fixture'][0][0],-min(a['own_head'][0],1.5),sum(np.linalg.norm(np.array(a['geom'][i+1])-a['geom'][i])for i in (0,1))))
print(len(valid),valid[:3],flush=True)
(U/'d42_landing.json').write_text(json.dumps(dict(count=len(valid),candidates=valid[:40]),indent=2))
