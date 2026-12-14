from pair_util57 import *
tag='Pollen'; r=RADII[tag]
env=atlas({n:g for n,g in scene(v,tag).items() if stock_parts(n)},[-85,-108,150],[85,108,281])
zz=np.arange(147.,212.5001,.25)
def route(early,mid):
 xx=np.interp(zz,[147.,170.,188.,201.,212.5],[0.,0.,early,mid,16.])
 return np.stack((xx,np.zeros(len(zz)),zz),axis=1)
def core(s,path,rr):
 imp=[]
 for a in s.values():
  point=a['at'];axis=a['axis']
  for my in (-1.,0,1.):
   rel=path-point+[0,my,0]
   dt=rel@axis;dr=np.linalg.norm(rel-dt[:,None]*axis,axis=-1)
   # Conservative core cylinder 6mm radius, 8mm axial half. Report >=2mm separation from the true ball sphere.
   imp.append(np.hypot(np.maximum(0,dr-(19. if rr==36 else 9. if rr==24 else 6.)),np.maximum(0,np.abs(dt)-(12. if rr==36 else 8.)))-r)
 return np.min(imp,axis=0)
allp={(a,b):route(a,b) for a,b in itertools.product((-4.,0.,4.,7.,10.),(4.,8.,12.,16.,20.))}
traj=np.vstack(list(allp.values())); NN=len(zz)
rows=[]
for X,Z,theta,phi,rr in itertools.product(np.arange(-6.,22.1,3.),np.arange(170.,216.1,4.),(82.,90.,105.,120.,135.),(0.,25.,45.),(16.,24.,36.)):
 if rr==16 and (Z!=170. or X!=0 or theta!=90. or phi!=0.):continue
 if rr!=16 and (Z<186. or Z>210. or X<0):continue
 g=alter(X,Z,r,theta,phi,rr,7.2 if rr==16 else 8.0 if rr==24 else 9.0)
 strength=cP(r,g,traj,rr)
 hard=core(g,traj,rr)
 ok=(strength>=1.5)&(hard>=2.)
 if not np.any(ok):continue
 GG=[v for s in g.values()for k,v in s.items() if k in ('wheel','axle','brg')]
 if any(B[0,2]<152.5 for _,B in GG):continue
 nearest=min(score(o,env) for o in GG)
 if nearest[0]<2.:continue
 az={};a=ok.reshape(-1,NN)
 # no model of fit, friction or fasteners. 1.5 mm interstage modeled contact margin required.
 for kk,key in enumerate(allp):
  j=np.flatnonzero(a[kk])
  if len(j)==0:continue
  groups=np.split(j,np.where(np.diff(j)>1)[0]+1)
  good=max(groups,key=len)
  if len(good)>=6:az[key]=(int(good[0]),int(good[-1]))
 if az:rows.append(dict(x=X,z=Z,theta=theta,phi=phi,rad=rr,near=nearest,windows=az,parts=GG))
NT=int(np.max(np.flatnonzero(zz<=151.275)))
print('physical candidates',len(rows),flush=True)
bc={}
def neighbor(A,B):
 k=tuple(sorted([A,B]))
 if k not in bc: bc[k]=not clash(rows[A]['parts'],rows[B]['parts'])
 return bc[k]
out={}
for key,p in allp.items():
 idx=sorted([i for i,v in enumerate(rows) if key in v['windows']],key=lambda i:rows[i]['windows'][key][-1])
 reaches={};last=[]
 for i in idx:
  a=rows[i];u,w=a['windows'][key]
  if u<=NT-4: pp=[i]
  else:
   pp=None
   c=[v for v,h in reaches.items()if rows[v]['windows'][key][1]>=u+6 and rows[v]['windows'][key][1]<w and rows[v]['z']<=a['z']+1. and len(h)<4]
   for j in sorted(c,key=lambda j:(len(reaches[j]),-rows[j]['windows'][key][1])):
    h=reaches[j]
    if all(neighbor(i,k)for k in h):
     pp=h+[i];break
  if pp:
   reaches[i]=pp
   if not last or (w,-len(pp))>(rows[last[-1]]['windows'][key][1],-len(last)):last=pp
 window=[dict(station=[rows[i][a]for a in ('x','z','theta','phi','rad')],ends=zz[list(rows[i]['windows'][key])].tolist(),fixture=rows[i]['near'])for i in last]
 out[str(key)]=dict(final_Z=window[-1]['ends'][-1] if window else None,layout=window,candidate_count=len(idx))
 print(key,out[str(key)],flush=True)
(U/'paired57.json').write_text(json.dumps(out,indent=2))
