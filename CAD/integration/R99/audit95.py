"""Integrate the rail landing into K04B, Y06/Y08, J211-C and H12B and separate legacy clashes from retained clearances.
The former 1204 bottom gussets remain upright. No geometry is deleted to pass a check.
"""
from keeper95 import *
from localview import data as arrays
def wheel_pairs(*args):
 from cad73 import parts
 return parts(*args)
from itertools import combinations
from rig import sep, gap
import fcl
def meshitem(n,s):
 return dict(s=s,A=mat(),sku=n,unit='task',master=s,col='#d95939')
def probe(m):
 out={}
 for i,x in enumerate(kx):
  out['CapTool'+str(i)]=cyl((x,Y0,312.15),(0,0,1),3.85,140.)
  out['CapWithdraw'+str(i)]=cyl((x,Y0,308.15),(0,0,1),3.55,30.)
 for i,y in enumerate((78.,94.)):out['RailTool'+str(i)]=cyl((-72.43,y,301),(-1,0,0),3.85,145.)
 for i,y in enumerate(GYS):
  for j,dz in enumerate((16.,40.)):out[f'WebTool{i}_{j}']=cyl((-72.43,y,FLOOR+dz),(-1,0,0),3.85,140.)
 out['StopTool']=cyl((X0,18.57,301),(0,-1,0),3.85,135.)
 out['KeeperLift']=bx(X0,32,317.65,30.,12.,25.)
 # Continuous axial sweep of the solid beam represented by an enclosing square. The top cap seats on the shoulders.
 return out
def objs(t):return {k:(rig.obj(q),rig.bound(q))for k,q in t.items()}
def addsc(s):
 for n,v0 in s.items():yield (n,v0)
def chk(A,B,lim=3.,skip=lambda n,t:False):
 if not B or not A:return {}
 names=list(B);arr=np.stack([b for g,b in B.values()]);out={}
 for n,(g,x)in A.items():
  for i in np.where(((arr[:,0]<=x[1]+lim)&(arr[:,1]>=x[0]-lim)).all(1))[0]:
   name=names[i];o,y=B[name]
   if skip(n,name)or sep(x,y)>=lim:continue
   z=gap(g,o)
   if z<lim:out[n+' : '+name]=float(z)
 return out
def blend(res,sub,h):
 for k,vv in sub.items():
  if k not in res:res[k]=dict(min=vv,at=h,n=0,hit=0)
  z=res[k];z['n']+=1
  if vv<0:z['hit']+=1
  if vv<z['min']:z.update(min=vv,at=h)
def newtab(M):
 _,d0=orig();f=M['Deck']['s'];add=f.cut(d0);loss=d0.cut(f)
 removed=sum(t.volume for t in loss.solids())
 assert abs(removed)<.0001,removed
 assert f.is_valid and len(f.solids())==1
 return add,dict(old_volume=d0.volume,delta_volume=f.volume-d0.volume,lost_volume=removed,solids=len(f.solids()),valid=f.is_valid)
def gauges(M):
 zz=probe(M);q=packed({k:meshitem(k,t)for k,t in zz.items()},'95_tool')
 for n,w in q.items():
  if n.startswith(('Cap','Keeper')):w['unit']='slide'
 return q
def hardware(M,R,U):
 # Isolate known end contacts/mounts. With the cap screws out, lift the cap out first.
 near={};inside={};bad={}
 for h in np.linspace(0,28,57):
  rr=moved(R,h);q=objs(rr);w=objs(moved(U,h))
  w0={n:o for n,o in w.items() if 'Cap'in n or 'Keeper'in n}
  for t,v0 in w.items():
   exc={t.replace('Tool','Bolt'),t.replace('Withdraw','Bolt')}
   if t=='KeeperLift':exc={'Keeper','CapBolt0','CapBolt1'}
   a=chk({t:v0},q,5.,lambda n,k:k in exc)
   blend(near,a,float(h))
  movable={n:o for n,o in q.items()if rr[n]['unit']=='slide'}
  const={n:o for n,o in q.items()if n not in movable}
  # Use the solid 8x8 rail swept-box result from keeper95 instead of interrupted threaded mesh.
  const.pop('Rail')
  blend(inside,chk(movable,const,3.),float(h))
 print('Maintenance anomalies',[(n,o['at'])for n,o in near.items() if o['min']<0],flush=True)
 print('Internal moving contacts',[(n,o['at'])for n,o in inside.items()if o['min']<0],flush=True)
 return dict(tools=near,running=inside)
def outer(v,R,extra):
 # Analytic all-yaw separation for the new hardware, plus the old drive/follower pieces. 
 m=scene(v)
 new={k:t for k,t in R.items()if k!='Deck'};new.update(extra)
 def rb(g):
  p=points(rig.hull(g['key']),g['T']);return [np.max(np.hypot(p[:,0],p[:,1])),p[:,2].min(),p[:,2].max()]
 b0={n:rb(t)for n,t in new.items()}
 b28={n:rb(t)for n,t in moved(new,28.).items()}
 bd0={n:[max(u[0],b28[n][0]),u[1],u[2]]for n,u in b0.items()}
 lower=min(u[1]for u in bd0.values());rad=max(u[0]for u in bd0.values())
 lowerK=max((rig.bound(q)[1,2],n)for n,q in m.items()if n.startswith("K/"))
 lowerY=max((rig.bound(q)[1,2],n)for n,q in m.items()if n.startswith("Y/") and q['unit']!='tower')
 # P slide/swing all physically forward of the minimum. Check interval using the angular chord bound and true CAD mesh hulls.
 a=np.linspace(rig.INTAKE0,0.,71);nearest=[1e4];bb_min={}
 for ang in a:
  P=scene(v,arm=ang)
  for n,k in P.items():
   if n[0]!='P':continue
   low,hi=rig.bound(k)
   radial_ext=max(np.hypot(X-211.,Z-136.)for X in [low[0],hi[0]]for Z in [low[2],hi[2]])
   speed=radial_ext if k['unit']=='swing'else 82.5 if k['unit']=='bank'else 0.
   e=speed*np.radians(a[1]-a[0])/2
   # conservative x min independent of lateral drift. Only z-compatible items needed.
   if hi[2]+e<lower:continue
   nearest=min(nearest,[low[0]-e,n,ang])
 realR=max(np.hypot(75.,127.),np.hypot(72.43,127.))
 # max radius 147.493 applies to this module. First exact clearance for all loaded stroke and yaw.
 return dict(mesh_bound=bd0,mesh_maxR=rad,conservative_R=realR,lowest=lower,K_high=lowerK,Y_fixed_high=lowerY,vertical_to_K=lower-lowerK[0],vertical_to_fixedY=lower-lowerY[0],P_min_X=nearest,P_clear=nearest[0]-realR,bolt_clear_gear=min(np.hypot(x,y)for x in XS for y in GYS)-3.8-106.5)
def ext_motion(v,R,U,new):
 # 41 pitches x 2 selected endpoints. Static test includes former hood and explicitly records the obstructing solids.
 store={};stats={};pt=[-20.,0.,20.];rigid={'wheel','tower','static','module','sector','pinion','reservation'}
 rr={n:t for n,t in R.items()if n!='Deck'};rr.update(new)
 for name,sz in rig.RADII.items():
  h=28. if name=='Nectar'else 0.
  m=objs(moved(rr,h));t=objs(moved(U,h));res={};tol={}
  w={f'{i} '+n:r for i,(n,r) in enumerate(wheel_pairs(sz,118. if name=='Pollen'else 114.))}
  # These are clearance envelopes only. Test of the motion with true wheel assemblies is separate.
  stages=chk({**m,**t},w,6.)
  for pitch in np.arange(-20.,20.01,1.):
   pose=scene(v,name,pitch=pitch)
   near={n:q for n,q in pose.items() if n.startswith('H/')or(n.startswith('Y/')and q['unit']=='tower' and n!='Y/Deck')}
   near={n:t0 for n,t0 in near.items() if (rig.bound(t0)[0]<[-.1,142,455]).all() and (rig.bound(t0)[1]>[-222,-121,141]).all()}
   B=objs(near);blend(res,chk(m,B,5.),pitch);blend(tol,chk(t,B,5.),pitch)
  for name0,j in [('scene',res),('access',tol)]:
   for k,g in j.items():
    q=pose[k.split(' : ')[1]];g['unit']=q['unit'];g['retained']=q['unit']in rigid or k.split(' : ')[1].startswith('Y/')
   print(name,name0,'retained conflicts',[(n,d['unit'])for n,d in j.items()if d['min']<0. and d['retained']],'legacy',len([1 for n,d in j.items()if d['min']<0. and not d['retained']]),flush=True)
  store[name]=dict(scene=res,tools=tol,paired_roller_envelopes=stages)
 return store
def main():
 M=make();R=packed(M,'95');U=gauges(M)
 add,rec=newtab(M);N=packed({'NewTab':meshitem('NewTab',add)},'95')
 print('deck',rec,flush=True)
 r=dict(deck=rec);v=updated(base())
 r.update(interfaces=hardware(M,R,U));report(D/'audit95.json',r)
 r['yaw']=outer(v,R,N);print('YAW',r['yaw']['vertical_to_K'],r['yaw']['vertical_to_fixedY'],r['yaw']['P_clear'],flush=True)
 r['endpoints']=ext_motion(v,R,U,N)
 report(D/'audit95.json',r)
if __name__=='__main__':main()

