"""HOLD: one translating upper receiver saddle per side with a fixed landing."""
from upper30_fused import *
import scene_i as si
from itertools import product
def lean(a,c,E,w=8.):
 x=c-a;side=np.cross(x,E)
 if np.linalg.norm(side)<1e-8:side=np.array([0.,0.,1.])
 pl=b.Plane(origin=tuple((c+a)/2),x_dir=tuple(x),z_dir=tuple(side))
 return pl.location*b.Box(float(np.linalg.norm(x))+1,w,3.43)
def make(sign,u=21.,block_y=58.5):
 E=np.array([0.,sign,0.]);c=np.array([10.,sign*46.5,216.])
 center=c+RAY*(22+1.5-3.43/2)
 bore=A.cylinder(center,RAY,7.05,5.43)
 seat=A.cylinder(center,RAY,9.05,3.43)
 inward=b.Pos(center[0],center[1]-sign*10,center[2])*b.Box(40,12,40)
 a=center+5*U+5.5*E
 m=center+u*U+(block_y-46.5)*E
 def block(y,w):
  return b.Pos(m[0],sign*y,m[2])*b.Box(14,w,8)
 # Grounded face: two accessible M4 nominal through holes.
 pad=b.Pos(33.,sign*(76-3.43/2),218.)*b.Box(16,3.43,22)
 pinhome=source('1611-0514-4008')
 q=c+RAY*22
 transform=mat(b.Plane(origin=tuple(q),z_dir=tuple(RAY)).location*b.Rot(90,0,0))@T(*(-box(pinhome).mean(axis=0)))
 bearing=mv(pinhome,transform)
 shaft=A.cylinder(c+RAY*((22+8.5)/2),RAY,4.65,22-1.5)
 pins=[]
 slide=seat.fuse(arm(a,m),block(block_y,8))
 end1=72.;start=end1-24
 foot=np.array([30.,sign*75.5,224.])
 root=np.array([m[0],sign*(end1+1.8),m[2]])
 frame=block(end1+1.8,3.6).fuse(lean(root,foot,E),lean(foot,np.array([30.,sign*75.4,224.]),E))
 frame=frame.fuse(pad).cut(b.Pos(30.,sign*86,230.)*b.Box(100,20,120)).clean()
 for zz in (213.,223.):
  frame=frame.cut(A.cylinder((32.,sign*74.285,zz),E,2.2,7.))
 for ax in (-4.,4.):
  x=m[0]+ax
  centers=(x,m[2])
  pins.append(A.cylinder((x,sign*(start+end1)/2,m[2]),E,2.,24.))
  slide=slide.cut(A.cylinder((x,sign*block_y,m[2]),E,2.125,16))
 slide=slide.cut(bore,inward).clean()
 assert all(k.is_valid and len(k.solids())==1 for k in (slide,frame))
 return slide,frame,pins,bearing,shaft
def packed_ram(parts,rev):
 out={}
 for n,q in parts.items():
  key=rev+'_'+q['key']
  if key not in si.repo:
   vv,ff,no=si.mesh(q['master'],.06,.25)
   si.repo[key]=(vv.astype('float32'),ff)
  out[n]={**{k:q[k] for k in ('T','unit','col','sku')},'key':key}
 return out
def run():
 j=A.Joined();guide=b.import_step(str(HERE/'I17-guide-relief-HOLD.step'))
 outlets={f'H/Outlet_{s}': b.import_brep(str(HERE/f'I21-outlet-{s}-local-HOLD.brep')) for s in (-1,1)}
 worlds=[]
 for f0,pitch in product(np.linspace(0.,1.,11),(-20.,0.,20.)):
  _,f,z,m,l=A.assemble(j.v,j.R,j.C,'Pollen',pitch,s=20.7*f0,travel=28*f0)
  patch={}
  for n,g in outlets.items():add(patch,n,mv(g,m[n]['T']))
  add(patch,'I/Guide',mv(guide,T(0.,28*f0,0.)))
  w={**f,**z,**m,**l,**packed_ram(patch,f'I33fixture-{f0:g}-{pitch:g}')}
  lands={key:w.pop(key)for key in ('H/Tower_L','H/Spine')}
  worlds.append((f0,pitch,Set(w),Set(lands)))
 out=[]
 for u,y in ((21.,56.5),):
  for sign in (-1,1):
   mov,fr,pins,bearing,shaft=make(sign,u,y)
   ss,ms={},{}
   add(ms,f'MovingSeat/{sign}',mov)
   add(ss,f'FixedRoot/{sign}',fr)
   for k,g in enumerate(pins):add(ss,f'Pin/{sign}/{k}',g)
   def pack(s,group):return packed_ram(s,f'I33-{u:g}-{y:g}-{sign}-{group}')
   M=pack(ms,'M');F=pack(ss,'F')
   extra={}
   add(extra,'OEM/Bearing',bearing);add(extra,'Reserve/Shaft',shaft)
   Xtra=pack(extra,'X')
   face_key='H/Spine' if sign==1 else 'H/Tower_L'
   stock_frame=j.solid(worlds[0][3].g[face_key])
   pad0=b.Pos(33.,sign*77.715,218.)*b.Box(16,3.43,22)
   hole_trim=[]
   for zz in (213.,223.):
    stock_cyl=A.cylinder((32.,sign*77.715,zz),(0.,sign,0.),2.2,3.43)
    hole_trim.append(common(stock_frame,stock_cyl)/stock_cyl.volume)
   print('foot',sign,'distance',fr.distance_to(stock_frame),'overlap',common(fr,stock_frame),'stock fill under pads',common(stock_frame,pad0)/pad0.volume,'full stock under each hole',hole_trim,flush=True)
   for named_shape,shape in [(f'moving-{sign}',mov),(f'root-{sign}',fr)]:
    b.export_brep(shape,str(HERE/f'I33-{named_shape}-HOLD.brep'))
   rows=[]
   sequences=[('synchronous', g,g,p,w,l) for g,p,w,l in worlds]
   sequences += [('receiver_first', rf,g,p,w,l) for g,p,w,l in worlds for rf in ((0.,.1,.2,.3,.4,.5,.6,.7,.8,.9,1.) if g==0. else (1.,))]
   for timing,f0,gf,pitch,w,l in sequences:
    mm=tr(M,T(0.,sign*7.5*f0,0.))
    moving=Set(mm);fixed=Set(F)
    more=tr(Xtra,T(0.,sign*7.5*f0,0.))
    fixed_with_move=Set({**mm,**F,**more}).cross(w,.01)
    lands=Set({**mm,**F}).cross(l,.01)
    slide= moving.cross(Set({k:v for k,v in F.items() if k.startswith('Pin/')}),.01)
    block= moving.cross(Set({k:v for k,v in F.items() if k.startswith('FixedRoot/')}),.01)
    rows.append(dict(timing=timing,receiver=f0,guide=gf,f=f0,p=pitch,against_other_hood=fixed_with_move,landing_and_moving=lands,pin_fit=slide,moving_to_fixed=block))
   def mini(k):return min(rows,key=lambda w:w[k]['nearest_mm'])
   checks={f'{timing}/{k}':min([r for r in rows if r['timing']==timing],key=lambda w:w[k]['nearest_mm']) for timing in ('synchronous','receiver_first') for k in ('against_other_hood','pin_fit','moving_to_fixed')}
   print(u,y,sign,[(k,r['f'],r['p'],r[k.split('/')[1]]['nearest_mm'],r[k.split('/')[1]]['nearest_pair'])for k,r in checks.items()],flush=True)
   out.append(dict(u=u,y=y,sign=sign,stock_mount_hole_fill=hole_trim,checked_stock_face=face_key,pad_stock_fill=common(stock_frame,pad0)/pad0.volume,checked_stock_face_distance_mm=fr.distance_to(stock_frame),checked_stock_face_overlap_mm3=common(fr,stock_frame),checks=[dict(key=k,receiver=r['receiver'],guide=r['guide'],p=r['p'],**r[k.split('/')[1]])for k,r in checks.items()],rows=rows))
 report(HERE/'evidence/upper33_motion.json',dict(scope='HOLD: represented native hood at 11 empty mode positions and three pitch angles, compare synchronized and receiver-first paths; Pollen→Nectar only (reverse ordering for return). Single reused 7.5mm slide geometry. Twin pins are geometric proxies, not selected parts. Actual stock bearing and shaft allowance included. No tread, ball, axial retaining clip, fastener installation, actuation, stiffness, or fabrication proof. Intended root contact reported separately.',results=out))
if __name__=='__main__':run()
