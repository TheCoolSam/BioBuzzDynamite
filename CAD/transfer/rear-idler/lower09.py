"""RAGNAR I09, actual motor/retained cross-shaft packaging and mounting feasibility. HOLD."""
from sync08 import *
from math import hypot,atan2
from itertools import product
DATUM=(-37.170727694274,92.855379824566,-11.078429147238)
BELT=[170.,175.,180.]
V=Path(os.environ['GRID_BANK'])
def capsule(a,c,y,r,w):
 ax,az=a;cx,cz=c;d=hypot(cx-ax,cz-az);q=degrees(atan2(cz-az,cx-ax))
 rect=mv(bx(0,0,0,d,w,2*r),T((ax+cx)/2,y,(az+cz)/2)@Yrot(-q))
 return rect.fuse(cyl((ax,y-w/2,az),(0,1,0),r,w),cyl((cx,y-w/2,cz),(0,1,0),r,w)).clean()
def route(x,y):
 return capsule((x,48),(LX,LZ),y,14.415,9).cut(capsule((x,48),(LX,LZ),y,11.465,11)).clean()
def put(d,n,sku,s,t,g,col,key=None):
 d[n]=dict(master=s,s=mv(s,t),T=t,sku=sku,unit=g,col=col,key=key or 'v'+sku)
def build(lead,plane,include_axis=False):
 n,y,x,a=lead;d={}
 sg=source('3417-4008-0016')
 for k,xx,zz in [('Drive',x,48.),('Lift',LX,LZ)]:
  put(d,'Drive/Pulley_'+k,'3417-4008-0016',sg,T(xx,plane,zz)@X(-90),'pulleys','#8aa6c5')
 add(d,'Drive/5M_Belt',route(x,plane),'loop','#efa873')
 if include_axis:
  s=source('2106-4008-1680').solids()[0]; c=box(s).mean(axis=0)
  put(d,'Drive/REX168','2106-4008-1680',s,T(LX,0,LZ)@T(*(-c)),'axis','#d2dae1','v2106-168-shaft')
 m=motor()
 put(d,'Drive/Motor','5203-2402-0005',m,T(x,y,48)@Yrot(a)@T(*(-np.array(DATUM))),'motor','#427c98')
 return d
@functools.lru_cache(None)
def motor():return b.import_brep(str(V/'5203-2402-0005.brep'))
def prep():
 fr=site()[0];bed=packed({n:q for n,q in assembly06().items()if n!='J/Fork'},'I06')
 return {**fr,**bed}
def detail(a,b,tol=.02):
 ca=Set(a);cb=Set(b)
 return ca.cross(cb,tol)
def main():
 f=prep();F=Set(f);interval=[];results=[];reports=[]
 prior=HERE/'evidence/lower09_motor.json'
 if prior.is_file() and '--rescan' not in sys.argv:
  ordered=loadjson(prior)['ranked']
 else:
  # Y=plane-17.5 gives full nominal 12 mm pulley width on the 23.5 mm output.
  # +0.5/1.5/2.5 mm repositioning reserves positive tip beyond the outside flange.
  for n,y,d,a in product(BELT,[70.,72.,74.],[0.,.5,1.5,2.5],[0.,90.,180.,270.]):
   x=LX-sqrt(((n-80)/2)**2-11**2);face=y-17.5+d
   group={};m=motor()
   put(group,'Drive/Motor','5203-2402-0005',m,T(x,face,48)@Yrot(a)@T(*(-np.array(DATUM))),'motor','#427c98')
   p=packed(group,'I09');r=detail(p,f,2.);r.update(pitch=n,plane=y,face=face,x=x,roll=a)
   results.append(r)
  ordered=sorted(results,key=lambda a:a['nearest_mm'],reverse=True)
  report(HERE/'evidence/lower09_motor.json',dict(n=len(results),ranked=ordered))
 print('RANK',[(a['pitch'],a['plane'],a['face'],a['nearest_mm'],a['nearest_pair'])for a in ordered[:8]],flush=True)
 # Measure loop, pulleys and shaft separately so intentional contacts are not treated as collisions.
 local={k:v for k,v in f.items() if rig.bound(v)[0,2]<80.}
 for n,y in product([170.],[70.,72.,74.]):
  lead=next(a for a in ordered if a['pitch']==n and a['plane']==y)
  gd=build((n,lead['face'],lead['x'],lead['roll']),y,True)
  pa=packed({k:v for k,v in gd.items()if not k.endswith('5M_Belt')},'I09')
  # Unique belt cache key: the world-space constituent is different for each plane/span.
  q=gd['Drive/5M_Belt'];q['key']=f'Belt{int(n)}_{int(y)}'
  pa.update(packed({'Drive/5M_Belt':q},'I09'))
  out=dict(lead=lead,static={k:detail({k:v},local,.01)for k,v in pa.items() if k!='Drive/Motor'})
  for h in [0.,2.,4.,6.,8.,12.,24.]:
   move={**packed(carrier08(h),'I08'),**packed(move_chain(h),'I08')}
   move={k:v for k,v in move.items() if rig.bound(v)[0,2]<67.}
   s={k:detail({k:v},move,.01)for k,v in pa.items() if k not in ('Drive/REX168','Drive/Motor')}
   out.setdefault('motion',[]).append(dict(rise=h,cases=s))
  reports.append(out)
  report(HERE/'evidence/lower09_drive.json',dict(results=reports,scope='Exact stock triangulated parts plus smooth belt bound. Frame and idler. Chain candidate low stroke poses. Axis not paired to rotating sprockets intentionally; brackets and load not installed. HOLD.'))
  print('LAYOUT',n,y,[(k,round(v['nearest_mm'],4),v['nearest_pair']) for k,v in out['static'].items()],min((v['nearest_mm'],float(a['rise']),k,v['nearest_pair']) for a in out['motion'] for k,v in a['cases'].items()),flush=True)
 # Dark render of nominal 170 mm/70 mm package and close neighbors, not fabrication ready.
 r=next(a for a in ordered if a['pitch']==170 and a['plane']==70)
 d=build((170.,r['face'],r['x'],r['roll']),70.,True)
 d['Drive/5M_Belt']['key']='Belt170_70'
 keys={'J/Backstop','J/Rear16T_R','J/Rear16T_L','J/Block_L','J/Block_R','K/RL_barrel','K/RL_mount','K/RL_axle'}
 near={k:v for k,v in f.items()if k in keys}
 raw=packed({**carrier08(0.),**move_chain(0.)},'I08')
 near.update({k:v for k,v in raw.items()if rig.bound(v)[0,2]<68.})
 picture({**near,**packed(d,'I09')},'I09-drive-dark.png','I09   /   Rear lift motor and cross shaft','Stock motor, 16T pulleys and lower shaft    •    Unmounted survey   •    HOLD',eye=(-1.35,1.25,1.05),focus=(-38,16,39),span=242.)
if __name__=='__main__':main()
