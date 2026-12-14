"""Reuse two narrow service blocks and stock beam posts from I06 concept, not released."""
from lower09 import *
YB=81.5;SPAN=16.;CEILING=104.57
def on_key(d,n,k,t,unit,col):
 put(d,n,k,source(k),t,unit,col)
def support(dx=0,yb=YB):
 d={};zz=CEILING-64.;bottom=zz-15.
 for sign in (1,-1):
  y=yb*sign
  foot=bx(LX,y,(bottom+zz)/2,46,8,zz-bottom)
  cap=cyl((LX,y-4,LZ),(0,1,0),11.,8)
  q=foot.fuse(cap).clean().cut(cyl((LX,y-5,LZ),(0,1,0),7.02,10))
  for xi in (-SPAN,SPAN):
   xx=LX+xi
   q=q.cut(cyl((xx,y,bottom-1),(0,0,1),2.2,17))
   p=xx+dx
   # Straight stock post center; choose dx=0 until diagonal support is explicitly modeled.
   assert dx==0
   on_key(d,f'Support/Post{sign}/{xi}','1145-0008-0064',T(p+4,y,zz)@Yrot(-90.),'posts','#899ab2')
  add(d,'Support/Block'+str(sign),q,'blocks','#2da9a0')
  on_key(d,'Support/Bearing'+str(sign),'1611-0514-4008',T(LX,(yb-2.5)*sign,LZ)@X(0 if sign>0 else 180),'bearings','#d1dbdc')
 return d
def run():
 base=assembly06();base.pop('J/Fork')
 yaw=base['J/StationaryYawBase']['s']
 f=prep()
 g={};raw={}
 for y in [80.,81.5,83.]:
  q=support(yb=y)
  for n,v in q.items():
   if v['unit']=='blocks':v['key']+=str(y)
  w=packed(q,'I09')
  body={k:v for k,v in f.items() if k!='J/StationaryYawBase'}
  points=[]
  for s,xx in product([-1,1],[LX-SPAN,LX+SPAN]):
   cut=cyl((xx,y*s,CEILING-1.),(0,0,1),2.2,6.)
   v=common(yaw,cut);p=b.Vector(xx,y*s,CEILING)
   gap=min(e.distance_to(b.Vertex(*p)) for e in yaw.edges())
   points.append(dict(x=xx,y=y*s,hole_volume=v,ideal=pi*2.2**2*3.43,nearest_native_edge=gap))
  crit=[detail(select(w,[k]),body,.01) for k in ('posts','blocks','bearings')]
  drive=build((170.,53.0,LX-sqrt(45**2-11**2),0),70,True)
  drive['Drive/5M_Belt']['key']='Belt170_70'
  dr=packed(drive,'I09')
  p={k:detail(select(w,[k]),select(dr,['pulleys','loop','motor']),.01)for k in ('posts','blocks','bearings')}
  motion=[]
  for h in (0.,2.,4.,6.,8.,12.,24.,64.):
   m={**packed(carrier08(h),'I08'),**packed(move_chain(h),'I08')}
   motion.append(dict(rise=h,check=detail(w,m,.01)))
  g[str(y)]=dict(yaw_hole_datum=points,groups=crit,drive=p,lift_motion=motion)
  report(HERE/'evidence/lower09_support.json',dict(results=g,scope='Simple removable support feasibility, nominal frozen frame. No fasteners, inserts, tension, shaft axial retention, removal or load qualifications. Existing I06 front bed hardware included. HOLD.'))
  print('SUPPORT',y,[(k['nearest_mm'],k['nearest_pair']) for k in crit],[(k,v['nearest_mm'],v['nearest_pair'])for k,v in p.items()],min((a['check']['nearest_mm'],a['rise'],a['check']['nearest_pair'])for a in motion),points,flush=True)
if __name__=='__main__':run()
