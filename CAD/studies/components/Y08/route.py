"""Harness envelope and hands-off service checks. Positive CAD clearances are not cable flex life or latch access proof."""
from space import *
from withdraw import sat,hull
from math import cos,acos,radians,tan,sqrt,sin,degrees,pi
from collections import defaultdict
def box(a,b):
 a,b=np.asarray(a),np.asarray(b)
 vs=np.array([[x,y,z]for z in(a[2],b[2])for y in(a[1],b[1])for x in (a[0],b[0])])
 f=np.array([[0,1,3],[3,2,0],[4,6,7],[7,5,4],[0,2,6],[6,4,0],[1,5,7],[7,3,1],[0,4,5],[5,1,0],[2,3,7],[7,6,2]])
 return vs,f
def boxes():
 # Either of the two 4-pin positions can be screened; use only the actual FTC analog port.
 X,Y,Z=C('Rotor')[:,3]
 for i,s in enumerate((-1,1)):
  x=X+17.4*s
  yield 'PlugAndPull'+str(i),*box([x-6.5,-121.50,109.70],[x+6.5,-104.61,119.70])
  yield 'ReleaseAccess'+str(i),*box([x-6.5,-121.50,119.70],[x+6.5,-104.61,134.0])
 yield 'LeadRun',*box([69,-123.0,108.3],[126.,-116.,116.])
 yield 'Anchor',*box([70,-127.35,102.5],[76.,-111.65,118.])
def test():
 c=C('Rotor')[:,3];U=c/np.linalg.norm(c)
 out={};yaw=30*360/140
 for key,v,f in boxes():
  b=np.array([v.min(0),v.max(0)]);o=fobj(v,f,np.eye(3,4));s=[];vertical=[]
  for q in ('k03','y06','h12','p12','sense'):
   for n,t in scn(q)[0].items():
    if n=='YawBase':continue
    fixed = q not in ('h12',)and not(q=='y06'and t['unit']=='tower')
    if fixed and gap(b,B(t))>14:continue
    v2,f2,m,dt=ent((q,n))
    if not fixed:m=R(yaw)@m
    w=dot(v2,m);bb=np.array([w.min(0),w.max(0)])
    if w[:,2].max()>=119.7 and np.max(np.maximum(b[0,:2]-bb[1,:2],bb[0,:2]-b[1,:2]))<20.:
     vertical.append([round(float(sat(hull(v),hull(w))),3),q,n])
    if gap(b,bb)>15:continue
    if q=='sense' and n=='Housing' and key.startswith('Plug'):continue
    d=dist(o,fobj(v2,f2,m));s.append([round(d,4),q,n])
  out[key]=dict(clearance=sorted(s)[:3],above=sorted(vertical)[:3],xyz=b.round(3).tolist())
 # Blank and under-deck keep-outs. Electrical lead path is a single local reserve, not the whole harness to REV.
 modes={}
 for dd in [-.15,0,.35]:
  a=129.25+dd;phi=acos((129/a)*cos(radians(20)))
  path=sqrt(106.5**2-(105*cos(radians(20)))**2)+sqrt(25.5**2-(24*cos(radians(20)))**2)-a*sin(phi)
  bkl=.52*(a/129)+2*a*((tan(phi)-phi)-(tan(radians(20))-radians(20)))
  modes[a]={'transverse_contact_ratio':path/(pi*1.5*cos(radians(20))),'tangent_lash_mm':bkl,'ring_lash_degrees':degrees(bkl*129/a/105)}
 out['guide']=modes
 out['service_keepout']={'released_box':'not a full box obstacle: use shape-specific vertical projections','center':(c+U*8).tolist(),'assembly':{n:(B(p)+U*8.).round(2).tolist()for n,p in scn('sense')[0].items()if n not in ('Clamp0','Clamp1','Disc','Axial')}}
 Path('route.json').write_text(json.dumps(out,indent=1)); print(json.dumps(out,indent=1))
if __name__=='__main__':test()
