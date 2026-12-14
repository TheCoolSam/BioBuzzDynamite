"""R95. R86 guide interfaces and R93 stroke unchanged. One straight-through drop-on keeper with two trapped locknuts.
R94b underside fasteners failed exact collision against the moving guide's own diagonal rib.
"""
from land94 import *
from localview import packed,view,rig,moved,localdir
def saddle():
 from localorigin import original86
 g=original86()
 foot=bx(X0,Y0,Z0-7.6,6.,12.,4.)
 seat=bx(X0,Y0,(292.2+305.15)/2,33.,12.,12.95)
 seat=seat.cut(bx(X0,Y0,303.85,8.30,14.,14.))
 for x in kx:
  # 7.30 across flats, blind back wall at Y36.25. Captive nuts enter from -Y.
  seat=seat.cut(bx(x,30.625,299.10,7.30,11.25,5.10),cyl((x,Y0,291),(0,0,1),2.2,16.))
 o=g.fuse(foot,seat).clean()
 assert held(o) and held(seat)
 return o
def make():
 m=records()
 def put(n,s,A=mat(),sku=None):
  k=m[n];k.update(s=mv(s,A),master=s,A=A,sku=sku or k['sku'])
 put('Guide',saddle(),sku='R95 guide with side pockets')
 for i,x in enumerate(kx):
  sku='2800-0004-0014'
  put('CapBolt'+str(i),oem(sku),T(x,Y0,308.15)@X(180)@T(0,0,14.),sku)
  # Seat on pocket roof with 0.25 axial insertion allowance and entrance from the screw side.
  put('CapNut'+str(i),oem('2812-0004-0007'),T(x,Y0,301.65-4.85)@X(90))
 return m
def check(m):
 a=m['Guide']['s'];b0=m['Keeper']['s']
 ret={'bodies':len(m),'guide':dict(volume=a.volume,bounds=box(a),valid=a.is_valid,solids=len(a.solids()))}
 p=bx(-61.,52.,301.,8.,112.,8.)
 ret['rail']={n:dict(clearance=q['s'].distance_to(p),overlap=common(q['s'],p))for n,q in m.items()if q['unit']=='slide'}
 print('SLIDE',ret['rail'],flush=True)
 fits={}
 for i in [0,1]:
  for prefix in ('CapNut','CapBolt'):
   n=prefix+str(i);o=m[n]['s']
   fits[n]=common(a,o)
  nut=m['CapNut'+str(i)]['s']
  entry=bx(kx[i],26.,299.225,7.,20.12,4.85)
  fits['straight_nut_corridor'+str(i)]=common(a,entry)
 print('fits',fits,flush=True)
 ret['fit_intersections']=fits
 # Verify with primitive full slot/tube, plus exact body of the frame and stop.
 ret['stops']={}
 for h,ext in [(0.,'Stop'),(28.,'Web')]:
  F=m[ext]['s'];z=1 if h else -1
  ret['stops'][ext]=[common(F,b.Pos(0,h+z*t,0)*a)for t in (0.,.25)]
 print('stops',ret['stops'],flush=True)
 report(D/'keeper95.json',ret)
 return ret
if __name__=='__main__':
 m=make();print('CAD',len(m),flush=True)
 R=packed(m,'95')
 view(R,'R95   /   Top-access keeper','28 mm slide    •    Two M4 cap screws    •    Threaded beam on upright deck supports','R95-dark.png',eye=(-.84,-.43,.59),dim=(1480,1040))
 r=check(m)

