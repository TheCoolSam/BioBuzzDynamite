"""C24: one moving contact face, one stationary guide. No inferred traction."""
from design import *
config=json.load(open(Path(__file__).parent/'study.json'))
H=np.array(config['rocker_origin'],float);L=config['arm_center'];r=config['nose_radius'];xx=np.r_[H,L,r]
A=np.array(config['plate_base'],float);D=np.array(config['plate_top'],float)
guide_v=unit(D-A)
guide_n=perp(guide_v)*-1
seat=config['support_z'];cap=config['support_radius'];arc=config['arc_deg'];home=config['cam_home']
def line(a,b,step):
 return np.linspace(a,b,math.ceil(mag(b-a)/step)+1)
def path(name,p=20,step=.4,drop=0.):
 R,a,s=pp(name);R-=drop;z=seat+R
 # guide line offset and intersection with wheel cylinder
 h=A-R*guide_n
 start=h+guide_v*((z-h[1])/guide_v[1])
 proj=guide_v@(O-h);d=guide_n@(O-h)
 meet=h+guide_v*(proj-np.sqrt((48+R)**2-d*d))
 theta=-ang(O-meet)
 last=contact(2*(R+drop),s)[-1,1]+P['neutral']+p
 def run(a,b):return O+(48+R)*cs(180-np.linspace(a,b,max(2,math.ceil(abs(rad(b-a))*(48+R)/step)+1)))
 # vertical supply, drive onto ramp, slide, around rotor, engaged overlap, remainder
 return line(np.array([0,RA0-R]),np.array([0,z]),step),line(np.array([0,z]),start,step),line(start,meet,step),run(theta,a+p),run(a+p,a+p+config['engage_deg'][name]),run(a+p+config['engage_deg'][name],last)
RA0=124.
def motion(name,p=20,step=.4,drop=0.):
 R,_,_=pp(name);R-=drop;feed,meter,slide,onwheel,engaged,release=path(name,p,step,drop)
 Bs=[meter,slide,onwheel,engaged]
 vs=[cs(np.zeros(len(meter))-90),np.tile(guide_n,(len(slide),1)),unit(O-onwheel),unit(O-engaged)]
 ks=[trajectory(xx,b,v,R) for b,v in zip(Bs,vs)]
 return ks
def cam_outline(step=1):
 return np.vstack((config['spine'],np.array([L,0])+r*cs(np.linspace(arc[0],arc[1],round((arc[1]-arc[0])/step)+1)),config['back']))
def transform(outline,ang):
 return H+outline[...,0,None]*cs(ang)+outline[...,1,None]*perp(cs(ang))
if __name__=='__main__':
 for name in names:
  R,a,s=pp(name)
  for p in [-22,-20,0,20,22]:
   pth=path(name,p)
   ks=motion(name,p)
   print(name,p, 'center at guide',pth[1][-1].round(2),'meet',pth[2][-1].round(2),'arm to contact/end',np.round([ks[0][0,0],ks[-1][-1,0]],2))
   if p==20:
    for k in ks:print('min',k.min(0).round(2),'max',k.max(0).round(2))
