"""H12 orthographic service and actual planar section from the 284-part Build123d display triangles."""
from mechanical12 import *
from types import SimpleNamespace
from raster import Draw,ft,BG,FG,MUTED,SEA,OR,GOLD,RULE,COLORS
from PIL import Image,ImageDraw
COLORS['bridge']='#55d3cd';COLORS['bronze']='#ffbd67';COLORS['aqua']='#54859b'
SL=21.697676807541384
class Model:
 diam=96
 def positioned(self,slide,pitch,yaw,pick=None):
  M=setup(slide,pitch)
  for name,q in P.items():
   item=SimpleNamespace(name=name,tint=q['tint'],unit=q['unit'],part=q['id'])
   if not pick or pick(item):
    trj=np.linalg.inv(m0)@M[name]
    loc=SimpleNamespace(wrapped=SimpleNamespace(Transformation=lambda a=trj:SimpleNamespace(Value=lambda i,j:float(a[i-1,j-1]))))
    yield item,loc
class Cached(Draw):
 def mesh(self,k,name):return verts(k),L['f'+k]
def section(a,y=64.):
 v=mesh(a,np.linalg.inv(m0)@setup(SL,0.)[a]);f=L['f'+P[a]['id']];faces=v[f]
 cut=[]
 for tri in faces[(faces[:,:,1].min(1)<y)&(faces[:,:,1].max(1)>=y)]:
  pts=[]
  for i,j in ((0,1),(1,2),(2,0)):
   if (tri[i,1]<y)==(tri[j,1]<y):continue
   z=tri[i]+(y-tri[i,1])/(tri[j,1]-tri[i,1])*(tri[j]-tri[i])
   pts.append(z[[0,2]])
  if len(pts)==2:cut.append(pts)
 return np.array(cut)
def field(k,x0,x1,z0,z1,q):
 w=round((x1-x0)*q);h=round((z1-z0)*q);lines=section(k);arr=np.zeros((h,w),bool)
 for j,z in enumerate(z1-(np.arange(h)+.5)/q):
  sel=lines[(lines[:,:,1].min(1)<z)&(lines[:,:,1].max(1)>=z)]
  hits=sel[:,0,0]+(z-sel[:,0,1])/(sel[:,1,1]-sel[:,0,1])*(sel[:,1,0]-sel[:,0,0])
  assert len(hits)%2==0,(k,j,hits)
  px=np.clip(np.round((np.sort(hits)-x0)*q).astype(int),0,w)
  for i,n in px.reshape(-1,2):arr[j,i:n]=True
 return arr
def make():
 W,H=1400,1740;im=Image.new('RGB',(W,H),BG);d=ImageDraw.Draw(im)
 def write(x,y,t,pt,col=FG,b=False,align='la',lim=1280):
  f=ft(pt,b)
  if d.textlength(t,f)>lim:f=ft(int(pt*lim/d.textlength(t,f)),b)
  d.text((x,y),t,anchor=align,fill=col,font=f)
 def line(x,y,xx,yy,c=RULE,w=2):d.line((x,y,xx,yy),fill=c,width=w)
 def ring(x,y,rad,c):d.ellipse((x-rad,y-rad,x+rad,y+rad),outline=c,width=4)
 write(57,36,'9225     /     RAGNAR     •     H12',23,SEA,True)
 write(W-57,36,'FIT STUDY    /    DO NOT CUT YET',23,GOLD,True,'ra')
 write(53,94,'Two level guides, one straight bridge',54,FG,True)
 write(57,179,'Rear view along the rods. Rear hardware and side frames hidden for clarity.',30,MUTED)
 line(57,242,W-57,242)
 rd=Cached(Model())
 def view(q):
  return q.unit=='slide' and not q.name.startswith(('Yoke','Embed')) or q.name.startswith(('Guide_rod_', 'Front_shoe_', 'GuideFix_Front_shoe_'))
 img,pr=rd.view(1120,658,(-1.,0.,0.),SL,scale=2,pick=view)
 X,Y=140,275;im.paste(img,(X,Y))
 def xy(y,z):
  x,t=pr((0.,y,z));return X+int(x),Y+int(t)
 x1,z=xy(64.,6.);x2,_=xy(-64.,6.)
 for x in (x1,x2):
  line(x,z-30,x,268,FG,2);line(x-12,268,x+12,268,FG,2);ring(x,z,28,FG)
 line(x1+10,268,x2-10,268,FG,2)
 d.rectangle((W/2-140,247,W/2+140,286),fill=BG)
 write(W/2,249,'128 mm centers',27,FG,True,'ma')
 for i in (-1.,1.):
  for v0 in (-4.,9.):
   x,y=xy(i*45.5,v0);ring(x,y,32,GOLD if i<0 else SEA)
 x,y=xy(-45.5,-4.);line(x+34,y,x+92,y,GOLD,3);line(x+92,y,x+92,y+81,GOLD,3)
 write(x+109,y+48,'Axon side',27,GOLD,True,lim=W-66-x-109)
 write(57,953,'Install the four marked screws before the servo.',34,FG,True)
 write(57,1008,'Once the Axon is in, it blocks a straight driver to the two gold circles on its side.',27,MUTED)
 line(57,1074,W-57,1074)
 write(57,1115,'Section through one guide rod',37,FG,True)
 write(W-57,1121,'NECTAR   /   Y +64 mm',22,SEA,True,'ra')
 q=22;x0,x1,z0,z1=-214.,-108.,-11.,17.
 field0=np.zeros((round((z1-z0)*q),round((x1-x0)*q),3),np.uint8);field0[:]=[18,36,51]
 palette=[('Front_shoe_1',(73,124,150)),('Rear_shoe_1',(73,124,150)),('Orange_1',(236,102,55)),('Bridge12',(91,211,203)),('Bronze_1',(255,204,113)),('Guide_rod_1',(169,187,205))]
 for k,c in palette:
  arr=field(k,x0,x1,z0,z1,q);assert arr.sum()>80,k
  field0[arr]=c
 ww=1286;hh=round(ww*(z1-z0)/(x1-x0));Y=1185
 im.paste(Image.fromarray(field0).resize((ww,hh),Image.Resampling.LANCZOS),(57,Y))
 write(57,1551,'Blind socket',25,'#82bad8',True)
 write(345,1551,'Bridge',25,SEA,True)
 write(557,1551,'Bushing',25,GOLD,True)
 write(785,1551,'Carriage',25,OR,True)
 write(1077,1551,'Ø6 mm rod',25,'#a9bbcd',True)
 write(57,1615,'The rear socket comes off first. Both plain rods then slide out toward the rear.',27,FG)
 write(57,1666,'Dry fit required: flange thickness, rod alignment and servo load are not verified.',26,MUTED)
 im.save('level12.png');im.thumbnail((700,870));im.save('preview.png')
if __name__=='__main__':make()
