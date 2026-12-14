"""Dark CAD review. All silhouettes are projected or exploded CAD meshes. Leads in the service view are fit reserves only."""
import os,json,math
from pathlib import Path
from space import scn,ent,C,R,dot,paths
from raster import *
import raster as rr
NATIVE=rr.RASTER
rr.RASTER=NATIVE.replace(' for(int y=1;y<h-1;y++)for(int x=1;x<w-1;x++){',' if(n<0) for(int y=1;y<h-1;y++)for(int x=1;x<w-1;x++){')
TURQ='#4ce9ca';ARM='#84a7c8';BODY='#6da2e1';HOLD='#fcaf5d';GREY='#93abbc'
def parts(which='installed',pose=0.,slide=0.,lift=0.):
 if which=='template':
  with np.load('plate.npz')as a:
   yield 'Y08plate','#819bb6',a['v'],a['f']
  return
 if which!='exploded':
  for n,p in scn('y06teeth')[0].items():
   if n=='YawBase':
    with np.load('plate.npz')as a:
     yield 'Y08plate','#778fa9',a['v'],a['f']
    continue
   if which=='installed'and n in ('Deck',):continue
   v,f,m,t=ent(('y06teeth',n));w=dot(v,m)
   if p.get('unit')=='tower':w=w@R(pose).T
   if p.get('unit')=='yawpin':w=(w-np.array([-89.98796054651025,86.03729979886467,0.]))@R(-pose*140/26).T+np.array([-89.98796054651025,86.03729979886467,0.])
   c='#ef7747'if n=='YawGear'else HOLD if n=='YawPin' else '#4b6985'if n=='Deck'else p['hex']
   yield n,c,w,f
 if which=='service':
  for n,p in scn('h12')[0].items():
   v,f,m,t=ent(('h12',n));w=dot(v,m)@R(pose).T
   c='#53728b' if 'Tower'in n else '#7a8a9f'if 'Foot'in n else '#4a6178'
   yield n,c,w,f
 for n,p in scn('sense')[0].items():
  v,f,m,t=ent(('sense',n));w=dot(v,m)
  if which=='exploded':
   exp={'Rotor':70,'Insert0':70,'Body':37,'Insert1':37,'Insert2':37,'Bearing1':25,'Bearing0':18,'Lid':6,'Insert3':6,'Insert4':6,'Housing':-17,'Hexrotor':-17,'Disc':-31,'Axial':-38,'Clamp0':-29,'Clamp1':-29,'Seat0':-40,'Seat1':-40}
   w[:,2]+=exp[n]
  if which=='service':
   if n in ('Disc','Axial','Clamp0','Clamp1'):continue
   if n in ('Rotor','Hexrotor','Insert0'):w=(w-m[:,3])@R(-pose*140/32).T+m[:,3]
   w+=m[:,3]*slide/129.25+[0.,0.,lift]
  c=({'Rotor':TURQ,'Body':BODY,'Lid':'#aec3d6','Housing':'#4a668b','Disc':HOLD,'Axial':'#d3dce4'}).get(n,p['hex'])
  yield n,c,w,f
def view(w,h,look,which,pose=0.,slide=0.,lift=0.,scale=2,zoom=1.,center=None):
 x=unit(look);u=unit(np.cross([0.,0.,1.],x));v=np.cross(u,x);mat=np.array([u,v,x]).T
 lit=unit(x*.54-u*.46-v*.79);fill=unit(x*.48+u*.81-v*.25)
 arr=[];base=[]
 for n,c,p,f in parts(which,pose,slide,lift):
  b=p@mat;arr.extend([b.min(axis=0),b.max(axis=0)]);base.extend([p.min(axis=0),p.max(axis=0)])
 a=np.array(arr);b0,b1=a.min(0),a.max(0);ctr=(b0+b1)/2 if center is None else np.array(center)@mat
 fac=.974*min(w/(b1[0]-b0[0]),h/(b1[1]-b0[1]))*zoom
 W,H=w*scale,h*scale;depth=np.full((H,W),-1e6,np.float32);img=np.zeros((H,W,3),np.uint8);img[:]=rgb(BG);ids=np.zeros((H,W),np.int32)
 fn=native()
 for i,(n,col,p,f) in enumerate(parts(which,pose,slide,lift),1):
  for j in range(0,len(f),45000):
   tr=p[f[j:j+45000]]
   normal=np.cross(tr[:,1]-tr[:,0],tr[:,2]-tr[:,0]);normal/=np.maximum(1.e-9,np.linalg.norm(normal,axis=1)[:,None]);normal*=np.where((normal@x)[:,None]<0,-1.,1.)
   lum=.53+.49*np.clip(normal@lit,0,1)+.17*np.clip(normal@fill,0,1);glint=(np.clip(normal@unit(x+lit),0.,1.)**25)*23
   color=np.clip(lum[:,None]*rgb(col)+glint[:,None],0,255)
   t=tr@mat;t[:,:,:2]=(t[:,:,:2]-ctr[:2])*fac*scale+[W/2,H/2]
   z=np.column_stack((t.reshape(-1,9),color,np.full(len(t),i))).astype(np.float32)
   fn(W,H,len(t),z.ctypes.data,depth.ctypes.data,img.ctypes.data,ids.ctypes.data)
 fn(W,H,-1,z.ctypes.data,depth.ctypes.data,img.ctypes.data,ids.ctypes.data)
 for sd in (2.8,10.):
  dz=gaussian_filter(np.where(ids>0,depth,0),sd)/np.maximum(.001,gaussian_filter((ids>0).astype(np.float32),sd))
  occ=np.where(ids>0,np.clip(dz-depth-.3,0.,3.)/3.,0.)
  img[:]=(img.astype(np.float32)*(1.-.15*occ[:,:,None])).astype(np.uint8)
 def proj(p):return ((np.array(p)@mat-ctr)[:2]*fac+np.array([w*.5,h*.5])).round().astype(int)
 return Image.fromarray(img).resize((w,h),Image.Resampling.LANCZOS),proj
def text(d,x,y,t,s=24,clr=FG,bold=False,anchor='la'):
 d.text((x,y),t,font=ft(s,bold),fill=clr,anchor=anchor)
def line(d,p,q,width=2,c=RULE): d.line((p,q),fill=c,width=width)
def base(t,st='  01  /  02'):
 im=Image.new('RGB',(1980,1190),BG);d=ImageDraw.Draw(im)
 text(d,55,32,'9225    /    DYNAMITE SOCIAL CLUB',22,SEA,True)
 text(d,1920,32,'RAGNAR      /      Y08      /    '+st,22,MUTED,False,'ra')
 text(d,55,84,t,48,FG,True);line(d,(55,167),(1920,167))
 line(d,(55,1104),(1920,1104));text(d,55,1130,'Geometry study   •   Unpowered fit, backlash and return-to-home checks still required.',23,MUTED)
 text(d,1920,1130,'NOT FOR FABRICATION',22,GOLD,True,'ra')
 return im,d
def board():
 im,d=base('A compact follower for the yaw ring')
 left,pa=view(1040,753,(.46,-1.16,1.24),'installed')
 right,pb=view(475,824,(.47,-1.8,-.46),'exploded')
 im.paste(left,(35,239));im.paste(right,(1100,238))
 line(d,(1090,190),(1090,1080))
 text(d,55,193,'01    Fixed chassis plate',28,FG,True)
 text(d,1125,193,'02    Removable sensor cassette',28,FG,True)
 for x,txt,color in [(60,'26T Axon drive',HOLD),(362,'140T yaw ring','#ef7747'),(640,'32T passive follower',TURQ)]:
  d.ellipse((x,1010,x+15,1025),fill=color);text(d,x+27,1003,txt,24,FG,True)
 text(d,60,1057,'Deck and upper assembly hidden to expose the two gear meshes.',23,MUTED)
 for y,head,s1,s2,col in [(288,'One-piece print','Gear, shoulder and','stub for a ½″ hex bore',TURQ),(505,'Bearing pair','Two extra bearings','17 × 23 × 4 mm',FG),(654,'Keyed feet','Route side loads','into the fixed plate.',BODY),(789,'AndyMark am-5200','Original STEP body,','no ⅜″ insert.',FG),(934,'Axial catch','Light end disc and','M4 button screw',HOLD)]:
  text(d,1588,y,head,24,col,True);text(d,1588,y+36,s1,21,MUTED);text(d,1588,y+64,s2,21,MUTED)
 im.save('Y08-ring.png')
if __name__=='__main__':board()
