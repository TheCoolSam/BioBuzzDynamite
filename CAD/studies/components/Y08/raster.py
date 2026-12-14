# Deterministic orthographic renderer. Faces come from the CAD solid tessellation,
# not an illustration. The optional native helper only rasterizes triangles.
RASTER=r"""
#include <algorithm>
#include <cmath>
extern "C" void draw(int w,int h,int n,const float* tri,float* z,unsigned char* dst,int* ids){
 for(int i=0;i<n;++i){
  const float *p=tri+13*i;
  float x0=p[0],y0=p[1],ax=p[3]-x0,ay=p[4]-y0,bx=p[6]-x0,by=p[7]-y0,det=ax*by-ay*bx;
  if(std::abs(det)<1e-8f) continue;
  int a=std::max(0,(int)std::floor(std::min(x0,std::min(p[3],p[6]))));
  int b=std::min(w-1,(int)std::ceil(std::max(x0,std::max(p[3],p[6]))));
  int c=std::max(0,(int)std::floor(std::min(y0,std::min(p[4],p[7]))));
  int d=std::min(h-1,(int)std::ceil(std::max(y0,std::max(p[4],p[7]))));
  for(int y=c;y<=d;y++)for(int x=a;x<=b;x++){
   float tx=x+.5f-x0,ty=y+.5f-y0;
   float A=(tx*by-ty*bx)/det,B=(ax*ty-ay*tx)/det;
   if(A<-.00001f||B<-.00001f||A+B>1.00001f)continue;
   float dep=p[2]+A*(p[5]-p[2])+B*(p[8]-p[2]);int t=y*w+x;
   if(dep>z[t]){z[t]=dep;ids[t]=(int)p[12];for(int j=0;j<3;j++)dst[3*t+j]=(unsigned char)p[j+9];}
  }
 }
 for(int y=1;y<h-1;y++)for(int x=1;x<w-1;x++){
  int t=y*w+x;if(!ids[t])continue;
  bool edge=false,far=false;
  for(int i:{-1,1,w,-w}){edge|=(ids[t]!=ids[t+i]);far|=z[t+i]-z[t]>1.8;}
  for(int j=0;j<3;j++)dst[t*3+j]=std::min(255.f,dst[t*3+j]*(far?.5f:edge?.72f:1.f));
 }
}
"""
import numpy as np, os
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
import tempfile,subprocess,ctypes
from scipy.ndimage import gaussian_filter
from functools import lru_cache
@lru_cache
def native():
 with tempfile.TemporaryDirectory() as td:
  fn=Path(td)/'draw.so'
  subprocess.run(['c++','-O3','-std=c++17','-shared','-fPIC','-x','c++','-','-o',str(fn)],input=RASTER,text=True,check=True)
  lib=ctypes.CDLL(str(fn));lib.draw.argtypes=[ctypes.c_int]*3+[ctypes.c_void_p]*4;lib.draw.restype=None
  return lib.draw
BG='#0e1926';FG='#eef3f9';MUTED='#a6b6c8';SEA='#64d7d2';OR='#ff7047';GOLD='#f7bf6e';RULE='#2e4256'
COLORS={'gold':'#ffcb54','blue':'#3371cc','motor':'#414f62','silver':'#c2ceda','metal':'#778a9e','redmetal':'#ea5833','red':'#fe6940','reserve':'#ab875d','shaft':'#b3c0cc','white':'#e5ebf2','guide':'#889cb0','bolt':'#bac2ce','dark':'#42596e','spacer':'#8d9bab','bronze':'#d39a54','rubber':'#343f4d','aqua':'#58cfd7','amber':'#f7ad46','redreserve':'#ba7050','pollen':'#f4c24c','nectar':'#3773e6'}
def unit(l):return np.array(l)/np.linalg.norm(l)
def ft(s,bold=False):
 try:return ImageFont.truetype('DejaVuSans'+('-Bold' if bold else '')+'.ttf',s)
 except OSError:return ImageFont.load_default(size=s)
def rgb(clr):return np.array([int(clr[i:i+2],16) for i in (1,3,5)])
class Draw:
 def __init__(self,m):
  self.m=m;self.mem={};self.native=native()
 def mesh(self,sh,name=None):
  key=id(sh)
  if key not in self.mem:
   tmp=None
   if name in self.m.ps:
    q=self.m.ps[name]
    if q.sku in oem and q.kind in ('stock','stock_sub') and os.environ.get('RAGNAR_MESH_CACHE'):
     # Cache only non-custom original vendor subassembly meshes, never placements or modified solids.
     tmp=CACHE/(sha((q.sku+oem[q.sku][3]+str(q.kind)+str(name if q.kind=='stock_sub' or q.sku in ('2004-0025-0002','5203-2402-0001') else '')+'v0.07a0.20').encode())+'.npz')
     if tmp.exists():
      with np.load(tmp,allow_pickle=False) as ar:self.mem[key]=(ar['pts'],ar['idx'],sh)
      return self.mem[key][:2]
   from OCP.BRepMesh import BRepMesh_IncrementalMesh
   from OCP.BRep import BRep_Tool
   from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
   from OCP.TopExp import TopExp_Explorer
   from OCP.TopoDS import TopoDS
   from OCP.TopLoc import TopLoc_Location
   BRepMesh_IncrementalMesh(sh.wrapped,.07,False,.20,False)
   it=TopExp_Explorer(sh.wrapped,TopAbs_FACE);a=[];idx=[];missing=0
   while it.More():
    face=TopoDS.Face_s(it.Current());loc=TopLoc_Location()
    poly=BRep_Tool.Triangulation_s(face,loc);it.Next()
    if poly is None:
     missing+=1;continue
    tr=loc.Transformation();j=len(a)-1
    a.extend(poly.Node(i).Transformed(tr).Coord() for i in range(1,poly.NbNodes()+1))
    idx.extend(tuple(u+j for u in poly.Triangle(k).Get()) for k in range(1,poly.NbTriangles()+1))
   if missing:print('Display tessellation: missing faces',missing,name)
   if len(idx)==0:raise ValueError('Shape did not mesh')
   pts=np.array([tuple(k) for k in a],np.float32)
   self.mem[key]=(pts,np.array(idx,np.int32),sh)
   if tmp:
    scratch=tmp.with_suffix('.'+str(os.getpid())+'.npz')
    np.savez(scratch,pts=pts,idx=self.mem[key][1])
    scratch.replace(tmp)
  return self.mem[key][:2]
 def view(self,w,h,look,slide=21,pitch=0,yaw=0,pick=None,balls=(),boost=1.0,scale=1.7,local_view=False,shift=None,fac_override=None):
  x=unit(look[:3]);u=unit(np.cross([0,0,1],x));v=np.cross(u,x);mat=np.array([u,v,x]).T
  if len(look)==4:
   from scipy.spatial.transform import Rotation as Rotation
   Q=Rotation.from_rotvec(look[:3]).as_matrix()
   u,v,x=Q[0],Q[1],-Q[2];mat=np.array([u,v,x]).T
  scene=[]
  for part,loc in self.m.positioned(slide,pitch,yaw,pick):
   if local_view:loc=self.m.motion('tilt',slide,pitch,yaw).inverse()*loc
   if shift is not None:loc=shift(part)*loc
   scene.append((part.name,part.part,part.tint,loc))
  for ball,center in balls:
   ball_d=self.m.p['ball_d_and_slide'][ball][0]
   scene.append((ball,b.Solid.make_sphere(ball_d/2),ball.lower(),T(*center)))
  items=[];lit=unit(x*0.6-u*.65-v*.75);fill=unit(x*.2+u*.8-v*.4)
  for i,(name,sh,clr,l) in enumerate(scene,1):
   pts,idx=self.mesh(sh,name);t=l.wrapped.Transformation()
   p=np.array([[t.Value(j,k) for k in range(1,5)] for j in range(1,4)])
   f=pts@p[:,:3].T+p[:,3]
   tr=f[idx]
   n=np.cross(tr[:,1]-tr[:,0],tr[:,2]-tr[:,0]);n/=np.maximum(1.e-9,np.linalg.norm(n,axis=1)[:,None])
   if clr in ['pollen','nectar']:n=(tr.mean(axis=1)-p[:,3])/(ball_d/2)
   n*=np.where((n@x)[:,None]<0,-1.,1.)
   a=.51+.51*np.clip(n@lit,0,1)+.18*np.clip(n@fill,0,1)
   gleam=(np.clip(n@unit(x+lit),0,1)**32)*(10 if clr in ['rubber','dark','motor'] else 28)
   c=np.clip(a[:,None]*rgb(COLORS[clr])+gleam[:,None],0,255)
   # Keep the Rhino's molded tread geometry intact, pick a second color on its OEM core to show shaft registration.
   if name.startswith('Rhino'):
    local=pts[idx].mean(axis=1);rr=np.linalg.norm(local[:,:2],axis=1);rad=self.m.diam/2
    accent=(rr>rad-9.0)&(rr<rad-6.0)
    c[accent]=np.clip(a[accent,None]*rgb('#ff7749')+gleam[accent,None],0,255)
    face=rr<rad-10.0
    c[face]=np.clip(a[face,None]*rgb('#6e8399')+gleam[face,None],0,255)
   items.append(np.column_stack(((tr@mat).reshape(-1,9),c,np.full(len(c),i))).astype(np.float32))
  alltris=np.concatenate(items,0);p=alltris[:,:9].reshape((-1,3));amin=p.min(0);amax=p.max(0);ctr=.5*(amin+amax)
  scale=int(round(scale));fac=.965*min(w/(amax[0]-amin[0]),h/(amax[1]-amin[1]))*boost
  if fac_override:fac=fac_override
  def proj(a):return ((np.array(a)@mat-ctr)[:2]*fac+np.array([w*.5,h*.5])).round().astype(int)
  p[:,:2]=(p[:,:2]-ctr[None,:2])*fac*scale+[w*scale/2,h*scale/2]
  alltris[:,:9]=p.reshape(-1,9)
  sz=(h*scale,w*scale);depth=np.full(sz,-1e6,np.float32);img=np.zeros((*sz,3),np.uint8);img[:]=rgb(BG);ids=np.zeros(sz,np.int32)
  self.native(w*scale,h*scale,len(alltris),*(k.ctypes.data for k in [alltris,depth,img,ids]))
  # Screen-space shading is cosmetic; all silhouettes/visibility are from CAD geometry.
  for sd in [3.,12.]:
   dz=gaussian_filter(np.where(ids>0,depth,0),sd)/np.maximum(.001,gaussian_filter((ids>0).astype(np.float32),sd))
   occ=np.where(ids>0,np.clip(dz-depth-0.3,0.0,3.)/3.,0.)
   img[:]=(img.astype(np.float32)*(1.0-.13*occ[:,:,None])).astype(np.uint8)
  return Image.fromarray(img).resize((w,h),Image.Resampling.LANCZOS),proj
def header(im,title,sub,idx):
 d=ImageDraw.Draw(im);w=im.width
 d.text((60,34),'///',font=ft(27,True),fill=OR);d.text((112,35),'DYNAMITE  /  9225',font=ft(24,True),fill=FG);d.text((w-60,35),'RAGNAR     /     C23     /     '+idx,font=ft(24),fill=MUTED,anchor='ra')
 d.text((60,86),title,fill=FG,font=ft(51,True));d.text((60,158),sub,fill=MUTED,font=ft(28));d.line((60,219,w-60,219),fill=RULE,width=2)
 return d
def footer(im,note):
 d=ImageDraw.Draw(im);d.line((60,im.height-88,im.width-60,im.height-88),fill=RULE,width=2)
 d.text((60,im.height-63),note,fill=MUTED,font=ft(23));d.text((im.width-60,im.height-63),'FIT STUDY   /   DO NOT FABRICATE',fill=GOLD,font=ft(22,True),anchor='ra')
