"""Orthographic dark CAD views of actual components. Requires C++17 and Pillow. No synthesized geometry."""
from rig import *
import tempfile,subprocess,ctypes
from PIL import Image, ImageDraw, ImageFont
from pathlib import Path
SRC=r"""
#include <cmath>
#include <algorithm>
#include <vector>
#include <cstdint>
using namespace std;
extern "C" void render(int w,int h,int n,int id,const float* v,const int* f,const float* c,float* z,unsigned char* rgb,int* ids) {
 for(int i=0;i<n;i++){
   const float* p=v+3*f[i*3]; const float* q=v+3*f[i*3+1];const float* r=v+3*f[i*3+2];
   int x0=max(0,(int)floor(min({p[0],q[0],r[0]}))),x1=min(w-1,(int)floor(max({p[0],q[0],r[0]})));
   int y0=max(0,(int)floor(min({p[1],q[1],r[1]}))),y1=min(h-1,(int)floor(max({p[1],q[1],r[1]})));
   if(x0>x1||y0>y1) continue;
   float ax=q[0]-p[0],ay=q[1]-p[1],az=q[2]-p[2],bx=r[0]-p[0],by=r[1]-p[1],bz=r[2]-p[2],det=ax*by-ay*bx;
   if(abs(det)<1.e-8) continue;
   float nx=ay*bz-az*by,ny=az*bx-ax*bz,nz=det;
   float d=copysignf(1.f/sqrt(nx*nx+ny*ny+nz*nz),nz);
   nx*=d;ny*=d;nz*=d;
   float key=max(0.f,-.386f*nx-.589f*ny+.709f*nz),fill=max(0.f,.91f*nx+.25f*nz-.30f*ny);
   float spec=pow(max(0.f,-.252f*nx-.355f*ny+.900f*nz),36.f);
   float edge=pow(1.f-nz,3.f);
   float shade=.44f+.53f*key+.20f*fill+.09f*nz;
   unsigned char a[3];
   for (int j=0;j<3;j++) a[j]=(unsigned char)clamp(c[j]*shade+(42.f+6*j)*spec+edge*(8.f+4*j),0.f,255.f);
   float inv=1.f/det;
   for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
    float tx=x+.5f-p[0],ty=y+.5f-p[1];
    float A=(tx*by-ty*bx)*inv,B=(ax*ty-ay*tx)*inv;
    if(A<-.00001f||B<-.00001f||A+B>1.00001f) continue;
    int t=y*w+x;float dep=p[2]+A*az+B*bz;
    if(dep>z[t]){z[t]=dep;ids[t]=id;for(int j=0;j<3;j++)rgb[t*3+j]=a[j];}
   }
 }
}
extern "C" void finish(int w,int h,float scale,const float* z,const int* ids,unsigned char* rgb){
 int ds[4]={-1,1,w,-w};
 vector<int> oo;
 for(int i=0;i<36;i++){float a=i*2.399963f;float r=scale*(.6f+11.0f*(i/35.f)*(i/35.f));oo.push_back((int)roundf(r*cosf(a))+w*(int)roundf(r*sinf(a)));}
 for(int y=1;y<h-1;y++)for(int x=1;x<w-1;x++){
  int t=y*w+x;if(!ids[t])continue;
  bool edge=false,dark=false;for(int u:ds){edge|=ids[t]!=ids[t+u];dark|=(z[t+u]-z[t]>2.0f);}
  float ao=0;
  for(int u:oo){if(t+u<0||t+u>=w*h)continue;float v=(z[t+u]-z[t])/scale;if(v>1.8f&&v<40.f&&ids[t+u]!=ids[t])ao+=min(1.f,(v-1.8f)/3.f)*min(1.f,15.f/v);}
  float b=(dark?.52f:edge?.72f:1.f)*(1.f-.48f*ao/oo.size());
  for(int i=0;i<3;i++)rgb[t*3+i]=(unsigned char)(b*rgb[t*3+i]);
 }
}
"""
@functools.lru_cache(None)
def native():
 with tempfile.TemporaryDirectory()as td:
  path=Path(td)/'studio.so'
  subprocess.run(['c++','-std=c++17','-O3','-shared','-fPIC','-x','c++','-','-o',str(path)],input=SRC,text=True,check=True)
  mod=ctypes.CDLL(str(path))
  mod.render.argtypes=[ctypes.c_int]*4+[ctypes.c_void_p]*6;mod.render.restype=None
  mod.finish.argtypes=[ctypes.c_int]*2+[ctypes.c_float]+[ctypes.c_void_p]*3;mod.finish.restype=None
  return mod
def unit(a):return np.array(a)/np.linalg.norm(a)
def font(n,b=False):
 p=Path('/usr/share/fonts/truetype/dejavu')/('DejaVuSans-Bold.ttf'if b else'DejaVuSans.ttf')
 return ImageFont.truetype(str(p),int(n))
def basis(eye,up):
 view=unit(eye);right=unit(np.cross(up,view));down=unit(np.cross(right,view))
 return np.stack([right,down,view])
def scale_frame(d,B,W,H,pad):
 b=ext([bb(points(hull(t['key']),t['T'])@B.T) for t in d.values()])
 cen=b.mean(0);span=b[1]-b[0]
 return cen,min((W-2*pad)/span[0],(H-2*pad)/span[1])
def image(d,eye=(.92,-1.52,.87),up=(0,0,1),size=(1800,1220),aa=2,focus=None,span=None,colors=None,pad=35,bg=(14,22,32)):
 B=basis(eye,up);w,h=[int(z*aa)for z in size]
 mid,s=scale_frame(d,B,w,h,pad*aa)
 if focus is not None:mid=B@np.array(focus)
 if span is not None:s=w/span
 rgb=np.full((h,w,3),bg,np.uint8);z=np.full((h,w),-1.e15,np.float32);ids=np.zeros((h,w),np.int32)
 n=native();project=np.array([w/2,h/2,0])-mid*s;sB=B.T*s
 bykey={}
 for i,(name,t)in enumerate(d.items()):bykey.setdefault(t['key'],[]).append((i+1,name,t))
 for k,items in bykey.items():
  v,f=verts(k);f=np.ascontiguousarray(f,np.int32)
  for i,name,g in items:
   M=np.array(g['T']);p=np.ascontiguousarray(v@(M[:3,:3].T@sB)+(M[:3,3]@sB+project),np.float32)
   hx=(colors or {}).get(name,g['col']);col=np.array([int(hx[i:i+2],16)for i in [1,3,5]],np.float32)
   n.render(w,h,len(f),i,*[vv.ctypes.data for vv in (p,f,col,z,rgb,ids)])
 n.finish(w,h,s,z.ctypes.data,ids.ctypes.data,rgb.ctypes.data)
 return Image.fromarray(rgb).resize(size,Image.Resampling.LANCZOS)
def sheet(snapshot,title,subtitle,status='ENGINEERING REVIEW   /   HOLD',footer='9225    /    RAGNAR V2',tag='#ffa767',credit='Orthographic view of CAD solids'):
 w,h=snapshot.size
 S=w/1800;new=Image.new('RGB',(w,h+round(210*S)),(14,22,32));draw=ImageDraw.Draw(new)
 def put(x,y,t,col,sz,b=False,a='la'):
  draw.text((round(x*S),round(y*S)),str(t),col,font=font(S*sz,b),anchor=a)
 put(55,26,footer,'#62d8cf',19,True);put(1745,26,status,tag,19,True,'ra')
 put(52,59,title,'#eef3f9',40,True)
 draw.line((55*S,126*S,1745*S,126*S),'#405463',max(1,round(S)))
 new.paste(snapshot,(0,round(130*S)))
 y=h/S+139
 draw.line((55*S,y*S,1745*S,y*S),'#405463',max(1,round(S)))
 put(55,y+21,subtitle,'#bdceda',21)
 put(1745,y+21,credit,'#7fa4b9',18,False,'ra')
 return new
def initial():
 d=scene(base())
 p=Path('views');p.mkdir(exist_ok=True)
 sheet(image(d), 'Recovered assembly  ·  Pollen down','K04B/T10    /    J211-C    /    Y06 + Y08    /    H12B        ·        804 placements        ·        Transfer absent',footer='9225    /    RAGNAR V2    /    00').save(p/'00-origin.png')
 print('saved 00-origin')
 cut={n:q for n,q in d.items()if not (n[0]=='K'and ('_R' in n or n.startswith(('K/FR','K/RR','K/RailR','K/TieR','K/REV_Expansion'))))}
 sheet(image(cut,eye=(0,-1,0),size=(1800,1000)),'Right side  ·  chassis components hidden','Pollen down   /   yaw 0°   /   hood −20°        ·        Empty space below the yaw deck is under review',footer='9225    /    RAGNAR V2    /    00').save(p/'00-section.png')
if __name__=='__main__':initial()

