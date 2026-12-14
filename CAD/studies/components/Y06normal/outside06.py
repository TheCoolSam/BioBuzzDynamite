"""Stream projected triangles from the four independent CAD exports. No geometry, transforms, or components invented."""
from pathlib import Path
from raster import *
import raster as rr
import json,os
from hashlib import sha256
from collections import Counter
def layers():
 sets=['k03','y06','h09',os.getenv('INTAKE_MODEL','p12')]
 path=Path(os.getenv('RGN_DISPLAY_ROOT','/tmp'));sums={}
 for s in sets:
  base=path/('rgn_'+s);M=json.loads((base/'parts.json').read_text())
  sums[s]={k:sha256((base/k).read_bytes()).hexdigest() for k in ('parts.json','display.npz')}
  lib=np.load(base/'display.npz')
  print(s,len(M),flush=True)
  for n,v in M.items():
   key=v['id'];tr=np.array(v.get('Stowed',v.get('M')))[:3,:]
   p=lib['v'+key];ff=lib['f'+key]
   col=v['hex']
   if n in ('GLR','GLF','GRR','GRF'):col='#6adae0'
   if n in ('RL_barrel','RR_barrel'):col='#d39448'
   if s=='k03' and n.startswith('Guard_'):col='#667c90'
   if n=='YawBase':col='#c3d0d9'
   yield n,s,col,tr,p,ff
  lib.close()
 Path('outside06.sources.json').write_text(json.dumps(sums,indent=1))
def render(w,h,look,scale=2):
 # Stream mesh chunks through the provided CPU rasterizer; all edges added once at the end.
 R=rr.RASTER;head=' for(int y=1;y<h-1;y++)for(int x=1;x<w-1;x++){'
 rr.RASTER=R.replace(head,' if(n<0)'+head);fn=native()
 x=unit(look);u=unit(np.cross([0.,0.,1.],x));v=np.cross(u,x);mat=np.array([u,v,x]).T
 lit=unit(x*.57-u*.54-v*.78);fill=unit(x*.4+u*.8-v*.3)
 phy=[];proj=[]
 for n,s,col,Q,p,f in layers():
  a=p@Q[:,:3].T+Q[:,3]
  b=a@mat
  phy.extend([a.min(axis=0),a.max(axis=0)]);proj.extend([b.min(axis=0),b.max(axis=0)])
 B=np.array(proj);b0,b1=B.min(0),B.max(0);ctr=(b0+b1)/2
 fac=.973*min(w/(b1[0]-b0[0]),h/(b1[1]-b0[1]));print('bounds',np.min(phy,0),np.max(phy,0),'scale',fac,flush=True)
 Path('outside06.datum.json').write_text(json.dumps(dict(AABB=[np.min(phy,0).tolist(),np.max(phy,0).tolist()],view=look),indent=1))
 W,H=w*scale,h*scale;depth=np.full((H,W),-1e6,np.float32);img=np.zeros((H,W,3),np.uint8);img[:]=rgb(BG);ids=np.zeros((H,W),np.int32)
 for i,(n,s,col,Q,p,f)in enumerate(layers(),1):
  a=p@Q[:,:3].T+Q[:,3];nlow=n.lower()
  for j0 in range(0,len(f),41000):
   tr=a[f[j0:j0+41000]]
   normal=np.cross(tr[:,1]-tr[:,0],tr[:,2]-tr[:,0]);normal/=np.maximum(1.e-9,np.linalg.norm(normal,axis=1)[:,None]);normal*=np.where((normal@x)[:,None]<0,-1.,1.)
   lum=.56+.49*np.clip(normal@lit,0,1)+.19*np.clip(normal@fill,0,1)
   gleam=(np.clip(normal@unit(x+lit),0.,1.)**30)*25
   color=np.clip(lum[:,None]*rgb(col)+gleam[:,None],0,255)
   if 'rhino_' in nlow:
    mp=p[f[j0:j0+41000]].mean(axis=1)
    radial=np.linalg.norm(mp[:,:2],axis=1);band=(radial<42)&(radial>39)
    color[band]=np.clip(lum[band,None]*rgb('#ee774e')+gleam[band,None],0,255)
   t=tr@mat;t[:,:,:2]=(t[:,:,:2]-ctr[:2])*fac*scale+[W/2,H/2]
   z=np.column_stack((t.reshape(-1,9),color,np.full(len(t),i))).astype(np.float32)
   fn(W,H,len(t),z.ctypes.data,depth.ctypes.data,img.ctypes.data,ids.ctypes.data)
 fn(W,H,-1,z.ctypes.data,depth.ctypes.data,img.ctypes.data,ids.ctypes.data)
 for sd in (2.8,10.):
  dz=gaussian_filter(np.where(ids>0,depth,0),sd)/np.maximum(.001,gaussian_filter((ids>0).astype(np.float32),sd))
  occ=np.where(ids>0,np.clip(dz-depth-0.3,0.,3.)/3.,0.)
  img[:]=(img.astype(np.float32)*(1.-.14*occ[:,:,None])).astype(np.uint8)
 return Image.fromarray(img).resize((w,h),Image.Resampling.LANCZOS)
if __name__=='__main__':
 render(1660,1010,(.85,-1.20,.75)).save('outside06.base.png')
