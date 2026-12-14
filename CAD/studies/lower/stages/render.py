"""Dark inspection view from actual restored CAD tessellation."""
from pathlib import Path
import json,sys
P=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
import build123d as b,numpy as np
from cadbank import mesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
solid=b.import_brep(str(P/'D35-coupon-Nectar-HOLD.brep'))
v,f,m=mesh(solid,.45,.7)
u=np.array([.914,.406,0]);u/=np.linalg.norm(u)
d=np.array([.22,-.47,.86]);d-=u*np.dot(d,u);d/=np.linalg.norm(d);w=np.cross(u,d)
c=v@np.stack((u,d,w),axis=1);ts=c[f];zz=np.mean(ts[:,:,2],axis=1)
n=np.cross(ts[:,1,:]-ts[:,0,:],ts[:,2,:]-ts[:,0,:]); n/=np.maximum(1e-12,np.linalg.norm(n,axis=1)[:,None])
lum=np.clip(.48+.52*np.abs(n@np.array([-.22,.67,.71])),0,1)
groups=np.tile(np.array([.34,.67,.76]),(len(f),1))
allc=groups*lum[:,None]
seq=np.argsort(zz)
fig,ax=plt.subplots(figsize=(9,6),layout='constrained',facecolor='#0e1622')
ax.set_facecolor('#0e1622'); ax.add_collection(PolyCollection(ts[seq,:,:2],facecolor=allc[seq],edgecolors='none',rasterized=True))
ax.update_datalim(c[:,:2]);ax.autoscale_view();ax.set_aspect('equal');ax.axis('off')
fig.suptitle('RAGNAR 9225 / D35 roller-drive coupon',fontsize=20,fontweight='bold',color='#e8f1fa')
ax.set_title('Nectar position · exact rollers, bearings and 24T gears · 20T envelopes · NOT FOR CUT',fontsize=10,color='#9db4c8')
fig.savefig(P/'D35-inspection-dark.png',dpi=160,facecolor='#0e1622')
print('triangles',len(f),'missing face triangulation',m,flush=True)
