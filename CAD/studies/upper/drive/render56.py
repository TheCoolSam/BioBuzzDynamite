import numpy as np,sys
from pathlib import Path
import build123d as b
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import mesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
D=Path(__file__).parent
a=b.import_brep(str(D/'R56-Pollen-first-contact-with-throat-HOLD.brep'))
v,f,g=mesh(a,.37,.68)
fig,axs=plt.subplots(ncols=2,figsize=(10.5,6),facecolor='#101825',layout='constrained')
for ax,top in zip(axs,[False,True]):
 u=np.array([.88,.48,0.]);u/=np.linalg.norm(u)
 q=np.array([-.35,.62,.72])if top else np.array([-.28,.51,.81]);q-=u*(q@u);q/=np.linalg.norm(q);w=np.cross(u,q)
 p=v@np.stack([u,q,w],axis=1);s=p[f]
 normal=np.cross(s[:,1,:]-s[:,0,:],s[:,2,:]-s[:,0,:]);normal/=np.maximum(1.e-10,np.linalg.norm(normal,axis=1)[:,None]);lum=.40+.60*abs(normal@np.array([-.55,.23,.79]))
 colors=lum[:,None]*np.where((v[f,2].mean(axis=1)>151)[:,None],np.array([.93,.69,.32])[None,:],np.array([.30,.69,.72])[None,:]);ii=np.argsort(s[:,:,2].mean(axis=1))
 ax.add_collection(PolyCollection(s[ii,:,:2],facecolor=colors[ii],edgecolors='none',rasterized=True))
 ax.update_datalim(p[:,:2]);ax.autoscale_view();ax.set_aspect('equal');ax.axis('off')
 ax.set_title('STATIONARY THROAT (TEAL) / ROTATING WHEELS (GOLD)'if not top else 'SAME PITCHED CAD — SUPPORTS INCOMPLETE',color='#c2cede',fontsize=9)
fig.suptitle('RAGNAR 9225 / R56 first upward handoff\nLocal packaging study, not for fabrication',fontsize=19,color='#e5edf4',fontweight='bold')
fig.savefig(D/'R56-first-handoff-dark.png',dpi=150,facecolor='#101825')
print(f'selected CAD faces {len(f)}, missing {g}',flush=True)
