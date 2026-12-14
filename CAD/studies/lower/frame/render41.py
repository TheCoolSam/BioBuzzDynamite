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
fig,axs=plt.subplots(ncols=2,figsize=(10,5),facecolor='#101825',layout='constrained')
for ax,k,name in zip(axs,['R_rear','L_front'],['RIGHT · REAR GUIDE','LEFT · FRONT GUIDE']):
 a=b.import_brep(str(D/f'D41-{k}-with-size-poses-HOLD.brep'))
 u=np.array([.9,.57,0]);u/=np.linalg.norm(u);q=np.array([-.26,.48,.79]);q-=u*(q@u);q/=np.linalg.norm(q);w=np.cross(u,q)
 v,f,g=mesh(a,.15,.5);p=v@np.stack([u,q,w],axis=1);s=p[f]
 normal=np.cross(s[:,1,:]-s[:,0,:],s[:,2,:]-s[:,0,:]);normal/=np.maximum(1.e-10,np.linalg.norm(normal,axis=1)[:,None]);lum=.42+.58*abs(normal@np.array([-.55,.23,.79]))
 colors=lum[:,None]*np.array([.33,.73,.76]);ii=np.argsort(s[:,:,2].mean(axis=1))
 ax.add_collection(PolyCollection(s[ii,:,:2],facecolor=colors[ii],edgecolors='none'))
 ax.update_datalim(p[:,:2]);ax.autoscale_view();ax.set_aspect('equal');ax.axis('off');ax.set_title(name,color='#c2cede')
fig.suptitle('RAGNAR 9225 · D41 CAD brackets\nPackaging study, not for fabrication',fontsize=19,color='#e5edf4',fontweight='bold')
fig.savefig(D/'D41-bracket-inspection-dark.png',dpi=150,facecolor='#101825')
