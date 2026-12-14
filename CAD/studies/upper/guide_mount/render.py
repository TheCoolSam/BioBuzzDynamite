import sys,numpy as np
from pathlib import Path
import build123d as b
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import mesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
U=Path(__file__).parent
fig,axs=plt.subplots(1,2,figsize=(10,6),facecolor='#0f1623',layout='constrained')
u=np.array([.72,.69,0]);u/=np.linalg.norm(u);q=np.array([-.35,.45,.81]);q-=u*(q@u);q/=np.linalg.norm(q);w=np.cross(u,q)
for ax,tag,lim in zip(axs,('Pollen','Nectar'),(0,28)):
 B=b.import_brep(str(U/f'R93-{tag}-Saddle-HOLD.brep'))
 pal=np.array([[.31,.72,.75],[.96,.67,.32],[.63,.7,.84]])
 vl=[];fl=[];cl=[]
 for i,o in enumerate(B.solids()):
  v,f,missing=mesh(o,.12,.35);fl.append(f+sum(len(j)for j in vl));vl.append(v);cl.extend([pal[i]]*len(f))
 v=np.vstack(vl);f=np.vstack(fl);p=v@np.stack((u,q,w),axis=1);s=p[f]
 fN=np.cross(s[:,1]-s[:,0],s[:,2]-s[:,0]);fN/=np.maximum(1e-10,np.linalg.norm(fN,axis=1)[:,None])
 lum=.48+.52*abs(fN@np.array([-.36,.27,.83]))
 acol=np.asarray(cl);ii=np.argsort(s[:,:,2].mean(1))
 ax.add_collection(PolyCollection(s[ii,:,:2],facecolor=acol[ii]*lum[ii,None],edgecolors='none'))
 ax.update_datalim(p[:,:2]);ax.autoscale();ax.set_aspect('equal');ax.axis('off')
 ax.set_title(f'{tag.upper()} · guide position {lim} mm',fontsize=12,color='#cedce8')
fig.suptitle('RAGNAR 9225 / R93 side guide and keeper\nActual CAD · frame mount and complete hood still on hold',fontsize=19,color='#e7eff6',fontweight='bold')
fig.savefig(U/'R93-saddle-dark.png',dpi=150,facecolor='#0f1623')
