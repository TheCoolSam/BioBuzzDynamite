"""Tower and new bracket witness at 24 rays ×0.1 mm increment. No drilling release."""
from u32b_mount import *
from cadbank import mv,restore
from rig import scene
from scipy.spatial.distance import cdist
def rays(solid,x,y,z):
 # nearest exterior/old hole among all tested radii, continuous analytic geometry calls
 near=(None,None)
 for rho in np.arange(0,15.01,.1):
  for t in np.arange(0,2*np.pi,2*np.pi/48):
   if not solid.is_inside((x+rho*np.cos(t),y,z+rho*np.sin(t)),tolerance=1e-6):
    return [round(float(rho-.1),3),round(float(math.degrees(t)),3)]
 return [15.,None]
if __name__=='__main__':
 A=scene(base(),'Pollen',0.);out={}
 for s,tag in [(-1,'H/Tower_L'),(1,'H/Spine')]:
  a=A[tag];S=mv(restore(a['key']),a['T'])
  K=bracket(s);r={}
  for pair in (((27.,205.),(38.,209.)),((28.5,205.),(39.,209.)),((28.5,205.),(40.,211.))):
   row=[]
   for x,z in pair:
    T=rays(S,x,s*77.715,z);N=rays(K,x,s*73,z)
    row.append(dict(center=[x,z],tower_ligament=round(T[0]-2.2,3),bracket_ligament=round(N[0]-2.2,3),direction=[T[1],N[1]]))
   r[str(pair)]=row
   print(s,pair,row,flush=True)
  out[tag]=r
 (p/'u33_tower_ligament.json').write_text(json.dumps(out,indent=1)+'\n')
