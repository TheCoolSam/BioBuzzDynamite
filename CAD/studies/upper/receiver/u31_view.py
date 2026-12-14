"""Dark diagnostic figure from actual U31 hardware and solid rail tessellations, NOT released."""
from u31_cad import *
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Circle
from u31 import B
def section(n,pitch,ax):
 r=B[n][0]
 w={**side(n,1),**side(n,-1),**rails(n,pitch)}
 for k,t in w.items():
  v,f,missing=mesh(t,.4,1.)
  if len(f)>7000 and k.startswith(('stock','5M_BELT')):
   pts=v[:,[0,2]]
   poly=pts[ConvexHull(pts).vertices]
   ax.fill(*poly.T,color='#49a0bf' if 'BELT' in k else '#b8c6d4',alpha=.32)
  else:
   shades='#e8c266' if k.startswith('inlet') else '#e8a5e7' if k.startswith('outlet') else '#386881'
   ax.add_collection(PolyCollection(v[:,[0,2]][f],facecolor=shades,edgecolors='none',alpha=.7))
 ax.add_patch(Circle((90,248),48,facecolor='#2e3449',edgecolor='#697895',lw=1.1,alpha=.7,zorder=-1))
 final=json.loads((p/'u31.json').read_text())['analytical_coverage'][n][str(pitch)]['match']
 x,z,_=final
 C='#d7b954' if n=='Pollen'else '#e06f61'
 for I,place in enumerate(((0.,155),(x,z))):
  ax.add_patch(Circle(place,r,facecolor='none',edgecolor=C,lw=1.2,linestyle=(0,(4,2)) if I==0 else '-'))
 ax.plot([0,x],[155,z],lw=1,ls=':',color=C,alpha=.6)
 ax.axhline(151,color='#99afc3',lw=1.,ls=':')
 ax.axvline(0,color='#3c4a5d',lw=.4)
 ax.set_xlim(-73,143);ax.set_ylim(101,378);ax.set_aspect('equal');ax.set_title(f'{n}  /  pitch {pitch:+.0f}°',color='#ddebf5',fontweight='bold')
 ax.tick_params(colors='#aabdd0');ax.set_xlabel('Rotor X · mm',color='#aabdd0')
def draw():
 fig,axs=plt.subplots(1,2,figsize=(11.3,7.02),layout='constrained',facecolor='#101825')
 for ax in axs:
  ax.set_facecolor('#101825')
  for x in ax.spines.values():x.set_color('#425769')
 section('Pollen',-20.,axs[0]);section('Nectar',20.,axs[1])
 axs[0].set_ylabel('Rotor Z · mm',color='#aabdd0')
 fig.suptitle('RAGNAR 9225 · U31 upper entrance \nCAD section study — NO fabrication release',fontweight='bold',color='#e7eff7',fontsize=20)
 fig.savefig(p/'U31-inspection-dark.png',dpi=150,facecolor='#101825')
if __name__=='__main__':draw()
