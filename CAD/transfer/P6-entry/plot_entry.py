from pathlib import Path
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as p
from paddle_entry import *
p.style.use('dark_background')
fig,ax=p.subplots(1,2,figsize=(11,4.15),facecolor='#111a24',sharey=True)
for a,title,r in zip(ax,['Pollen • 71.12 mm','Nectar • 91.95 mm'],[35.56,45.974]):
 a.set_facecolor('#172332')
 xs=[72-i*.25 for i in range(245)]
 def render(rear,x,span,L,h):
  return [max(bed(i,r,rear,x,span) or 0,lip(i,r,L,h) or 0)-r for i in xs]
 a.plot(xs,render(0,32.5,202.5,0,0),c='#ffaf74',ls='--',label='Square paddle / original bed')
 a.plot(xs,render(5,42.5,192.5,15,3.5),c='#64d8cb',label='P6C shifted bed + 15 mm bevel')
 a.plot(xs,[(bed(i,r,5,42.5,192.5) or r)-r for i in xs],c='#8695a9',lw=1,ls=':',label='P6C belt support alone')
 a.set_ylim(31,50);a.set_xlim(70,15);a.grid(alpha=.18);a.set_title(title,loc='left');a.set_xlabel('Ball center X (mm)  →  toward paddle')
ax[0].set_ylabel('Bottom of ball on support (mm)')
ax[0].legend(frameon=False,fontsize=8,loc='lower left')
fig.suptitle('RAGNAR P6 • A gentler entry still needs powered control',x=.082,ha='left',fontsize=15)
fig.tight_layout(rect=(0,.02,1,.92))
fig.savefig(Path(__file__).parent/'P6-entry-dark.png',dpi=160)
