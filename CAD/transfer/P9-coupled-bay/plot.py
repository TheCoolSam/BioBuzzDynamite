from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as p
from matplotlib.patches import Rectangle
D=Path(__file__).parent
p.style.use('dark_background')
fig,ax=p.subplots(1,2,figsize=(11,4.5),facecolor='#111b24')
for a in ax:a.set_facecolor('#182634');a.grid(alpha=.15)
a=ax[0];a.set_title('Rear motor and short independent drive',loc='left')
a.plot([-76,-39.5],[48,37],lw=3,c='#f5ad60');a.scatter([-76,-39.5],[48,37],c='#ffe2ae',s=60)
a.text(-77,55,'5203 face',ha='right');a.text(-37,51,'P4 lower shaft')
a.text(-86,12,'View along Y; belt plane Y +58')
a.set(xlim=(-93,-14),ylim=(8,72),xlabel='X: forward (mm)',ylabel='Z (mm)')
a=ax[1];a.set_title('Outboard battery; not guard-mounted',loc='left')
a.add_patch(Rectangle((178.5,136),27,147.25,facecolor='#3e7c6f',edgecolor='#68dfbe'))
a.plot([132,200],[132,132],c='#f1c181',lw=3);a.axvline(132,ls=':',c='#93a8bb')
a.text(191,200,'Pack',rotation=90,ha='center');a.text(135,114,'Provisional seat beams',fontsize=8)
a.set(xlim=(119,219),ylim=(98,299),xlabel='Y: outboard (mm)',ylabel='Z (mm)')
fig.suptitle('RAGNAR P9 • Coupled motor and battery packaging • HOLD',x=.075,ha='left',fontsize=15)
fig.tight_layout(rect=(0,.03,1,.92));fig.savefig(D/'P9-dark.png',dpi=160)
