"""Dark side-view packaging witness. The green/outboard belt is not in the ball plane."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as p
from matplotlib.patches import Circle
from math import sqrt
R=(42.5,32.)
F=(42.5+sqrt(192.5**2-10**2),22.)
A=(211.,136.)
p.style.use('dark_background')
fig,a=p.subplots(figsize=(9,5),facecolor='#131c27')
a.set_facecolor('#172332')
for at,color,lab in [(F,'#ffb375','Front takeoff at Y +72'),(R,'#70d6c1','Rear takeoff at Y +55')]:
 a.plot([A[0],at[0]],[A[1],at[1]],color=color,label=lab,lw=3)
 for x,z in [A,at]:a.add_patch(Circle((x,z),14.415,fill=False,color=color,alpha=.8))
a.plot([R[0],F[0]],[R[1]+14.415,F[1]+14.415],c='#a9bbce',ls='--',label='P6 bed (side projection)')
a.text(7,123,'P7  /  Drive the bed from the intake pivot',size=14,weight='bold')
a.text(7,108,'Outboard timing loops only. Shafts, mounting and loaded feed remain HOLD.',size=9)
a.scatter(*A,c='white',s=22,zorder=5)
a.legend(loc='upper left',bbox_to_anchor=(0,.88),frameon=False)
a.set_xlim(0,264);a.set_ylim(0,155);a.set_aspect('equal');a.set_xlabel('X (mm)  → front');a.set_ylabel('Z (mm)');a.grid(alpha=.14)
fig.tight_layout()
fig.savefig(Path(__file__).parent/'P7-drive-dark.png',dpi=150)
