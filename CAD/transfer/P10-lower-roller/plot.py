from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as p
D=Path(__file__).parent
f=json.loads((D/'floating.json').read_text());r=json.loads((D/'transfer.json').read_text())
p.style.use('dark_background')
fig,a=p.subplots(1,2,figsize=(11,4.3),facecolor='#111b25')
for ax in a: ax.set_facecolor('#192837');ax.grid(alpha=.16)
colors={'Nectar':'#7dbdff','Pollen':'#ffca78'}
for k,v in f['witnesses'][0]['samples'].items():
 a[0].plot([q[0] for q in v],[q[3] for q in v],label=k,c=colors[k])
a[0].legend();a[0].set_title('Float can follow both balls into the paddle',loc='left')
a[0].set(xlim=(55,0), xlabel='Ball X (mm): approaching centered lift',ylabel='Required roller axle Z (mm)')
for k,v in r[0]['lifts'].items():
 a[1].plot([h['limit_deg'] for h in v],[max(0,h['worst_rigid_wheel_overlap_mm']) for h in v],marker='o',label=k,c=colors[k])
a[1].axhline(6,ls='--',c='#a2e3d4',label='Nominal overlap ceiling')
a[1].set_title('But the wheel must move out of the way',loc='left')
a[1].set(xlabel='Allowed upward swing (degrees)',ylabel='Best-case worst overlap on lift stroke (mm)');a[1].legend()
fig.suptitle('RAGNAR P10 • Powered lower nip • Not a release',x=.078,ha='left',fontsize=15)
fig.tight_layout(rect=(0,.02,1,.92));fig.savefig(D/'P10-dark.png',dpi=160)
