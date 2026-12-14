from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as p
D=Path(__file__).parent
d=json.loads((D/'handoff.json').read_text())
p.style.use('dark_background')
fig,ax=p.subplots(1,2,figsize=(10.2,4.15),facecolor='#131e28')
for a in ax:a.set_facecolor('#1a2938');a.grid(alpha=.15)
for i,col in enumerate(('#ffc57c','#8dcaf9')):
 b=d['baseline'][i];c=d['best_witnesses'][0]['modes'][i];lab=b['size']
 ax[0].bar([i-.17,i+.17],[b['minimum_far_wheel_capture'],c['minimum_far_wheel_capture']],width=.28,color=col,alpha=.75)
 for typ,r,marker in [('Original',b,'x'),('P11',c,'o')]:
  ax[1].plot([0,r['required_lateral_mm']],[r['capture_Z'],r['arrival_Z']],c=col,marker=marker,alpha=.92,label=f'{lab} {typ}')
ax[0].axhline(2,color='#bbeee3',ls='--');ax[0].set_xticks([-.17,.17,.83,1.17],['Orig.','P11','Orig.','P11'])
ax[0].set(title='Minimum modeled narrow-wheel overlap',ylabel='Overlap reserve (mm)')
ax[1].set(title='Small path changes, same 35° P11 exit',xlabel='Lateral ball-center travel (mm)',ylabel='Ball-center Z (mm)');ax[1].legend(fontsize=7)
fig.suptitle('RAGNAR P11 • P4 into R102 and Rhino • HOLD',x=.07,ha='left',fontsize=15)
fig.tight_layout(rect=(0,.01,1,.92));fig.savefig(D/'P11-dark.png',dpi=160)
