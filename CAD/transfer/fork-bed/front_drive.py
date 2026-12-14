"""Keep P7's driven front shaft, lengthen only the twin transfer loops (HOLD)."""
from pathlib import Path
from rig import *
from updateframe import updated
import sys
from geometry import FRONT_X,FRONT_Z,R
D=Path(__file__).resolve().parent
def main():
    v=updated(base());a=np.array([211.,136.]);c=np.array([FRONT_X,FRONT_Z])
    W={m:scene(v,'Nectar' if m=='Nectar' else 'Pollen',pitch=-20,yaw=0,arm=p)
       for m,p in [('Pollen',INTAKE0),('Nectar',INTAKEN),('raised',0.)]}
    trials=[]
    for y in (-88,-80,-72,-64,-56,56,64,72,80,88):
       trace=np.array([(x,y,z)for x,z in np.linspace(a,c,32)])
       pad=np.array([R,4.5,R]);A=np.stack([np.minimum(trace[:-1],trace[1:])-pad,np.maximum(trace[:-1],trace[1:])+pad],axis=1)
       by=[]
       for m,d in W.items():
         q=[]
         for n,g in d.items():
           if n.startswith(('H/','K/Pack','K/Strap','K/Shoe','K/Cable')):continue
           E=bound(g)
           if sep(E,bb(A.reshape(-1,3)))>5:continue
           r=np.linalg.norm(np.maximum(0,np.maximum(A[:,0]-E[1],E[0]-A[:,1])),axis=1).min()
           q.append((float(r),n))
         by.append(dict(intake=m,near=sorted(q)[:10]))
       trials.append(dict(Y=y,intake_checks=by))
    report(D/'front_drive.json',dict(axes_XZ=[a,c],ideal_equal16T_pitch_mm=float(2*np.linalg.norm(c-a)+80),trials=trials,
          scope='P7 front power proxy only with updated P6 front reference unchanged. Conservative tube boxes compare retained fixture bounds; overlaps may be false positives. No stock loop confirmed, motor, shafts, or loads. HOLD.'))
    for v in trials:print(v['Y'],[(r['intake'],r['near'][:3])for r in v['intake_checks']],flush=True)
if __name__=='__main__':main()
