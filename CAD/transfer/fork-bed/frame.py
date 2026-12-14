"""Scope the fork transfer lower bed and shaft against retained hardware (HOLD)."""
import json
from pathlib import Path
from rig import *
from updateframe import updated
D=Path(__file__).resolve().parent
def meshobj(s):
    V,F,_=mesh(s,.25,.45);m=fcl.BVHModel();m.beginModel(len(F),len(V));m.addSubModel(V.astype(float),F);m.endModel()
    return V,m
def main():
    s=bd.import_step(str(D/'FORK-LOW-P6-P4-HOLD.step'));v=updated(base())
    q=[]
    for i,p in enumerate(s.solids()):
        V,m=meshobj(p);E=bb(V)
        n='belt' if E[1,0]-E[0,0]>200 else ('shared rear shaft reserve' if E[1,1]-E[0,1]>80 else 'fork')
        q.append((i,n,p,V,m,E))
    assert len(q)==4
    cases=[]
    for mode,alpha in [('Pollen',INTAKE0),('Nectar',INTAKEN),('raised',0.)]:
        d=scene(v,'Pollen' if mode!='Nectar' else mode,pitch=-20.,yaw=0,arm=alpha)
        f=[]
        for n,g in d.items():
            if n.startswith(('H/','P/Ball','K/Pack','K/Strap','K/Shoe','K/Cable')):continue
            E=bound(g)
            if any(sep(E,Q)<5 for i,name,s,V,m,Q in q):f.append((n,g,E))
        for i,name,p,V,m,E in q:
            if name=='fork':continue # upward stroke checked against belt and shaft in geometry.py; not chassis sweep
            hit=[];gaps=[];pairs=0;o=fcl.CollisionObject(m)
            for n,g,Q in f:
                if sep(E,Q)>5:continue
                pairs+=1;w=gap(o,obj(g))
                if w<0:
                    result=p.intersect(mv(restore(g['key']),g['T']))
                    vol=sum(x.volume for x in result.solids())if result is not None else 0.
                    hit.append([n,float(vol)])
                else:gaps.append([n,float(w)])
            cases.append(dict(size_pose=mode,body=[i,name],pairs=pairs,hits=hit,measured_gaps=sorted(gaps,key=lambda r:r[1])[:12]))
            print(cases[-1],flush=True)
    report(D/'frame.json',dict(results=cases,scope='Lower bed and shortened shared rear axle reserve against unmodified K/Y/P in three intake postures, turret at zero. Excludes H, retired pack/seat/cable, new plate mounts and P4 whole stroke against chassis; includes named clash pairs where actual solid comparison was possible. No release.'))
if __name__=='__main__':main()
