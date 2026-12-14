"""Exact compact wheel envelope against nearby actual fixture solids."""
from pathlib import Path
import json,numpy as np
from rig import *
from updateframe import updated
D=Path(__file__).resolve().parent
def main():
    d=loadjson(D/'side_nip.json')
    q=next(q for q in d['adjustable_candidates'] if q['diameter']==48)
    world=updated(base());results={}
    for mode in ('Pollen','Nectar'):
        t=scene(world,mode,pitch=-20.,yaw=0)
        for side in (-1,1):
            x,y,z=q['X'],side*q[mode][0],q['Z']
            wheel=bd.Pos(x,y,z)*bd.Cylinder(24,16)
            Q=box(wheel);near=[];count=0
            for k,v in t.items():
                if sep(Q,bound(v))>2:continue
                count+=1
                solid=mv(restore(v['key']),v['T'])
                ds=wheel.distance_to(solid)
                if ds>2:continue
                I=wheel.intersect(solid) if ds<.01 else None
                volume=sum(u.volume for u in I.solids()) if I is not None else 0.
                near.append([k,float(ds),float(volume)])
            results[f'{mode}:{side}']=dict(geometry_nearby_pairs=count,fixture_pairs_within_2mm=near)
            print(mode,side,count,near,flush=True)
    report(D/'quick48.json',dict(candidate=q,checked=results,scope='Exact plain OD48x16 wheel reservation (matches OEM gross box, not exact tire reliefs). Original chassis, intake and turret fixtures at yaw zero. Tape, motor, mounts, independent rotary drive and settings unmodeled. Positive intersection is an envelope warning, not by itself exact stock clash.'))
if __name__=='__main__':main()
