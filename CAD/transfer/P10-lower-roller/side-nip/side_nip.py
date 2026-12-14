"""Screen fixed vertical-axis side nip at the P6C-to-P4 handoff (HOLD).
Frames in mm. Ideal tire/spherical interference, not rubber forces or mounted CAD.
"""
import numpy as np
from itertools import product
from math import hypot
from pathlib import Path
import json,argparse
from paddle_entry import check,lip,bed
D=Path(__file__).resolve().parent
RADIUS={'Pollen':35.56,'Nectar':45.974}
def route(r,lead=3.):
    stage=check(r,15.,3.5,5.,42.5,192.5)
    x=np.linspace(stage['first_lip_contact_center_x']+lead,0,150)
    z=np.maximum([lip(u,r,15,3.5)for u in x],[bed(u,r,5,42.5,192.5)for u in x])
    return x,z
def cyl_score(ax,ay,az,R,W,b):
    x,z,r=b
    dz=np.maximum(abs(z-az)-W/2.,0.)
    dxy=np.maximum(np.hypot(x-ax,ay)-R,0.)
    return r-np.hypot(dxy,dz)
def main():
    pa=argparse.ArgumentParser(description=__doc__);pa.add_argument('--wander',type=float,default=0.);pa.add_argument('--lead',type=float,default=3.);a0=pa.parse_args();wander=a0.wander;lead=a0.lead
    arr={m:(*route(r,lead),r)for m,r in RADIUS.items()}
    out=[];tested=0;by_od={};common=[]
    for dia,W in ((32,16),(48,16),(72,24)):
        R=dia/2;passive=0;both=0
        for ax,az in product(np.arange(4.,31.,1.),np.arange(52.,101.,1.)):
            # 2 mm lateral nominal reserve to the complete P4 shelf/side guide width, none assumed below it.
            yy=np.arange(29.+2+R,74.1,.25)[:,None]
            rows={}
            for m,(x,z,r) in arr.items():
                qlo=cyl_score(ax,yy+wander,az,R,W,(x[None,:],z[None,:],r));qhi=cyl_score(ax,yy-wander,az,R,W,(x[None,:],z[None,:],r))
                lz=np.arange(47.5+r,47.5+r+45.01,.5)[None,:]
                h=cyl_score(ax,yy-wander,az,R,W,(0,lz,r))
                min_=qlo.min(axis=1);max_=qhi.max(axis=1);u=np.max(np.diff(h,axis=1),axis=1)
                release=np.where(h<=-1,np.broadcast_to(lz-lz[0,0],h.shape),np.inf).min(axis=1)
                # Geometric guardrails only, not a compliance spec.
                ok=(min_>=1.5)&(max_<=6.)&(u<.01)&(release<=30.)
                rows[m]=(ok,min_,max_,release)
            a,b=[rows[m][0]for m in RADIUS];tested+=len(a)
            if np.any(a&b):passive+=np.count_nonzero(a&b)
            if not np.any(a) or not np.any(b):continue
            u=[]
            for m,k in zip(RADIUS,(a,b)):
                _,p,q,h=rows[m];ix=np.flatnonzero(k)
                u.append([(float(yy[i,0]),float(p[i]),float(q[i]),float(h[i]))for i in ix])
            def merit(c):
                u0,u1=c
                return (abs(u0[0]-u1[0]),max(u0[3],u1[3]),-min(u0[1],u1[1]),max(u0[2],u1[2]))
            best=min(product(*u),key=merit);both+=1
            row=dict(diameter=dia,width=W,X=float(ax),Z=float(az),Pollen=best[0],Nectar=best[1],rank=merit(best))
            (common if row['rank'][0]<1e-6 else out).append(row)
        by_od[dia]=dict(fixed_common_y_passes=int(passive),same_x_z_with_independent_y=both)
    common.sort(key=lambda q:q['rank']);out.sort(key=lambda q:q['rank'])
    d=dict(contact_rows='Y per side, min overlap, max overlap, vertical release to +1mm gap above lift start',by_od=by_od,tested_y_entries_per_two_modes=tested,wander_mm=wander,lead_before_first_lip_mm=lead,
           fixed_common_candidates=common[:20],adjustable_candidates=out[:25],
           scope='Centered hard spheres on finite P6C-to-P4 support path; compressible tire overlap assumed. Wheel retains 2 mm from max nominal paddle width. Wheel axial face or side can contribute in the ideal gap result; not proof of tangential grip. True ball wander, fixtures, gear/motor, guides, mounting and assembly remain open.')
    (D/('side_nip.json' if not wander and lead==3 else f'side_nip_wander{wander:g}'+('' if lead==3 else f'_lead{lead:g}')+'.json')).write_text(json.dumps(d,indent=2)+'\n')
    print(by_od,common[:2],out[:4])
if __name__=='__main__':main()
