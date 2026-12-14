"""Confirm pack lead, early service path, and raised hood stack at sampled yaw/pitches."""
from grid_search import *
import sys
def check():
    q=dict(loadjson(D/'chosen.json'))
    assert q['pose']==[230,160,200,90,0]
    v=updated(base()); p=np.asarray(q['bounds']); lifted=p.copy();lifted[1,2]+=155.
    # Service allowed only when unloaded at a chosen yaw and pitch; opening and connector space not modeled.
    cases={n:scene(v,'Pollen',pitch=-20.,yaw=y,arm=INTAKE0)for n,y in [('service_center',0),('service_forward_left',45),('service_forward_right',-45)]}
    egress={}
    for n,case in cases.items():
        gaps=[]
        for k,g in case.items():
            if k.startswith(('K/Pack','K/Shoe','K/Cable','K/Strap')):continue
            G=bound(g);d=sep(lifted,G)
            if d<20: gaps.append([float(d),k])
        egress[n]=sorted(gaps)[:8]
    supplied=[m for m in sys.argv[1:] if m]
    if supplied:
        author,=supplied
        sys.path.insert(0,author)
        import assembly98 as A
        j=A.Joined()
        # Do not construct R53 or the old upper receiver. Use the raised selected modules only.
        rows=[]; worst=(1e5,None);ports=[]
        for mode,phi in product(('Pollen','Nectar'),(-20.,0.,20.)):
            f=int(mode=='Nectar');_,fixed,raised,installed,land=A.assemble(j.v,j.R,j.C,mode,phi,s=20.7*f,travel=28*f)
            parts={**fixed,**raised,**installed,**land}
            W={k:points(A.verts0(g['key'])[0],g['T']) for k,g in parts.items()}
            # Half of one sampled yaw increment plus 0.3mm mesh expansion.
            yz=[(y,Z(y))for y in range(-145,146)]
            near=[]
            for k,V in W.items():
                if V[:,2].max()<p[0,2]-1:continue
                R=np.linalg.norm(V[:,:2],axis=1).max()
                radial_lower=float(np.linalg.norm(p[0,:2])-R-.35)
                if radial_lower>=7.65:
                    continue
                pad=np.array([2*R*np.sin(np.radians(.25))+.3]*2+[.3])
                for y,z in yz:
                    B=bb(points(V,z))+np.stack([-pad,pad])
                    d=sep(B,p)
                    if d<worst[0]:worst=(float(d),[k,mode,phi,y])
                    if d<=2:near.append([float(d),k,y])
                # Egress center (no yaw movement permitted while removing).
                d=sep(bb(V),lifted)
                if mode=='Pollen' and phi==-20 and d<20:ports.append([float(d),k])
            rows.append(dict(mode=mode,pitch=phi,placements=len(parts),near=sorted(near)[:12],count_within_2=len(near)))
        q.update(raised_hood=dict(cases=rows,nearest=worst if worst[1] else None, pruning_note='All in-height raised fixtures were separated by the radial gate (>8 mm before allowance). Exact nearest part and distance were not computed.' if worst[1] is None else None),raised_hood_service_center=sorted(ports)[:8])
    q['vertical_egress_old_fixture_bounds']=egress
    q['witness_scope']='P9 motor envelope unchanged, battery moves forward. Geometry only. Neither drift/COM, attachment/harness, latch, connector access nor actual jam service is proven.'
    report(D/'forward_bay.json',q);print(q,flush=True)
if __name__=='__main__':check()
