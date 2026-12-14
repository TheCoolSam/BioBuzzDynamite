"""Verify P11 upper wheel clearances with real wheel mesh; verify fixed components separately."""
from fixture import *
from collections import Counter
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--assembly-source',type=Path,required=True);p.add_argument('--offset',type=float,default=0.)
    args=p.parse_args();sys.path.insert(0,str(args.assembly_source));import assembly98 as A
    j=A.Joined()
    sk='3632-4008-0032'; tire=A.part(sk);b0=tire.bounding_box().center()
    u=np.array([-np.sin(np.pi/4),0,np.cos(np.pi/4)])
    zero=(bd.Plane(origin=(0,0,0),z_dir=u).location*bd.Rot(90,0,0))*bd.Pos(-b0.X,-b0.Y,-b0.Z)*tire
    bearing=23.+args.offset; edge=23. if not args.offset else bearing+3.5
    pieces=[('wheel',zero),('shaft',A.cylinder((5.+edge)/2*u,u,4.65,edge-5.)),('bearing',A.cylinder(bearing*u,u,7.5,5.))]
    meshes=[(n,*shape(s)) for n,s in pieces]
    print('OEM mesh prepared',[(n,len(v)) for n,_,v in meshes],flush=True)
    out={}
    for mode,y in zip(('Pollen','Nectar'),(46.5,54.)):
        f=int(mode=='Nectar');Q=[]
        for sg,nm in ((-1,'right'),(1,'left')):
            for n,G,V in meshes:
                t=T(10,sg*y,216);Q.append((f'{nm} {n}',G,V,t,bb(points(V,t)),fcl.CollisionObject(G,Ftr(t))))
        hist=[];static_counts=Counter();static_bad=[];static_near=None
        for phi in np.arange(-20.,20.01,2.5):
            _,fixed,raised,mods,land=A.assemble(j.v,j.R,j.C,mode,float(phi),s=20.7*f,travel=28.*f)
            rows={**fixed,**raised,**mods,**land};bad=[]; near=None;ctr=0
            for k,g in rows.items():
                E=bb(points(A.verts0(g['key'])[0],g['T']))
                if min(sep(E,B)for _,_,_,_,B,_ in Q)>6:continue
                o=obj(g)
                for name,_,_,_,B,r in Q:
                    if sep(B,E)>6:continue
                    ctr+=1;x=gap(o,r)
                    if x<0:bad.append([k,name])
                    elif near is None or x<near[0]:near=[float(x),k,name]
            hist.append(dict(pitch=float(phi),considered=len(rows),narrow_pairs=ctr,closest_positive=near,collision_flags=bad))
            print(mode,phi,ctr,bad,near,flush=True)
        global_roi=np.array([[-86,-86,178],[86,86,264]])
        scene0=scene(j.v,mode,pitch=0,yaw=0)
        # Include rotating Y parts if their radial extent can enter the joint's range,
        # and never discard a part merely because its straight-ahead X/Y misses.
        rotating={n for n,g in scene0.items() if n.startswith('Y/') and g['unit'] in ('tower','yawpin','follower')}
        landed={n:(g,bound(g)) for n,g in scene0.items() if n not in rotating and not n.startswith('H/')and n!='Y/Deck'}
        landed={n:(g,B) for n,(g,B) in landed.items() if sep(B,global_roi)<6.}
        rbank={'H':{'Yoke':j.v['H']['Yoke'],'Horn':j.v['H']['Horn']},'Y':{n:v for n,v in j.v['Y'].items() if n in ('YawPin','Encoder_Rotor') or 'Y/'+n in rotating}}
        for iy in range(-145,146):
            deck=landed.copy()
            for n,g in scene(rbank,mode,pitch=0,yaw=iy).items():
                if n.startswith('Y/') and n!='Y/Deck':
                    B=bound(g)
                    if sep(B,global_roi)<6.:deck[n]=(g,B)
            # Local fixture AABBs prune exact meshes. Near detection range is 5 mm.
            z=Z(iy);moving=[(name,bb(points(V,z@t)),fcl.CollisionObject(G,Ftr(z@t)))for name,G,V,t,_,_ in Q]
            for k,(g,E) in deck.items():
                if min(sep(B,E)for _,B,_ in moving)>5:continue
                o=obj(g)
                for name,B,r in moving:
                    if sep(B,E)>5:continue
                    static_counts[k]+=1
                    x=gap(o,r)
                    if x<0:static_bad.append([iy,k,name])
                    elif static_near is None or x<static_near[0]:static_near=[float(x),iy,k,name]
        out[mode]=dict(hood=hist,frame_samples=291,frame_counts=static_counts,frame_clash_count=len(static_bad),frame_first_hits=static_bad[:24],frame_closest_positive=static_near)
        print('frame',mode,len(static_bad),static_near,flush=True)
        report(D/('oem_scan.json' if not args.offset else f'oem_offset{args.offset:g}.json'),dict(results=out,bearing_axial_offset_mm=args.offset,scope='3632-4008-0032 real OEM 32 mm tire carried at P11 datums plus cylindrical shaft and bearing envelopes. R98 raised hood in model at 2.5-degree pitch steps. Fixed scene sampled at 1-degree yaw, original K/P/Y only; excludes P9 new battery fixture, completed wire harness, and any drive or mounting hardware. Mesh clearance is nominal not loaded.'))
if __name__=='__main__':main()
