"""Fast containment-screen for the 45° capture option and the R98 raised hood."""
from fixture import *
def check():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--assembly-source',type=Path,required=True)
    args=p.parse_args();sys.path.insert(0,str(args.assembly_source));import assembly98 as A
    j=A.Joined(); out={}; ray=np.array([-np.sin(np.pi/4),0,np.cos(np.pi/4)])
    for mode,y in zip(('Pollen','Nectar'),(46.5,54.)):
        fi=int(mode=='Nectar');parts=[]
        for sg,k in ((-1,'R'),(1,'L')):
            c=np.array([10,sg*y,216.])
            for p,w,r,h in [('tire envelope',0,16.3,16.6),('shaft',14,4.95,18.6),('bearing envelope',23,7.8,5.6)]:
                s=A.cylinder(c+w*ray,ray,r,h)
                parts.append((f'{k} {p}',s,box(s),*shape(s)))
        hist=[]
        for phi in np.arange(-20,20.1,2.5):
            _,fix,raised,mod,land=A.assemble(j.v,j.R,j.C,mode,float(phi),s=20.7*fi,travel=28*fi);rows={**fix,**raised,**mod,**land}
            H=[];closest=None;count=0
            for k,g in rows.items():
                B=bb(points(A.verts0(g['key'])[0],g['T']))
                if min(sep(B,E)for _,_,E,_,_ in parts)>5:continue
                o=obj(g)
                for n,s,E,f,_ in parts:
                    if sep(B,E)>5:continue
                    d=gap(o,fcl.CollisionObject(f));count+=1
                    if d<0:H.append([k,n])
                    elif closest is None or d<closest[0]:closest=[float(d),k,n]
            hist.append(dict(pitch=float(phi),all_hood_placements=len(rows),narrow_pairs=count,positive_mesh_gap=closest,collision_flags=H))
            print(mode,phi,count,H,flush=True)
        out[mode]=hist
    report(D/'envelopes.json',dict(results=out,scope='P11 X10/Z216 45 degree option with padded Ø32 wheel, shaft and bearing cylinders at selected widths. Diagnostic mesh flags do not certify exact OEM overlap. All compared parts move with yaw; by scope no fixed chassis or wiring. Check compression and mounting separately.'))
if __name__=='__main__':check()
