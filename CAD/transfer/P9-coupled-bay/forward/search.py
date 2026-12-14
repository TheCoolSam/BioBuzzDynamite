"""Find a lower upright battery case compatible with P9 drive. Conservative scoped geometry, HOLD."""
from rig import *
from updateframe import updated
from itertools import product
from collections import Counter
from pathlib import Path
D=Path(__file__).resolve().parent
def corners(B):return np.array(list(product(*B.T)))
def make_volumes(R0):
 B=np.array([[-47.25,-13.5,-90.5],[47.25,13.5,56.75]])
 E=np.linspace(B[0,2],B[1,2],13)
 return np.stack([bb(points(corners(np.array([[*B[0,:2],z0],[*B[1,:2],z1]])),R0))for z0,z1 in zip(E[:-1],E[1:])])
def posed(v):
 static={};rot={}
 for mode,p,a in product(('Pollen','Nectar'),(-20,0,20),(INTAKE0,INTAKEN,0)):
    if a!=INTAKE0 and p!=0:continue
    for name,g in scene(v,mode,pitch=p,arm=a).items():
        if name.startswith(('K/Pack','K/Strap','K/Shoe','K/Cable')): continue
        if name.startswith('H/') or (name.startswith('Y/') and g['unit']=='tower'):
            if a!=INTAKE0:continue
            W=points(hull(g['key']),g['T'])
            if W[:,2].min()>=400:continue
            rot[(mode,p,name)]=W
        else:
            key=(name,a if name.startswith('P/') else None)
            if key in static:continue
            E=bound(g)
            if E[0,2]<400:static[key]=E
 print('static and rotating feature cases',len(static),len(rot),flush=True)
 return static,rot
def dist_sq(A,B):
 V=np.maximum(0.,np.maximum(A[...,0,:]-B[...,1,:],B[...,0,:]-A[...,1,:]))
 return np.einsum('...i,...i->...',V,V)
def blocking(A,labels,B):
 S=bb(A.reshape(-1,3));ix=np.flatnonzero(dist_sq(S,B)<4.)
 if not len(ix):return []
 Q=dist_sq(A[:,None,:,:],B[None,ix,:,:]).min(axis=0)
 return [labels[i] for i,q in zip(ix,Q) if q<4.]
def caps():
 motor=np.array([[-94.751,-67.671,29.249],[-57.249,63.501,66.751]])
 V=np.linspace([-76.,58.,48.],[-39.5,58.,37.],17);pad=np.array([14.415,4.5,14.415])
 return [motor,*[np.stack([np.minimum(a,b)-pad,np.maximum(a,b)+pad])for a,b in zip(V[:-1],V[1:])],np.array([[-46.5,30.,30.],[-32.5,70.,44.]])]
def yaw_boxes(rot,step):
 L=[];B=[]
 # Expand XY by half the maximum rotation chord for unsampled yaw.
 for key,W in rot.items():
    r=np.linalg.norm(W[:,:2],axis=1).max();frac=step/2
    pad=np.array([2*r*np.sin(np.radians(frac/2))+.35]*2+[.35])
    for y in range(-145,146,step):
        Q=bb(points(W,Z(y)))
        B.append(Q+np.stack([-pad,pad]));L.append((key[2],key[0],key[1],y))
 return L,np.stack(B)
def main():
    static,rot=posed(updated(base()))
    lbl=[n[0]for n in static]+['P9 drive']*len(caps());Bs=np.stack([*static.values(),*caps()])
    rl,Br=yaw_boxes(rot,5)
    print('rotating pose boxes',len(Br),flush=True)
    x=np.arange(0,247.,3.)
    path=np.concatenate([np.stack([x,x*0,91-(x-42.5)*10/192.5],axis=1),np.array([(0.,0.,z)for z in np.arange(88.,233.,3.)])])
    # The last run did not sample the strip between the side frame and outboard bay.
    # Search that strip densely, and include both rear corners and inboard poses at lower heights.
    floor=(32.,44.,56.,68.,80.,92.,104.,116.,128.,140.)
    tested=Counter();why=Counter();passed=[];near=[]
    for az,tilt in product((0,45,90,135),(0,-30,30,-45,45)):
        R0=Z(az)@Yrot(tilt);Ab=make_volumes(R0);local=bb(Ab.reshape(-1,3))
        for cx,cy,f in product(range(-110,221,10),(-180,-170,-160,-150,-140,-130,-120,-110,-100,-90,90,100,110,120,130,140,150,160,170,180),floor):
            off=np.array([cx,cy,f-local[0,2]]);A=Ab+off;E=local+off
            if E[0,0]<-146 or E[1,0]>252 or abs(E[:,1]).max()>210:continue
            tested['inside envelope']+=1
            xyz=np.maximum(0.,np.maximum(A[:,None,0,:]-path,path-A[:,None,1,:]))
            if np.min(np.sum(xyz**2.,axis=-1))<50.6**2:continue
            tested['away from modeled ball center path']+=1
            blocked=blocking(A,lbl,Bs)
            if len(blocked)>4:continue
            sweep=blocking(A,rl,Br)
            row={'pose':[cx,cy,f,az,tilt],'bounds':E,'transform':T(*off)@R0,'static_flags':sorted(set(blocked)),'rotating_flags':sorted(set(q[0]for q in sweep))}
            if not blocked and not sweep:passed.append(row)
            if len(set(blocked))+len(row['rotating_flags'])<=2:near.append(row)
        print('orientation',az,tilt,'pass',len(passed),'near',len(near),flush=True)
    near.sort(key=lambda q:(len(q['static_flags'])+len(q['rotating_flags']),q['pose'][2],abs(q['pose'][1])))
    report(D/'battery_candidates.json',dict(tested=tested,passed_count=len(passed),passed=passed[:30],near_count=len(near),near=near[:180],
      scope='Box enclosure of nonhorizontal battery case, fixed chassis, intake endpoints and stow, P9 drive reserve, retained H/Y rotating parts; yaw sampled at 5 degrees with half-step XY expansion, three pitches in both sizes; no interpolation margin between pitch or intake samples, wiring or egress. Box flags are not exact collisions. No production release.'))
if __name__=='__main__':main()
