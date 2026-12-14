"""Be sure the real fork does not intrude into the modeled bed approach (HOLD)."""
from rig import *
from pathlib import Path
from geometry import TRACK,W,R,FRONT_Z,FRONT_X
D=Path(__file__).resolve().parent
def main():
    a=loadjson(D/'geometry.json')['lead'];x0=a['rear_X'];z0=a['rear_Z']
    V=b0=bd.import_step(str(D/'FORK-LOW-P6-P4-HOLD.step'))
    M=next(s for s in V.solids() if box(s)[1,0]-box(s)[0,0]<70 and box(s)[1,1]-box(s)[0,1]<75)
    xyz,f,_=mesh(M,.10,.33);v=fcl.BVHModel();v.beginModel(len(f),len(xyz));v.addSubModel(xyz.astype(float),f);v.endModel()
    o=fcl.CollisionObject(v)
    def Z(x,d,r):
      p=np.arctan2(z0-FRONT_Z,FRONT_X-x0)
      E=np.sqrt(r*r-(TRACK-W/2-abs(d))**2)+R
      if x-x0>=E*np.sin(p):return z0-np.tan(p)*(x-x0)+E/np.cos(p)
      return z0+np.sqrt(E*E-(x-x0)**2)
    o1=[]
    for name,r in [('Pollen',35.56),('Nectar',45.974)]:
      for d in (-1.,0.,1.):
        m=[];u=[]
        for x in np.arange(0.,36.001,.5):
            z=Z(x,d,r);s=fcl.CollisionObject(fcl.Sphere(r),Ftr(T(x,d,z)));gap0=gap(s,o)
            if gap0<0:m.append([float(x),float(z)])
            else:u.append([float(gap0),float(x),float(z)])
        exact=[]
        for x,z in m[::max(1,len(m)//5)]:
            sphere=bd.Pos(x,d,z)*bd.Sphere(r);q=M.intersect(sphere)
            vol=sum(p.volume for p in q.solids())if q is not None else 0.
            exact.append([x,z,float(vol)])
        o1.append(dict(mode=name,wander_y_mm=d,positions=73,mesh_flags=len(m),first_last_flags=[m[0],m[-1]]if m else [],nearest=min(u,default=None),some_exact_hit_volumes_mm3=exact))
        print(o1[-1],flush=True)
    report(D/'contact.json',dict(results=o1,scope='Hard ball against the real slotted paddle at the low stop, half mm X steps, using whichever bed rail supports the ball higher. Nominal; no compliance, momentum, or full feed cycle.'))
if __name__=='__main__':main()
