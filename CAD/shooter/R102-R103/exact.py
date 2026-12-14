from assembly98 import Joined,part,cylinder
from rig import *
from diagonal_feed import cyl
from pathlib import Path
import build123d as b,json
D=Path(__file__).parent
A=Joined();u=np.deg2rad(55);axis=[-np.sin(u),0.,np.cos(u)]
sku='3632-4008-0032'
stock=part(sku)
bb0=stock.bounding_box().center()
# Original SKU origin and axle +Y checked in R98 datums. Orient on new axle along [-sin55,0,cos55].
Q=b.Plane(origin=(0,0,0),z_dir=axis).location*b.Rot(90,0,0)
wh=Q*b.Pos(-bb0.X,-bb0.Y,-bb0.Z)*stock
def meshof(s):
    v,f,_=mesh(s,.55,.65);z=fcl.BVHModel();z.beginModel(len(f),len(v));z.addSubModel(v.astype(float),f);z.endModel()
    return z,v
def make(mode):
    sh={}
    # Sides remain independently positioned in this witness. Real coupled selector is a blocker.
    hh=31.5 if mode=='Pollen' else 39.0
    for s in (-1.,1.):
      c=np.array([10.,s*(hh+16),217.]);a=np.array(axis)
      sh[f'Wheel {s}']=b.Pos(*c)*wh
      sh[f'REX shaft {s}']=cylinder(c+14.*a,a,4.65,18.)
      sh[f'Bearing 15x5 {s}']=cylinder(c+23.*a,a,7.5,5.)
    for n,o in sh.items():o.label=n
    return sh
route=json.loads((D/'contact2.json').read_text())[2][-1]
res={}
for mi,mode in enumerate(('Pollen','Nectar')):
   S=make(mode); C=b.Compound(children=list(S.values())); 
   for ext,ex in [('brep',b.export_brep),('step',b.export_step)]:
    file=D/f'R102-{mode}-SHORTCAP-HOLD.{ext}'
    if not file.exists():ex(C,str(file))
   fixed={n:meshof(g) for n,g in S.items()}
   hist=[]; rr=35.56 if mi==0 else 45.974
   for pitch in (-20.,0.,20.):
    for yaw in (-145.,-90.,-45.,0.,45.,90.,145.):
      G=A.group(mode,pitch,yaw)
      keep={n:g for k in ('frame','tower','hood')for n,g in G[k].items()}
      rot=Z(yaw); groups={k:(fcl.CollisionObject(o,Ftr(rot)),bb(points(v,rot)))for k,(o,v) in fixed.items()}
      near_limit=np.array([120.,120.,50.]); cen=np.array([0.,0.,220.]); keep={n:g for n,g in keep.items() if sep(bound(g),(cen-near_limit,cen+near_limit))<1.}
      allhits=[];narrow=0;nearest=[]
      XY=Yrot(0)
      for n,g in keep.items():
       B=bound(g)
       for name,(o,V) in groups.items():
        if sep(V,B)>4:continue
        d=gap(o,obj(g)); narrow+=1
        if d<0:allhits.append((name,n))
        if d>=0:nearest.append((d,name,n))
      historic={n for _,n in allhits if n in ('H/Outlet_-1','H/Outlet_1')}
      if yaw==0:
       # Sphere witnesses use solid ball geometry and baseline full hood even where it collides.
       ballrows=[]
       for x,z in np.asarray(route[mi][-1])[24::6]:
        R=fcl.CollisionObject(fcl.Sphere(rr),fcl.Transform(np.array([x,0.,z])))
        bb_=(np.array([x,0.,z])-rr,np.array([x,0.,z])+rr)
        hits=[];t=0
        for n,g in keep.items():
         if sep(bound(g),bb_)>1:continue
         t+=1
         if gap(R,obj(g))<0:hits.append(n)
        ballrows.append([x,z,t,hits])
      else:ballrows=None
      hist.append(dict(pitch=pitch,yaw=yaw,scope_clear_after_outlet_removal=not any(n not in historic for _,n in allhits),narrow=narrow,clashes=allhits,nearest=min(nearest,default=None),ball_route=ballrows))
   res[mode]=hist
   names=sorted({n for h in hist for _,n in h['clashes']}); ball=sorted({n for h in hist if h['ball_route'] for x,z,t,N in h['ball_route'] for n in N})
   print(mode,'wheel/shaft/brg hit',names,'ball path hit',ball,'comparisons',sum(h['narrow']for h in hist),flush=True)
(D/'exact.json').write_text(json.dumps(res,indent=2))
