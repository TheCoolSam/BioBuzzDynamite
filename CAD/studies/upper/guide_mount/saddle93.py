"""Local square-rail saddle with removable keeper. HOLD: no structural rail mount."""
from cad73 import *
from cadbank import box as exactbb
U=Path(__file__).parent
OLD=Path('/opt/ragnar-workbench/staging/ragnar_r68')
v=updated(base())
X=-61.;Z=301.;Y=32.
def bx(x,y,z,a,c,d):return b.Pos(x,y,z)*b.Box(a,c,d)
def hole(x,y,z,r,l):return b.Pos(x,y,z)*b.Cylinder(r,l)
def vol(o):return sum(s.volume for s in o.solids()) if o is not None else 0.
def solid(o):return o.is_valid and len(o.solids())==1
def shaped(x,y,z):
 g=b.import_brep(str(OLD/'R86-Pollen-shuttle-not-loaded.brep'))
 # Base starts just below the top of R86's tie: bonded, no print threads.
 foot=bx(x,y,z-7.60,6.,12.,4.0)
 base0=bx(x,y,z-6.475,30.,12.,4.65)
 cheeks=bx(x,y,z,16.0,12.,8.3)-bx(x,y,z+.15,8.30,14.,8.30)
 base=base0+cheeks
 cap=bx(x,y,z+5.65,30.,12.,3.0)
 # Exposed bolt ends w/plain nuts; common M4 hardware, open top/underside tool approach.
 for xx in [x-10.5,x+10.5]:
  base-=hole(xx,y,z-5,2.2,15.)
  cap-=hole(xx,y,z+5,2.2,10.)
 return g+foot+base,cap,bx(x,y+14.,z,8.,52.,8.)
def fob(s):
 return model(s)
def local(x,y,z):
 A,B,C=shaped(x,y,z)
 if not all(map(solid,(A,B,C))):return None
 return A,B,C
if __name__=='__main__':
 # Penetration measured by exact native kernel, not only face-mesh collisions.
 legacy=b.import_brep('/opt/ragnar-workbench/staging/ragnar_r90/R92-Pollen-side-guide-study-HOLD.brep').solids()
 data={'R92_guide_rail_intersection_mm3':vol(legacy[0].intersect(legacy[-1]))}
 found=[]
 for z in (300.,301.,302.):
  for x in (X,):
   solids=local(x,Y,z)
   if solids is None:continue
   A,B,C=solids
   swept_rail=bx(x,Y,z,8.,80.,8.)
   ins=(vol(A.intersect(swept_rail)),vol(B.intersect(swept_rail)),vol(A.intersect(B)))
   if max(ins)>1e-5:continue
   found.append((x,Y,z,ins,solids))
 assert found,'no exact local candidates'
 x,y,z,ins,solids=min(found,key=lambda x:abs(x[0]-X)+abs(x[2]-Z))
 A,B,C=solids
 print("exact local sweep",x,y,z,ins,flush=True)
 # Exclude only legacy module under replacement, based on actual scene unit labels.
 scene_filter=lambda n,g: stock_parts(n) or (n.startswith('H/') and g['unit'] in ('wheel','reservation','pinion','sector','tower','static','module'))
 R={}
 GG=[fob(g) for g in (A,B,C)]
 # mesh helper returns native BVH object; to move create separate translated CAD once per sample.
 for mode in RADII:
  aa=[(fob(b.Pos(0,float(k),0)*A),fob(b.Pos(0,float(k),0)*B)) for k in [0.,7.,14.,21.,28.]]
  worst=(10.,'',0.,0.)
  rr=RADII[mode]; extra=parts(rr,118. if mode=='Pollen' else 114.)
  for p in np.arange(-20.,20.01,2.):
   allscene=scene(v,mode,pitch=p)
   keep={n:g for n,g in allscene.items() if scene_filter(n,g)}
   q=atlas(keep,[-170,-105,155],[145,115,445])
   assert len(q)>10
   q2=[(n,g,B_) for n,B_,g in q]
   for d,k in zip(aa,(0.,7.,14.,21.,28.)):
    for i,(m,B_,_) in enumerate((*d,GG[2])):
     for n,o,bb_ in q2+[(n,o,bb_)for n,(o,bb_) in extra]:
      if sep(B_,bb_)<worst[0]:
       worst=min(worst,(gap(m,ob(n,o) if isinstance(o,dict) else o),f'{i}:{n}',float(p),k))
  R[mode]=dict(mesh_min=worst,retained_count=len(q))
 # End-state BREP readback. No fabrication exports for held design.
 for m,s in [('Pollen',0),('Nectar',28)]:
  Cmp=b.Compound(children=[b.Pos(0,s,0)*A,b.Pos(0,s,0)*B,C]);path=U/f'R93-{m}-Saddle-HOLD.brep'
  b.export_brep(Cmp,str(path))
  E=b.import_brep(str(path));assert len(E.solids())==3
  R[m]['roundtrip_bbox_absmax']=float(abs(exactbb(E)-exactbb(Cmp)).max())
 data.update(layout=[x,y,z],max_internal_intersection_mm3=max(ins),local_stroke_check='continuous exact straight full-stroke sweep',scene=R,passing_local_variants=len(found))
 print(json.dumps(data,indent=2),flush=True)
 (U/'saddle93.json').write_text(json.dumps(data,indent=2))
