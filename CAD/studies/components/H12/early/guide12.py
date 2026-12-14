"""RAGNAR H12 — same-elevation twin guide cassette, geometry only. H09 kept immutable."""
from sample import *
from hood import ycut,ring,cyl,smooth
Y0=64.;V=6.;A=147.;T0=A-TH;J=T0-6.50;BF=J-2.;BR=A+40.;R1=205.
# End faces at hard stops; fixed and moving mirrored. Blind bore. Straight stock bridge.
HEADZ=(-4.,9.)
HEADY=45.5
def bolt12(m,key,ll,pt,axis,recv,unit='fixed'):
 M=T(*pt)*{'+Y':X(-90),'-Y':X(90),'-X':Y(-90)}[axis]
 sku='2800-0004-%04d'%ll
 part=b.import_brep(str(Path(os.environ['RAGNAR_CACHE'])/(sku+'.brep')))
 m.add(key,part,'bolt',M*X(180)*T(0,0,ll),unit,'stock',sku,recv)
 m.tools[key]=(M,unit,recv)
def insert(m,key,x,y,z,v,t):
 m.add(key,ring(x,y,z,2.825,2.05,6.,v),'bronze',T(),t,'envelope','M4 thermal insert','6 mm nominal, actual insert length and flush seat unverified')
def saddle(m,sgn):
 # Single printable cheek. All of the yoke, captive sleeves, and crossbars retain H09 centers.
 y=sgn*Y0
 z=V;case=m.ps['Orange_'+str(sgn)]
 cheek=case.show()
 # Rounded wings blend into bed side flat; build from rear bearing clamp face.
 zlo,zhi=-9.,14.
 # pad extends 6.5 in X; thicker root for the two M4 insert bores. Integrate, don't invent a printed overhang.
 pad=box(-(J+T0)/2,sgn*(40.+Y0+8)/2,(zlo+zhi)/2,6.5,Y0+8-40,zhi-zlo)
 stem=box(-(132.0+J)/2,sgn*45.5,(zlo+zhi)/2,J-132.,11.,zhi-zlo)
 web=box(-134.,sgn*43.,0,8.,6.,51.)
 # All four M4 idler seats retained. Relief ahead of bearing behind moving side.
 p=cheek.fuse(pad,stem,web)
 for u0,v0 in m.base+[m.dx,0]:p=p.cut(ycut(-u0,v0))
 p=p.cut(xs(J-1,z,y,8.5,-1,4.05),xs(T0+.1,z,y,1.4,1,6.2))
 for i,z1 in enumerate(HEADZ):
  z0=HEADY*sgn;axis=(1,0,0);a=-T0
  lead=b.Solid.make_cone(3.15,2.85,.3,b.Plane(origin=(a,z0,z1),z_dir=axis))
  p=p.cut(cyl(a-.1,z0,z1,2.85,8.,axis),lead)
  k=f'EmbedCap_{sgn}_{i}';insert(m,k,a+.05,z0,z1,axis,'slide')
  bolt12(m,f'CapBolt_{sgn}_{i}',10,(-A,z0,z1),'-X',k,'slide')
 assert p.is_valid and len(p.solids())==1
 case.part=p;case.tr=T();case.entry='One-piece cheek & bushing seat. Check flat placement, actual print support; do not machine.'
 # Exact same provisional bushing as H09
 a=-T0+.05
 sh=ring(a,y,z,6.,3.,1.2,(1,0,0)).fuse(ring(a+1.2,y,z,4.,3.,4.8,(1,0,0)))
 m.add(f'Bronze_{sgn}',sh,'amber',T(),'slide','team','ID6 OD8 L6 F12x1.2','Actual bushing clearance unmeasured.')
def bracket(m,s):
 # Gray side heel window encloses travel; upper and lower fastening pads on each stock thickness side.
 y=Y0*s
 m.add(f'Guide_rod_{s}',cyl(-129.125,y,V,3.,75.,(-1,0,0)),'bronze',T(),'fixed','team','6 mm plain rod','Captured smooth rod, no threading')
 for front,ua,ub,axisU,xloc in ((True,112.,BF,129.,121.),(False,BR,218.,205.,207.)):
  lab='Front' if front else 'Rear';name=f'{lab}_shoe_{s}'
  b0=box(-(ua+ub)/2,s*64,V,ub-ua,12.,28.)
  b0=b0.fillet(2.,b0.edges().filter_by(b.Axis.Y))
  if not front:
   b0=b0.cut(box(-191.,64.*s,20.,16.,20.,17.)) # V=11.5 allows the stock upper mounting heads and the driver double-sided
  b0=b0.cut(xs(axisU,V,y,22.,-1 if front else 1,3.075))
  for i,z in enumerate((-3.,15.)):
   key=f'Embed_{name}_{i}'
   b0=b0.cut(ycut(-xloc,z));axis=(0,-s,0)
   insert(m,key,-xloc,58*s,z,axis,'fixed')
   bolt12(m,'GuideFix_'+name+'_'+str(i),18,(-xloc,70*s,z),'+Y' if s>0 else '-Y',key)
  assert b0.is_valid and len(b0.solids())==1
  m.add(name,b0,'aqua',T(),'fixed','print','6 mm blind captured end','Flat mounting face, dry-jig real rod; clear rear before rod pull.')
 # Upper+lower symmetrical webs, with asymmetric gland and actuator holes.
 profile=[(-21,-21),(22,-21),(95,-39),(176,-40),(196,-51),(232,-51),(232,51),(112,51),(22,21),(-21,21)]
 plate=smooth(profile,6,4.)
 # windows travel -2..40 (saddle J..147) and pivot reach
 front=[(24,-7),(60,-16),(108,-23),(110,28),(84,25),(40,15),(24,7)]
 middle=[(132,-24),(181,-24),(189,-16),(189,12),(185,20),(181,29),(132,29)]
 # near fixed mounts at u192.91 V18,−30
 cuts=[smooth(front,6,4),smooth(middle,6,3.),ycut(0,0,6.35)]
 u=SER+DU;z=Z0
 for a,v in [(222.,43.5),(222.,-43.5)]+([(u-j,z+10+i)for i in(-26,22)for j in(-16,16)]if s<0 else []):cuts.append(ycut(-a,v))
 if s<0:cuts.append(smooth([(u-7,z-31),(u+7,z-31),(u+7,z-13),(u-7,z-13)],6,2.))
 for a in (-14.5,14.5):
  for v in (-14.5,14.5):cuts.extend([ycut(a,v),cyl(a,4.99 if s>0 else -.10,v,4.05,1.11)])
 for a in (121.,207.):
  for v in(-3.,15.):
   edge=b.Solid.make_cone(3.15,2.85,.3,b.Plane(origin=(-a,6. if s>0 else 0.,v),z_dir=(0,-s,0)))
   cuts.extend([ycut(-a,v,2.85),edge])
 plate=plate.cut(*cuts);assert plate.is_valid and len(plate.solids())==1
 m.ps[f'Gray_{s}'].part=plate
def retrofit12(m):
 for k in list(m.ps):
  if k=='Bridge09' or k.startswith(('Front_shoe_','Rear_shoe_','Guide_rod_','GuideFix_','Embed_','Shoe_','Bronze_')):
   del m.ps[k];m.tools.pop(k,None)
 q=box(-(A+T0)/2,0,2.5,TH,2*(Y0+8),23.)
 for s in [-1,1]:
  q=q.cut(xs(A+1,V,Y0*s,6.,1,3.6))
  for z1 in HEADZ:q=q.cut(xs(A+1,z1,HEADY*s,6.,1))
  saddle(m,s);bracket(m,s)
 assert q.is_valid and len(q.solids())==1
 m.add('Bridge12',q,'silver',T(),'slide','plate','3.43 mm flat blank','Simple flat strip with 6 holes. Hold for load/assembly test.')
 return m
def local():return retrofit12(adjust(study()))
def dynamic(m,d):
 changed=[k for k in m.ps if k.startswith(('Gray_','Orange_','Embed','CapBolt_','Guide','Front_shoe_','Rear_shoe_','Bronze_','Bridge12'))];pairs=[];seen=set()
 for k in changed:
  for n,p in m.ps.items():
   if n==k or (n,k)in seen:continue
   seen.add((k,n))
   pairs.append((k,n))
 res={};c=0
 for s in sorted(set(list(np.arange(-2,40.001,.5))+[float(getslide(91.948)),float(getslide(91.44))])):
  place_if(m,d,s,0.)
  for k,n in pairs:
   if s!=-2 and m.ps[k].unit==m.ps[n].unit:continue
   c+=1
   if fc(d[k][0],d[n][0]):res.setdefault(k+'/'+n,[]).append(s)
 print('Tests',c);print('Detected',[(k,(min(q),max(q)))for k,q in res.items() if not k.startswith(('Embed','GuideFix_','Bronze_'))])
 Path('mov.json').write_text(json.dumps(res,indent=1))
if __name__=='__main__':
 m=local();print('Model',len(m.ps));d=spec(m);print('FCL',len(d));dynamic(m,d)
