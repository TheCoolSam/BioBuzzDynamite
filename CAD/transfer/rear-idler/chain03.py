"""I03 • actual rising 05B chain versus a centered hard game piece. HOLD. No other source edited."""
from proof02 import *
from functools import lru_cache
GRID=Path(os.environ.get('GRID_BANK','/tmp/ragnar_gridlift'))
DXPIN=8/(2*tan(pi/10))
@lru_cache(None)
def chain_masters():
 # Straight pair from the official 44-link accessory. Index 96 is an inner plate, 126 outer.
 # The length of the accessory is not imposed on the P4 46-link loop.
 p=b.import_brep(str(GRID/'3315-0008-0044.brep')).solids()
 a=box(p[94]).mean(0);c=box(p[98]).mean(0)
 assert np.max(abs(c-a-[8,0,0]))<1.e-5
 out={}
 for name,idx in [('inner',range(94,100)),('outer',range(126,130))]:
  shift=-.5*(a+c) if name=='inner' else -.5*(a+c)-[8.,0.,0.]
  out[name]=mv(b.Compound(children=[p[i]for i in idx]),T(*shift))
  assert np.linalg.norm(box(out[name]).mean(0))<1.e-4
 out['grid']=b.import_brep(str(GRID/'3308-0008-0003.brep'))
 out['10T']=b.import_brep(str(GRID/'3307-4008-0010.brep'))
 return out
def loadcomp(m,name,t,k,sku=None,unit='chain',col='#aeb5c0'):
 s=chain_masters()[k]
 m[name]=dict(master=s,s=mv(s,t),key='v05B_'+k,T=t,unit=unit,sku=sku or '3315-0008-0044 straight '+k,col=col)
def row(x=-39.5,y=18.,count=18,home=41.,rear=False):
 d={};CL=['#aebdcb','#7b91a8']
 for h in [-1,1]:
  for i in range(count):
   k='inner'if i%2 else 'outer'
   if i==0 and not rear:k='grid'
   t=T(x+(-1 if rear else 1)*DXPIN,h*y,home+i*8.)@Yrot(-90 if rear else 90)
   loadcomp(d,'Return/'if False else ('Ret'if rear else 'Rise')+f'/{h}/{i:02}',t,k,'3308-0008-0003'if k=='grid'else None,col=CL[i%2])
 return d
def wheels(x=-39.5,y=18.,phase=0.):
 d={}
 for h in [-1,1]:
  for z in [37.,181.]:
   t=T(x,h*y,z)@Yrot(phase)@X(-90.)@T(-37.81052,-17.00513,-34.72869)
   loadcomp(d,f'Pinion/{h}/{int(z)}',t,'10T','3307-4008-0010','wheel','#687c97')
 return d
def orb(nm='Nectar',x=0.,y=0.,z=None):
 s={};r=rig.RADII[nm]
 if z is None:z=Zbed(r,x,y)
 add(s,'Orb/'+nm,b.Pos(x,y,z)*b.Sphere(r),'orb','#e49627'if nm=='Pollen'else '#d2c94c')
 return s
def check():
 d=row();k=packed(d,'I03');out={}
 for name,r in rig.RADII.items():
  z=Zbed(r,0.);a=orb(name);s=next(iter(a.values()))['s']
  keep=[];volume=0.;contacts=[]
  for n,q in d.items():
   if not n.startswith('Rise/1/'):continue
   if rig.sep(box(s),box(q['s']))>0:continue
   dm=q['s'].distance_to(b.Vertex(0.,0.,z))-r
   overlap=common(q['s'],s)if dm<0 else 0.
   keep.append([n,dm,overlap])
   volume+=overlap
  for y in (-1.,0.,1.):
   hits=[]
   for x in np.arange(36.,-.001,-.25):
    sphere=fcl.CollisionObject(fcl.Sphere(r),rig.Ftr(T(x,y,Zbed(r,x,y))))
    u=[n for n,q in k.items()if rig.gap(rig.obj(q),sphere)<0]
    if u:hits.append([x,u])
   contacts.append(dict(y=y,hits=len(hits),first=hits[0]if hits else None))
  print(name,z,'one row',volume,'most intrusion',min(keep,key=lambda q:q[1]),'first',contacts,flush=True)
  out[name]=dict(at_center_Z=z,one_positive_y_chain=keep,positive_y_sum_volume=volume,nearest=min(keep,key=lambda q:q[1]),approach=contacts)
  report(HERE/'evidence/chain03.json',out)
 # Chord front X is slightly more favorable than the pitch apothem. Still must clear at all chain phases.
 out['scope']='Actual 3315 inner/outer straight solids. Intersections summed per affected link on left chain at nominal X0. Links omit connecting-link oddities and lash. Two represented ascending spans only for approach queries from X36 to zero in 0.25 steps. No diagonal exit, loading, motor, chase or upper support assumed.'
 report(HERE/'evidence/chain03.json',out)
 j=packed(make(False,False));parts={n:v for n,v in j.items()if n.startswith(('J/Fork','J/Belt','J/Rear','J/REX'))}
 bdy=packed(orb(),'I03')
 picture({**parts,**k,**bdy},'I03-reject.png','I03    /    Existing chain lanes block centered loading','Nectar at its nominal bed height     •     Both 05B runs cross the ball     •     Existing Y ±18 mm rejected',eye=(-1.55,-1.01,.59),focus=(0,0,84),span=170.)
if __name__=='__main__':check()

