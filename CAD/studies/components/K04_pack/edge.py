"""K04B, a separate fit-study branch built on K04A. Do NOT redrill an existing K04A plate 2 mm away."""
from variant import *
import profiles,os
P=Path(__file__).resolve().parent
B=P/'K04B'
LOW=(-27,150)
def build():
 saved=k.RAIL;layout=k.coords
 k.RAIL=[(x,z+2 if z==26 else z)for x,z in saved]
 def shift(x,z,anti=False):
  if z==28 and x in LOW and not anti:return list(reversed(layout(x,z,True)))
  return layout(x,z,anti)
 k.coords=shift
 try:m=new_body()
 finally:k.RAIL=saved;k.coords=layout
 for side in ('L','R'):
  name='Rail'+side+'2_I1';src='Rail'+side+'0_I1'
  orig=m.parts[name];other=m.parts[src]
  assert orig.key=='2800-0004-0012'and other.key=='2802-0004-0012'
  M=k.T(177,0,0)@other.M
  m.parts[name]=dataclasses.replace(other,label=name,M=M)
  (x,y,z),vec,r=m.access[src]
  assert (x,z)==(-35,36) and m.access[name][0][0]==142
  m.access[name]=((x+177,y,z),vec,r)
 for side in ('L','R'):
  for word in ['Inner','Guard']:
   tag=word+'_'+side
   m.parts[tag]=dataclasses.replace(m.parts[tag],key='CUSTOM_K04B_'+word)
 return m
def process(m):
 stock=json.loads((P/'K04A.json').read_text())
 data={n:[v.key,v.style,v.M.round(8).tolist()]for n,v in m.parts.items()}
 changed=sorted(n for n in data if data[n]!=stock['placements'][n])
 assert len(data)==293 and len(changed)==24
 assert all(n.startswith(('Rail','Inner','Guard'))for n in changed)
 for q in ['Inner','Guard']:
  assert len(m.drills[q])==len(stock['board'][q])
  assert sorted([t for t in m.drills[q]if t[0]in [-35,-19,142,158] and t[1]<44])==[(-35,36,4.4),(-19,20,4.4),(142,36,4.4),(158,20,4.4)]
 assert not any(v[1]for n,v in m.access.items() if len(v)!=3)
 Path('K04B.json').write_text(json.dumps(dict(base=stock['base'],from_K04A=digest(P/'K04A.json'),board=m.drills,changed=changed,placements=data,tools=m.access),indent=1,default=lambda x:x.tolist()))
 print('same',len(data)-len(changed),'changed',changed,flush=True)
def flat(m):
 rows={}
 for name in ('Guard','Inner'):
  a=m[name+'_L'];d=m[name+'_R']
  assert profiles.drillrec(profiles.flatface(a))==profiles.drillrec(profiles.flatface(d))
  u=profiles.check(name,a,m.drills[name]);f=Path(u['file']);g=Path(f.name.replace('K04A_','K04B_'));f.replace(g);u['file']=g.name
  rows[name]=u
  w=profiles.flatface(a).outer_wire()
  u['perimeter_min_per_diameter']={}
  for x,z,dia in m.drills[name]:
   from build123d import Vertex
   clearance=w.distance_to(Vertex(x,k.bo(a,True)[0,1],z))-dia/2
   key=str(dia);u['perimeter_min_per_diameter'][key]=min(clearance,u['perimeter_min_per_diameter'].get(key,1000.))
  assert u['perimeter_min_per_diameter']['4.4']>=3.799
  if name=='Guard':assert abs(u['perimeter_min_per_diameter']['10.5']-2.75)<.0001
  print(name,'by size',u['perimeter_min_per_diameter'],flush=True)
 Path('K04B_profiles.json').write_text(json.dumps(rows,indent=1))
def export(m):
 from render import Bridge,Render,COLORS
 data=json.loads(Path('K04B.json').read_text());r=Render(Bridge(m));raw={};numbers={};items={}
 for n in data['changed']:
  unit=m.parts[n]
  if unit.key not in numbers:
   j='K04B_%d'%len(numbers);numbers[unit.key]=j
   raw['v'+j],raw['f'+j]=r.mesh(unit.part,n)
  j=numbers[unit.key];M=unit.M[:3]
  points=raw['v'+j]@M[:,:3].T+M[:,3]
  items[n]=dict(id=j,sku=unit.key,tint=unit.style,hex=COLORS[unit.style],M=M.tolist(),bounds=[points.min(0).tolist(),points.max(0).tolist()])
 Path('patchB.json').write_text(json.dumps(items,indent=1))
 np.savez_compressed('patchB.npz',**raw)
def exact(m):
 out={}
 for side,sgn in [('L',1),('R',-1)]:
  for ix,ax in [(0,'R'),(2,'F')]:
   k1='Rail'+side+str(ix);s= m[k1+'_I1'];motor=m[ax+side+'_barrel']
   assert abs(k.bo(s,True).mean(0)[2]-36)<.0001
   assert abs(k.bo(s,True).mean(0)[0]-(-35 if ix==0 else 142))<.0001
   d=k.dist(s,motor)
   assert d>2
   out[k1]=dict(to_motor=d,inner_datum=k.bo(s,True).mean(0).round(5).tolist())
   print(k1,'exact motor',d,flush=True)
 Path('K04B_clear.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':
 B.mkdir(exist_ok=True);os.chdir(B);m=build();process(m);flat(m);export(m)
 if os.getenv("K_DENSE_FACE_CHECK"):exact(m)
