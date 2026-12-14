"""RAGNAR V2 | restore the design sources. Run K, Y, H in separate Python interpreters."""
from cadbank import *
def chassis():
 os.environ.update(RAGNAR_K_CACHE=str(Q/'cache'),RAGNAR_K_ORIG=str(Q/'assets'),RAGNAR_K_EXT=str(Q/'assets'),K_REPLAY=str(Q))
 sys.path[:0]=[str(Q/'K04_pack'),str(Q/'K03')]
 from edge import build,supplier
 m=build();gold=loadjson(Q/'K04_pack/K04B/K04B.json');outer=loadjson(Q/'K04_pack/K04B/T10.json')['caps']
 assert len(m.parts)==293 and len(outer)==8
 bolt=supplier('2802-0004-0010')
 c=Catalog('K')
 old,raw=c.lib('K')
 for n,v in m.parts.items():
  key=v.key;part=v.part;tr=v.M
  assert gold['placements'][n][0]==key and np.max(abs(np.array(gold['placements'][n][2])-tr))<1e-7
  if n in outer:key=outer[n]['candidate'];part=bolt;assert np.allclose(tr,outer[n]['same_matrix'])
  kind='stock' if key[:1].isdigit() or key.startswith('REV') else ('reservation' if ('reserve' in key or 'route' in key.lower()) else ('plate' if v.style in ['cheek','guard'] else 'team'))
  oldp=old.get(n,{})
  source=('K',oldp['id']) if oldp.get('sku')==key else None
  c.add(n,part,tr,key,kind,'ground',oldp.get('hex',v.style),prior=source,check=n.startswith(('Guard','Inner','Pack','REV_')),idkey=(key,id(part)) if kind!='stock' else key)
 c.finish()
 report(BANK/'K_drills.json',dict(holes=m.drills,contours=m.outlines,access=m.access))
def yaw():
 # All actual teeth, exact original rotating assembly, one enlarged carrier only
 os.environ['RAGNAR_CACHE']=str(ROOT/'ycache');sys.path[:0]=[str(Y/'Y06normal'),str(Q/'Y08')]
 import deck06 as d,proto as p
 a,m,tools,drills=d.model(full_teeth=True)
 c=Catalog('Y');prev,_=c.lib('Y')
 for n,v in m.ps.items():
  if n.startswith('Web'):continue
  if n in a.ps:q=a.ps[n];u=mat(a.motion(q.unit,0,0,0)*q.tr)
  else:q=v;u=mat(v.tr)
  assert abs(u[:3]-np.array(prev[n]['M'])).max()<1.e-5,(n,u,prev[n])
  part=q.part;src=('Y',prev[n]['id']);sku=q.sku
  if n=='YawBase':
   part=p.modify_fixed_plate(mv(q.part,u));sku='Y08 stationary carrier';u=mat();src=None
   assert np.allclose(box(part),loadjson(Q/'Y08/evidence/sheet.json')['updated'],atol=1e-4)
  if n in ['YawGear','YawPin']:src=None
  c.add(n,part,u,sku,q.kind,q.unit,prev[n]['hex'],prior=src)
 assert len(c.spec)==99
 for n,(s,col,k,sku) in p.model(full=True).items():
  c.add('Encoder_'+n,s,T(*p.C)@Z(p.ROT),sku,k,'follower' if n in ['Rotor','Hexrotor','Axial','Disc','Insert0'] else 'base',col)
 c.finish()
def hood():
 from check09 import whole,getslide,T as pos
 from guide12 import retrofit12
 from vendor import get
 m=retrofit12(whole());c=Catalog('H')
 ref,_=c.lib('H',ROOT/'h12')
 for k,q in m.ps.items():
  if not k.startswith('FootDeck_'):continue
  M,unit,tgt=m.tools[k]
  assert q.sku=='2800-0004-0008' and unit=='tower'
  q.sku='2802-0004-0008';q.part=get(q.sku);q.tr=M*pos(0,0,2.2)
 D={'Pollen':(0.,0.),'Nectar':(getslide(91.948),0.),'M':(0.,-20.)}
 places={}
 for state,(s,p) in D.items():
  for q,t in m.positioned(s,p,0.):
   n=q.name
   if n in ('RingInner','RingOuter','Deck')or n.startswith(('Cone_','YawWasher_','YawNut_','YawBolt_')):continue
   u=mat(pos(0,0,16)*t)
   assert abs(u[:3]-np.array(ref[n][state])).max()<1e-5,(n,state)
   places.setdefault(n,{})[state]=u
 assert len(places)==284
 for n,a in places.items():
  q=m.ps[n]
  c.add(n,q.part,a['M'],q.sku,q.kind,q.unit,ref[n]['hex'],prior=('H',ref[n]['id']),info=q.entry,options=a)
 c.finish()
 links={}
 for n,(M,u,tgt)in m.tools.items():
  if n in places:links[n]=dict(axis=mat(M),group=u,mate=tgt)
 report(BANK/'H_tools.json',links)
if __name__=='__main__':
 {'K':chassis,'H':hood,'Y':yaw}[sys.argv[1]]()
