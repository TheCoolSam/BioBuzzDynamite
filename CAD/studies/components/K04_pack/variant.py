"""Non-destructive K04A chassis branch. Geometry/staging review only, NOT A FABRICATION RELEASE."""
from pathlib import Path
import os,hashlib,json,dataclasses,numpy as np
import chassis as k
from cable import routes
from build123d import import_step
S=Path(__file__).resolve().parent
BASE=Path(k.__file__).parent/'baseline.json'
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert digest(BASE)=='b504d2d06e30f5dfe8a44b43da02df510e719e3edae6aedf863dbb091f364001'
def supplier(id):
 f=S/(id+'.step')
 assert digest(f)==json.loads(f.with_suffix('.json').read_text())['files'][f.name]['sha256']
 return import_step(f)
def new_body(clock=True,shim=True):
 # Chassis parametric template: four original plates with one through-hole moved per plate.
 saved=k.TIP
 assert saved[1]==(-139,21)
 k.TIP=[saved[0],(-140,20),*saved[2:]]
 try:m=routes(k.Chassis(battery=True))
 finally:k.TIP=saved
 rod=supplier('2808-0004-0020')
 for side,sign in [('L',1),('R',-1)]:
  tag='Tie'+side+'1_I'; old=m.parts.pop(tag);m.access.pop(tag)
  assert old.key=='2802-0004-0012'
  # CAD 20 mm stud along local -Z. Global endpoints |Y|122.5...142.5.
  m.add('CornerStud_'+side,'2808-0004-0020','shaft',k.T(-140,sign*122.5,20)@k.X(90*sign),rod)
  for word in ['Inner','Guard']:
   key=word+'_'+side
   m.parts[key]=dataclasses.replace(m.parts[key],key='CUSTOM_K04A_'+word)
 if shim:
  part=supplier('2807-0811-1000')
  for corner in ('FL','FR','RL','RR'):
   k1=corner+'_clipshim0';k2=corner+'_clipshim1'
   assert m.parts[k1].key==m.parts[k2].key=='2807-0811-0500'
   old=m.parts.pop(k1);m.parts.pop(k2)
   m.add(corner+'_clipshim','2807-0811-1000','shim',old.M,part)
 if clock:
  for a,row in json.loads((S/'sweep.json').read_text())['clock_patch'].items():
   v=m.parts[a];target=np.array(row['delta'])@v.M
   assert abs(target[:3]-row['after'][:3]).max()<.00001
   m.parts[a]=dataclasses.replace(v,M=target)
 return m
def check(m):
 stock=json.loads(BASE.read_text())['placements']
 data={x:[v.key,v.style,v.M.round(8).tolist()] for x,v in m.parts.items()}
 changed=sorted(x for x in data if stock.get(x)!=data[x]);removed=sorted(set(stock)-set(data))
 print('placements',len(data),'unchanged',len(data)-len(changed),'changed',changed,'removed',removed,flush=True)
 assert len(m.parts)==293 and len(changed)==18 and len(removed)==10
 for word in ['Inner','Guard']:
  plate=m.parts[word+'_L'].part;assert plate.is_valid
  assert len(m.drills[word])==len(json.loads((BASE.with_name('dims.json')).read_text())['drills'][word])
  assert (-140,20,4.4)in m.drills[word] and (-139,21,4.4)not in m.drills[word]
 for side,sign in [('L',1),('R',-1)]:
  stud=m['CornerStud_'+side]
  p=k.bo(stud,True)
  print(side,'stud',p,flush=True)
  assert np.max(np.abs(np.sort(np.abs(p[:,1]))-[122.5,142.5]))<.0001
  assert k.common(stud,m['Inner_'+side])<1e-5
  assert k.common(stud,m['Guard_'+side])<1e-5
  print('rod to web',k.dist(stud,m['Inner_'+side]),flush=True)
 out=dict(base=digest(BASE),new_sha={name:digest(S/(name+'.step'))for name in ['2808-0004-0020','2807-0811-1000']},board=m.drills,changed=changed,removed=removed,placements=data,tools=m.access)
 Path('K04A.json').write_text(json.dumps(out,indent=1,default=lambda x:x.tolist()))
if __name__=='__main__':check(new_body())
