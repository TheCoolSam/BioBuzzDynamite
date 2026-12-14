"""Replay invariants without CAD software. Run from a fresh extraction."""
import hashlib,json,math
from pathlib import Path
p=Path(__file__).resolve().parent
r=p.parents[1]
def read(n):return json.loads((p/(n+'.json')).read_text())
for line in (r/'CHECKSUMS-H12.sha256').read_text().splitlines():
 digest,path=line.split('  ',1)
 assert hashlib.sha256((r/path).read_bytes()).hexdigest()==digest,path
d=read('details')
assert not any(d['mount'].values())
assert len([q for q,v in d['tools'].items() if q.startswith('GuideFix_') and not v])==8
assert set(k for k,v in d['tools'].items() if k.startswith('CapBolt_')and v)=={'CapBolt_-1_0','CapBolt_-1_1'}
for s in ('-1','1'):
 q=d['joints'][s]
 for k,stop,pushed,el in (('front','-2.0','-2.25',0),('rear','40.0','40.25',1)):
  assert q[k]['stroke'][stop][el]==[0.,0.]
  assert q[k]['stroke'][pushed][el][1]>1.
 assert abs(q['bearing']['carrier'][0]-.05)<1e-6
 assert abs(q['bearing']['cap'][0]-.125)<1e-6
 q=read('rodservice')
 assert len(q)==3 and all(not row[w+s]['collide']for w in('Guide_rod_','Rear_shoe_')for row in q.values())
assert read('early/rodservice')['0.0']['Rear_shoe_-1']['collide']['Support_screw_22_-16'][0]==3.5
assert 6.4<math.hypot(4,math.sqrt(24**2-18.75**2)-20)<6.43
assert read('exterior')['count']==688860 and len(read('exterior')['hits'])==4
assert read('bound')['Y06_vertical']>22.18
q=read('stage12');assert q['count']==112 and q['raw_boxes'][0][0]>3.27 and q['closest'][0][0]>8.
b=read('throat')
assert len(b)==18
a=[t for t in b if 'arc'in t['sweep']]
assert len(a)==6 and min(t['sweep']['arc'][0][0]for t in a)==1.026
assert min(t['gauge']['nose_approach']for t in a)>5.53
assert min(t['gauge']['free_spare']for t in b if t['gauge']['slide']==37.5)>11.31
assert min(t['gauge']['nose_approach']for t in b)<-13.9
assert max(t['gauge']['unsupported_before_first']for t in a)>77.8
g=read('mass12');vals=[g[j]['operating_samples']['0.85']['maximum']for j in ('H12','H09')]
assert 38.7<(vals[0]['mass_kg']-vals[1]['mass_kg'])*1000<38.9
assert vals[0]['gravity_Nm']>vals[1]['gravity_Nm']
print('Checksums, two guides/stops, blocked drives, three removal poses, envelope, matched entry, mismatch and mass replayed. HOLD.')
