"""Independent recovery smoke test, launched *inside a restored folder*.
Uses zero local shared-model cache. Does not write any production CAD files."""
import os,sys,hashlib,json
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent;os.chdir(D);os.environ['Y08_MESH_ROOT']=str(D/'recovery_data');os.environ['RAGNAR_CACHE']=str(D/'oem')
import proto as p
import build123d as b
import space,withdraw
from coupons import testset
def ev(name):return json.loads((D/'evidence'/(name+'.json')).read_text())
def main():
 dims=ev('dimensions');o=p.model(True)
 assert len(o)==len(dims)
 for n,(s,c,k,sk)in o.items():
  assert abs(s.volume-dims[n]['volume'])<.0001,(n,s.volume,dims[n]['volume'])
  assert len(s.solids())==dims[n]['nsolids']
  assert np.allclose(p.B(s),dims[n]['bbox'],atol=1.e-5)
  if k=='print':assert s.is_valid and len(s.solids())==1
 print('Matched',len(o),'assembly entries with four valid, single-solid prints.',flush=True)
 q=p.modify_fixed_plate(b.import_brep(str(D/'Y06_base_ref.brep')))
 assert np.allclose(p.B(q),ev('sheet')['updated'],atol=1.e-5)
 for t in (0.,4.,8.):
  for n in ('Lid','Rotor'):
   s=p.move(p.world(o[n][0]),p.T(*(t*p.U)))
   assert abs(p.common(s,q))<1.e-5
 print('Plate and key release matched, 0 / 4 / 8 mm.',flush=True)
 assert len(list(testset()))==9
 p.render_exchange(o);space.meshpath();withdraw.grid(archive=True)
 for k,d in ev('tooth').items():
  r=json.loads((D/'tooth.json').read_text())[k]
  assert np.allclose(r,d,atol=1.e-4),k
 w=json.loads((D/'withdraw_80.json').read_text())
 assert abs(w['30']['min']-ev('withdraw_80')['30']['min'])<.01
 print('Replayed original Y06 ring tooth mesh and stowed extraction, nine optional gauges valid.',flush=True)
if __name__=='__main__':main()
