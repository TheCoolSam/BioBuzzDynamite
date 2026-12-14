"""Validate and regenerate a *separate* Y06 checkpoint copy. Never fetch or replace vendor content."""
import json,os,sys,hashlib,tempfile,subprocess
from pathlib import Path
H=Path(__file__).resolve().parent;ROOT=H.parents[1]
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify():
 for s in ['core06','aux06']:
  for n,v in json.loads((H/(s+'.json')).read_text()).items():
   p=ROOT/n
   assert p.resolve().is_relative_to(ROOT) and p.is_file() and digest(p)==v,n
 data=H/'display'
 for n,v in json.loads((H/'outside06.sources.json').read_text())['y06'].items():
  assert digest(data/n)==v,n
 print('Validated archives: reconstruction scripts, K03 interface, exact Y06 exchange.',flush=True)
 if '--build' not in sys.argv:return
 q=Path(os.environ.get('RAGNAR_CACHE',ROOT/'oem')).resolve();spec=json.loads((H/'oem06.json').read_text())
 for code,meta in spec.items():
  p=q/(code+'.step')
  assert p.is_file() and p.stat().st_size==meta[4] and digest(p)==meta[3],code
 print('Input checks passed:',len(spec),'STEP files',flush=True)
 env=os.environ.copy()
 env.update(OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',RAGNAR_CACHE=str(q),RAGNAR_C22=str(ROOT/'ragnar_shooter_dec12/C23'))
 env['PYTHONPATH']=os.pathsep.join([str(H),str(ROOT/'ragnar_shooter_dec12/C23'),str(ROOT/'ragnar_yaw_dec12/Y02'),str(ROOT/'ragnar_shooter_dec12/C24'),env.get('PYTHONPATH','')])
 with tempfile.TemporaryDirectory() as s0:
  dst=Path(s0);env['OUT_Y06']=str(dst/'gen');env.pop('RAGNAR_TRUE_YAW_TEETH',None)
  def run():
   subprocess.run([sys.executable,'-B',str(H/'exchange06.py')],cwd=dst,env=env,check=True)
  run()
  import numpy as np
  def equal(ref,trial):
   raw=json.loads(ref.read_text());o=json.loads(trial.read_text()); assert raw.keys()==o.keys() and len(o)==99
   for n,m in o.items():
    assert m['sku']==raw[n]['sku']
    for key in ('M','bounds'):assert np.allclose(m[key],raw[n][key],rtol=0,atol=.01),(n,key)
  equal(data/'parts.json',dst/'gen/parts.json')
  print('99 placements match archived stock parts. Display/placement byte-identical:',[digest(data/n)==digest(dst/'gen'/n) for n in ('display.npz','parts.json')],flush=True)
  if '--teeth' in sys.argv:
   env['OUT_Y06']=str(dst/'real');env['RAGNAR_TRUE_YAW_TEETH']='1'
   run()
   tooth=json.loads((H/'meshpath55.json').read_text());A=json.loads((dst/'real/parts.json').read_text());mesh=np.load(dst/'real/display.npz')
   assert len(A)==99
   for n,mn in [('YawGear',50000),('YawPin',10000)]:
    count=len(mesh['f'+A[n]['id']]);assert count>=mn
    print(n,'triangles',count,flush=True)
   print('True tooth display/placement byte-identical:',[digest(dst/'real'/n)==v for n,v in tooth['hashes'].items()],flush=True)
if __name__=='__main__':verify()
