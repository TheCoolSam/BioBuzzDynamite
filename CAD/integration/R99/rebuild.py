"""Rebuild native Astra CAD in the bundled core and check every recorded placement. Run only in a new extraction.
Each vendor reader which can temporarily use gigabytes is isolated in its own process. A failed stage raises.
"""
import os,sys,json,argparse,hashlib,subprocess,shutil
from pathlib import Path
from runtime99 import fclroot
HERE=Path(__file__).resolve().parent
C=HERE/'core';V='RAGNAR-V2-00-extra-STEP.tar.gz'
def digest(p):
 with p.open('rb')as s:return hashlib.file_digest(s,'sha256').hexdigest()
def preflight(dirs):
 refs=json.loads((C/'origins.json').read_text())
 refs[V]=dict(sha256='1cc8ad3a0c5661da910d51ef318854605b676f79d71b6321ba0b67c4ce6ee1fa',library_file_id='[archive ID omitted]')
 for k,r in refs.items():
  q=next((d/k for d in dirs if(d/k).is_file()),None)
  if not q:raise FileNotFoundError(k+' available as '+r['library_file_id'])
  if digest(q)!=r['sha256']:raise ValueError(k+' SHA256 did not match')
 print(len(refs),'source and vendor packages matched.',flush=True)
def isolate(args,env=None):
 print('Rebuilding',*args[:1],flush=True)
 subprocess.run([sys.executable,'-Bu',*args],env=env,cwd=C,check=True)
def run():
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--inputs',type=Path,nargs='+',default=[HERE.parent])
 parser.add_argument('--stage',default='verify-inputs,prep,K,Y,H,P,check,guard,stock')
 opt=parser.parse_args()
 inputs=[k.resolve()for k in opt.inputs]
 os.environ.update(PYTHONPATH=os.pathsep.join([str(C),str(fclroot())]),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OCP_NUM_THREADS='2',OMP_NUM_THREADS='1')
 sys.path.insert(0,str(C))
 import cold
 for stage in opt.stage.split(','):
  if stage=='verify-inputs':preflight(inputs)
  elif stage in ('prep','K','Y','H','check'):
   isolate(['cold.py','--stage',stage,'--inputs',*map(str,inputs)])
  elif stage=='P':
   env=cold.env()
   isolate(['pfiles/P10/balls.py'],env);isolate(['prior_front.py'],env)
   catalog=json.loads((C/'pfiles/P10/oem.json').read_text())
   for sku in catalog:
    print('P10',sku,flush=True)
    isolate(['-c','import sys;sys.path.insert(0,"pfiles/P10");import vendor as v;k=sys.argv[1];a=v.ensure(k);print(k,len(a.solids()))',sku],env)
   isolate(['pickcad.py'],env)
  elif stage=='guard':
   isolate(['-c','import updateframe as f;f.guard(f.base())'])
  elif stage=='stock':
   refs=json.loads((C/'vendor.json').read_text())
   for k in ['1145-0008-0064','1145-0010-0080','1204-0002-0001','2812-0004-0007','2800-0004-0008','2800-0004-0010','2800-0004-0014','2800-0004-0022','2802-0004-0008','1611-0514-4008','3417-4008-0016','3632-4008-0032','3632-4008-0048']:
    assert digest(C/'cache'/(k+'.step'))==refs[k][3],k
    isolate(['-c','from cadbank import stock;import sys;print(sys.argv[1],len(stock(sys.argv[1]).solids()))',k])
  else:raise ValueError(stage)
if __name__=='__main__':run()
