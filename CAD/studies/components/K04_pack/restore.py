"""Run after unpacking in a fresh folder. No downloads. Rebuild in an independent scratch copy only."""
from pathlib import Path
import json,hashlib,sys,os,subprocess,shutil
S=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def env(K):
 e=os.environ.copy()
 e.update(K_REPLAY=str(K),PYTHONPATH=str(K/'K03')+os.pathsep+os.getenv('PYTHONPATH',''),RAGNAR_K_ORIG=str(K/'assets'),RAGNAR_K_EXT=str(K/'assets'),RAGNAR_K_CACHE=str(K/'cache'),PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',OCP_NUM_THREADS='2')
 for key,mod in [('K2_DISPLAY','K'),('P12_DISPLAY','P'),('Y6_DISPLAY','Y'),('H09_DISPLAY','H')]:
  e[key]=str(K/'exchange'/mod)
 return e
def run(K,output):
 assert not output.exists(),'Refusing to overwrite'
 rows=(S/'SHA256SUMS').read_text().splitlines()
 for row in rows:
  chk,n=row.split('  ',1)
  assert sha(S/n)==chk,n
 print('verified',len(rows),'members',flush=True)
 assert sha(K/'K03'/'baseline.json')=='b504d2d06e30f5dfe8a44b43da02df510e719e3edae6aedf863dbb091f364001'
 deps=json.loads((S/'assembly.json').read_text())['source']
 for a,files in deps.items():
  for f,h in files.items():
   assert sha(K/'exchange'/a/f)==h,(a,f)
 e=env(K)
 shutil.copytree(S,output)
 def cmd(*args):subprocess.run([sys.executable,'-u',*args],cwd=output,check=True,env=e)
 for n in ['variant.py','stages.py','profiles.py','shoes.py','screenb.py','tip.py']:
  cmd(n)
 cmd('-c','import edge as g; g.os.chdir(g.B); m=g.build(); g.process(m); g.flat(m)')
 cmd('-c','import serviceb; serviceb.register()')
 checks=['K04A.json','assembly.json','profiles.json','K04B/K04B.json','K04B/K04B_profiles.json','K04B/screenB.json','K04B/shoes.json','K04B/T10.json','K04B/pull.json','K04B/option.json','K04B/wheel_access.json']
 for n in checks:
  x=json.loads((output/n).read_text());y=json.loads((S/n).read_text())
  if x!=y:raise ValueError('Report differs in '+n)
  print(n,'recovered',sha(output/n),flush=True)
 print('independent restore succeeded',flush=True)
if __name__=='__main__':
 if len(sys.argv)!=3:raise SystemExit('usage: python restore.py K03_unpacked_dir new_output_dir')
 run(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve())
