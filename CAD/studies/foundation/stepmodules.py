"""Execute STEP writer and reader in separate processes. Losslessly pack a validated new STEP. No existing files are deleted."""
import os,sys,subprocess as sp,json,gzip,hashlib,shutil,resource
from pathlib import Path
def sha(f):
 with f as h:return hashlib.file_digest(h,'sha256').hexdigest()
def budget():resource.setrlimit(resource.RLIMIT_AS,(3700000000,3700000000))
def run(code):
 p=Path('exports')/('R00_guard05_'+code+'.step')
 gz=p.with_suffix('.step.gz')
 if not p.exists()and not gz.exists():
  assert shutil.disk_usage('.').free>1300000000
  sp.run([sys.executable,'-Bu','stepio.py',code],check=True,preexec_fn=budget)
 if p.is_file() and gz.is_file():
  assert sha(p.open('rb'))==sha(gzip.open(gz,'rb'))
  sp.run([sys.executable,'-Bu','stepio.py','read',str(p)],check=True,preexec_fn=budget)
 else:raise ValueError('Unpaired STEP '+str(p))
if __name__=='__main__':
 ok=[];bad=[]
 for i in sys.argv[1:]:
  try:run(i);ok.append(i)
  except Exception as e:print('Failed module',i,repr(e),flush=True);bad.append(i)
 print('PASS',ok,'HOLD',bad,flush=True)

