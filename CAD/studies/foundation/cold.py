"""RAGNAR V2 origin rebuild. No network, does not use previous mesh caches as sources of solids.
Extract source bundle to a NEW folder. Use python3 -Bu cold.py --inputs /path/to/inputs [other_folder] --stage prep,base,check
Optional split stages: prep,K,Y,H,P,check. Logs are always appended, preserving any previous failure.
"""
from pathlib import Path as P
import sys,os,shutil,subprocess as sp,json,tarfile,hashlib,argparse,ast,io
R=P(__file__).resolve().parent
Q=R/'base';H=Q/'ragnar_hood_dec12';Y=Q/'ragnar_yaw_dec12';C=Q/'ragnar_shooter_dec12/C23';A=Q/'Ragnar-H01-P01-geometry-20261212'
cache=R/'cache'
def read(p):return json.loads(P(p).read_text())
def sha(p):
 with P(p).open('rb')as f:return hashlib.file_digest(f,'sha256').hexdigest()
def validate(p,h):
 if sha(p)!=h:raise ValueError('Input hash mismatch '+str(p))
 return p
def env():
 e=os.environ.copy()
 pp=[H/'H12',H/'H09',H,C,C.parent/'C24',Q/'ragnar_motor_dec12/M02',Y/'Y06normal',Y/'Y03',Y/'Y02',R]
 pp+=[k for k in e.get('PYTHONPATH','').split(os.pathsep)if k]
 e.update(RAGNAR_CACHE=str(cache),RAGNAR_C22=str(C),OUT_H09=str(R/'h09'),OUT_H12=str(R/'h12'),OUT_P12=str(Q/'exchange/P'),OUT_K03=str(Q/'exchange/K'),OUT_Y06=str(R/'y06'),PYTHONPATH=os.pathsep.join(map(str,pp)),OCP_NUM_THREADS='2',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',XDG_CACHE_HOME=str(R/'cad-cache'))
 return e
def run(*args,cwd=R,e=None):
 print('RUN',*map(str,args),flush=True)
 sp.run([sys.executable,'-Bu',*map(str,args)],cwd=cwd,env=e or env(),check=True)
def unpack(file,where,accept=lambda f:True):
 where=P(where).resolve();total=0
 with tarfile.open(file,'r:*')as tf:
  for m in tf:
   if not m.isfile() or not accept(m.name):continue
   if m.size>155000000 or total+m.size>570000000:raise ValueError('Member budget exceeded')
   total+=m.size;p=(where/m.name).resolve()
   if not p.is_relative_to(where):raise ValueError(m.name)
   if p.exists():
    if sha(p)!=hashlib.sha256(tf.extractfile(m).read()).hexdigest():raise ValueError('Conflict '+m.name)
    continue
   p.parent.mkdir(exist_ok=True,parents=True)
   with p.open('xb') as dest:shutil.copyfileobj(tf.extractfile(m),dest)
def prep(dirs):
 if any(p.exists()for p in [Q,cache,R/'stand',R/'pfiles']):raise SystemExit('Use a fresh extraction for prep.')
 if shutil.disk_usage(R).free<2650000000:raise SystemExit('Allow 2.65 GB free for the base replay.')
 origins=read(R/'origins.json');sources={}
 def search(n,h):
  p=next((d/n for d in dirs if (d/n).is_file()),None)
  if p is None:raise FileNotFoundError(n)
  return validate(p,h)
 for n,d in origins.items():sources[n]=search(n,d['sha256'])
 addon='RAGNAR-V2-00-extra-STEP.tar.gz'
 src=search(addon,'1cc8ad3a0c5661da910d51ef318854605b676f79d71b6321ba0b67c4ce6ee1fa')
 def key(a):return next(sources[n] for n in sources if n.startswith(a))
 print('Verified all original checkpoints and supplemental OEMs.',flush=True)
 run(key('RAGNAR_9225_K03'),'--unpack',Q)
 for a in ['Ragnar-Y06','RAGNAR-9225-J211-B','RAGNAR-9225-J211-P17','RAGNAR-9225-J211-C','Ragnar-H01','Ragnar-H08','Ragnar-H09','Ragnar-H12','RAGNAR_K04','RAGNAR-9225-Y08']:unpack(key(a),Q)
 unpack(key('RAGNAR_9225_821'),R/'parent')
 unpack(key('RAGNAR_P12_front'),R/'parent',lambda n:n.endswith('display.npz'))
 run(R/'parent/retrieve_mesh.py',Q,R/'parent/rgn_p12/display.npz',Y/'Y06normal/display/display.npz')
 run(key('RAGNAR_P10_source'),R/'pfiles/P10')
 cache.mkdir()
 # Enforce the same archive contents even if the private originals were gathered into different folders.
 arc=R/'archive';arc.mkdir()
 for n in read(A/'archives.json'):(arc/n).symlink_to(sources[n])
 run(A/'restore.py','--archives',arc)
 for sub in ['ragnar_hood_dec12/pstock','ragnar_motor_dec12/M02']:
  folder=Q/sub;folder.mkdir(parents=True,exist_ok=True)
  for p in (A/sub).iterdir():
   if p.suffix in ['.step','.json']:
    if (folder/p.name).exists():validate(folder/p.name,sha(p))
    else:shutil.copy2(p,folder/p.name)
 unpack(src,cache,lambda n:n.endswith('.step'))
 for name,expected in read(R/'supplement.json').items():validate(cache/name,expected)
 for sku,ref in read(R/'vendor.json').items():
  name=sku+'.step';p=cache/name
  if not p.is_file():
   q=next((k/name for k in (Q/'assets',H/'pstock',Q/'ragnar_motor_dec12/M02')if(k/name).is_file()),None)
   if q is None:raise FileNotFoundError(name)
   shutil.copy2(q,p)
  validate(p,ref[3])
 (R/'ycache').mkdir()
 for sku,ref in read(Y/'Y06normal/oem06.json').items():
  p=validate(cache/(sku+'.step'),ref[3]);(R/'ycache'/p.name).symlink_to(p)
 for n in ['H08B_SHA256SUMS','CHECKSUMS-H09.sha256','CHECKSUMS-H12.sha256']:
  for row in (Q/n).read_text().splitlines():
   h,name=row.split(maxsplit=1);validate(Q/name,h)
 print('PREP OK',len(list(cache.glob('*.step'))),'vendor STEP inputs, 8 parent display hashes and source overlays verified.',flush=True)
def chassis():
 run('replay.py',cwd=Q/'K03')
 run('basecad.py','K')
def yaw():
 run('replay.py',cwd=Q/'Y08')
 run('basecad.py','Y')
def hood():
 os.environ.update(env())
 import build123d as b
 for p in list((H/'pstock').glob('*.step'))+[cache/(x+'.step')for x in ('2800-0004-0018','2800-0004-0010')]:
  dest=cache/(('H01_' if p.parent!=cache else '')+p.stem+'.brep')
  if not dest.is_file():
   print('reading',p.name,flush=True);b.export_brep(b.import_step(p),dest)
 run('-c','import export09;export09.export();import publish12;publish12.publish(publish12.local())')
 run('basecad.py','H')
def pickup():
 run('pfiles/P10/balls.py')
 run('prior_front.py')
 run('pfiles/P10/vendor.py')
 run('pickcad.py')
def verify():
 import numpy as np
 count=0
 for tag in 'KYPH':
  n=read(R/'stand'/(tag+'.json'));ref=read(R/'gold'/(tag+'.json'))
  assert set(n)==set(ref),tag
  count+=len(n)
  for k,a in n.items():
   b=ref[k]
   for key in ['sku','unit','kind']:assert a[key]==b[key],(k,key)
   assert np.max(abs(np.array(a['T'])-b['T']))<1e-6,(tag,k)
   for suffix in ['.npz','.brepz']:assert (R/'stand'/(a['key']+suffix)).stat().st_size>100
   for key,t in a['alt'].items():assert np.max(abs(np.array(t)-b['alt'][key]))<1e-6,(k,key)
   comp=read(R/'stand'/(tag+'_components.json'))[a['key']]
   orig=read(R/'gold'/(tag+'_components.json'))[b['key']]
   assert comp['solids']==orig['solids'],(tag,k)
   assert np.max(abs(np.array(comp['bounds'])-orig['bounds']))<.12,(tag,k)
  print('PASS',tag,len(n),flush=True)
 assert count==804
 print('Signed assembly placement and component records verified',count,flush=True)
def main():
 os.chdir(R)
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--inputs',nargs='+',type=P,default=[R.parent]);ap.add_argument('--stage',default='prep,base,check')
 args=ap.parse_args()
 for s in args.stage.replace('base','K,Y,H,P').split(','):
  {'prep':lambda:prep([p.resolve()for p in args.inputs]),'K':chassis,'Y':yaw,'H':hood,'P':pickup,'check':verify}[s]()
if __name__=='__main__':main()

