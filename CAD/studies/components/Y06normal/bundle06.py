from pathlib import Path
import json,hashlib,io,tarfile,tempfile,shutil,os,sys,subprocess
D=Path(__file__).resolve().parent;R=D.parents[1]
def sig(s):return hashlib.sha256(s).hexdigest()
def collect():
 prefix=str(D.relative_to(R))+'/'
 each='''README06.md core06.json aux06.json oem06.json inner06.json deck06.py base06.py verify06.py exchange06.py joint06.py static06.py
 cut06.py outside06.py labels06.py fast06.py joinmesh06.py clear06.py outsidecheck06.py approach06.py approach55.py assembly06.py
 assembly55.py meshpath06.py meshpath55.py recovery06.py bundle06.py upright_compare06.json
 plate06.json mount.json checks06.json assembly06.json assembly55.json approach06.json approach55.json meshpath06.json meshpath55.json
 screen06.json internal06.json exterior06.json static06.json foot.json height.json outside06.datum.json outside06.sources.json
 detail06.png outside06.png'''.split()
 payload={prefix+k:(D/k).read_bytes() for k in each}
 for key in ('core06','aux06'):
  for name,expected in json.loads((D/(key+'.json')).read_text()).items():
   assert name.endswith(('.py','.json')),name
   b=(R/name).read_bytes();assert sig(b)==expected,name;payload[name]=b
 for name,expected in json.loads((D/'outside06.sources.json').read_text())['y06'].items():
  p0=D/'display'/name
  if not p0.exists():p0=Path('/tmp/rgn_y06')/name
  b=p0.read_bytes();assert sig(b)==expected;payload[prefix+'display/'+name]=b
 return payload
def main():
 payload=collect()
 if '--test' in sys.argv:
  with tempfile.TemporaryDirectory() as d0:
   tmp=Path(d0)
   for k,v in payload.items():
    p=tmp/k;p.parent.mkdir(exist_ok=True,parents=True);p.write_bytes(v)
   h=tmp/D.relative_to(R)
   env=os.environ.copy();env['PYTHONPATH']=os.pathsep.join(x for x in os.environ.get('PYTHONPATH','').split(os.pathsep) if x.startswith('/')and not x.startswith(str(R)))
   for ref in ('RAGNAR_C22','RAGNAR_MESH_CACHE'):env.pop(ref,None)
   subprocess.run([sys.executable,'-B','recovery06.py','--build','--teeth'],cwd=h,env=env,check=True)
   print('PASS: separate source tree, original source paths removed from PYTHONPATH.',flush=True)
  return
 f=D/'independent06.log'
 assert 'PASS: separate source tree' in f.read_text()
 payload[str(f.relative_to(R))]=f.read_bytes()
 payload['SHA256SUMS']=''.join(sig(v)+'  '+k+'\n' for k,v in sorted(payload.items())).encode()
 dst=D/'Ragnar-Y06-upright-K03-20261213.tar.gz'
 with tarfile.open(dst,'x:gz',compresslevel=7)as t:
  for k,v in sorted(payload.items()):
   tar=tarfile.TarInfo(k);tar.size=len(v);tar.mode=0o644;t.addfile(tar,io.BytesIO(v))
 with tarfile.open(dst) as t:
  assert len(t.getmembers())==len(payload)
  for k,v in payload.items():assert t.extractfile(k).read()==v
 dst.with_suffix('.sha256').write_text(sig(dst.read_bytes())+'  '+dst.name+'\n')
 print(dst.name,len(payload),dst.stat().st_size,sig(dst.read_bytes()))
if __name__=='__main__':main()
