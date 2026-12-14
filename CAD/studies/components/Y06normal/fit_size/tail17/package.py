from pathlib import Path
import json,hashlib,subprocess,tarfile,sys,tempfile
D=Path(__file__).resolve().parent;top=D.parents[3];out=D.parent/'RAGNAR-9225-J211-B-overlay.tar.gz'
names='README.md gen.py gen.log tail.py tail_mesh.npz check.log radial.py radial.log ycheck.py ycheck.log show.py show.log Ragnar-9225-rear-tab.png package.py'.split()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
data={str((D/n).relative_to(top)):sha(D/n)for n in names}
(D/'HASHES.json').write_text(json.dumps(data,indent=2))
with tarfile.open(out,'w:gz')as t:
 for name in names+['HASHES.json']:t.add(D/name,arcname=str((D/name).relative_to(top)))
with tempfile.TemporaryDirectory()as td:
 p=Path(td);old=D.parent/'RAGNAR-9225-J211-P17-service.tar.gz';assert sha(old)=='451d30fb2700c565e1b5e41b36790c570a02ee4d8229a63c282ca4732814e4d5'
 for src in [old,out]:
  with tarfile.open(src)as f:f.extractall(td,filter='data')
 assert all(sha(p/k)==v for k,v in data.items())
 r=subprocess.run([sys.executable,str(p/D.relative_to(top)/'tail.py')],cwd=p/D.parent.parent.relative_to(top),check=True,capture_output=True)
 assert r.stdout==(D/'check.log').read_bytes()
 print('Verified',len(names),'hashes and replayed check.log',out.stat().st_size,sha(out))
