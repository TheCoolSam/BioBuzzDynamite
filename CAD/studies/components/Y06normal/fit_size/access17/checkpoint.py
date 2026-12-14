from pathlib import Path
import json,hashlib,subprocess,tarfile,sys,tempfile
D=Path(__file__).resolve().parent;top=D.parents[3];out=D.parent/'RAGNAR-9225-J211-C-window.tar.gz'
names='README.md release.py release.log face.py bolts.py face.log bolts.log drivers.py access.log access_off.json access_on.json lkey.py lkey2.py lkey.log long.log slot.npz slotB.npz slotcad.py slotBcad.py slot.log slotB.log slot_access.py slot_access.log fullkey.py fullkey.log insertion.py insertion.log checkpoint.py'.split()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
data={str((D/n).relative_to(top)):sha(D/n)for n in names}
(D/'HASHES.json').write_text(json.dumps(data,indent=2))
with tarfile.open(out,'w:gz')as t:
 for name in names+['HASHES.json']:t.add(D/name,arcname=str((D/name).relative_to(top)))
with tempfile.TemporaryDirectory()as td:
 p=Path(td);old=D.parent/'RAGNAR-9225-J211-P17-service.tar.gz';assert sha(old)=='451d30fb2700c565e1b5e41b36790c570a02ee4d8229a63c282ca4732814e4d5'
 b=D.parent/'RAGNAR-9225-J211-B-overlay.tar.gz';assert sha(b)=='13d271dede5998bb0082c3c954946cfb6e78bf52ea99cdb68734cb142ded8a56'
 for src in [old,b,out]:
  with tarfile.open(src)as f:f.extractall(td,filter='data')
 assert all(sha(p/k)==v for k,v in data.items())
 for tag in ('release','fullkey'):
  r=subprocess.run([sys.executable,str(p/D.relative_to(top)/(tag+'.py'))],cwd=p/D.parent.parent.relative_to(top),check=True,capture_output=True)
  assert r.stdout==(D/(tag+'.log')).read_bytes()
 print('Verified',len(names),'hashes plus geometry and key replay',out.stat().st_size,sha(out))
