from pathlib import Path
import io,os,sys,subprocess,tarfile,tempfile,json,hashlib,importlib.metadata
d=Path(__file__).resolve().parent;root=d.parents[1];cache=Path(os.environ['RAGNAR_CACHE'])
sha=lambda v:hashlib.sha256(v).hexdigest()
own='README12.md guide12.py sample.py inspect12.py staged12.py mechanical12.py publish12.py mouth12.py pull12.py render12.py coupon12.py bundle12.py replay12.py details.json stage12.json mov.json bound.json pins.json exterior.json rodservice.json mass12.json throat.json mouth.json level12.png coupon12.png early/guide12.py early/pins.json early/rodservice.json'.split()
f=[d/k for k in own]+[d.parent/k for k in 'H10/poses.py mass_cad.py load_estimate.py load_inputs.json mass_ingredients.json'.split()]
data={x.relative_to(root).as_posix():x.read_bytes()for x in f}
folder=d.relative_to(root).as_posix()
data[folder+'/2800-0004-0018.json']=(cache/'2800-0004-0018.json').read_bytes()
for q in ('rgn_y06','rgn_k03','rgn_p12'):data[folder+'/references/'+q+'/parts.json']=(Path('/tmp')/q/'parts.json').read_bytes()
needed='ragnar_hood_dec12/Ragnar-H01-P01-geometry-20261212.tar.gz ragnar_hood_dec12/H08/Ragnar-H08B-delta-20261213.tar.gz ragnar_hood_dec12/H09/Ragnar-H09-bridge-20261213.tar.gz ragnar_hood_dec12/H09/fit09.py ragnar_hood_dec12/H09/check09.py ragnar_hood_dec12/H09/export09.py ragnar_hood_dec12/hood.py ragnar_shooter_dec12/C23/raster.py ragnar_shooter_dec12/C23/geometry.py ragnar_shooter_dec12/C23/params.json ragnar_motor_dec12/M02/motor02.py'.split()
pins={q:sha((root/q).read_bytes())for q in needed}
for n in (10,18):
 for ext in ('.brep','.step'):
  k=f'2800-0004-{n:04}'+ext;pins['RAGNAR_CACHE/'+k]=sha((cache/k).read_bytes())
versions={'python':sys.version}
for k in ('build123d','cadquery-ocp','numpy','python-fcl','Pillow'):
 try:versions[k]=importlib.metadata.version(k)
 except ImportError: pass
data['REFERENCE-H12.json']=json.dumps({'external':pins,'versions':versions},indent=2).encode()
data['CHECKSUMS-H12.sha256']=''.join(sha(v)+'  '+k+'\n'for k,v in sorted(data.items())).encode()
dest=d/'Ragnar-H12-level-guides-20261213.tar.gz'
with tarfile.open(dest,'w:gz')as out:
 for k,v in sorted(data.items()):
  q=tarfile.TarInfo(k);q.size=len(v);q.mode=0o600;out.addfile(q,io.BytesIO(v))
with tempfile.TemporaryDirectory()as tmp:
 with tarfile.open(dest,'r:gz')as arch:arch.extractall(path=tmp,filter='data')
 assert all((Path(tmp)/k).read_bytes()==v for k,v in data.items())
 subprocess.run([sys.executable,'-B','replay12.py'],cwd=Path(tmp)/folder,check=True)
print(dest.name,sha(dest.read_bytes()),dest.stat().st_size,len(data),'restored')
