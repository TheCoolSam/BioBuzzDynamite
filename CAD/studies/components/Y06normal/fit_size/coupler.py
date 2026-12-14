import zipfile, tempfile,build123d as b, pathlib, hashlib
z=zipfile.ZipFile('/tmp/j211_coupler.zip');q=z.namelist()[0];print('goBILDA 4007-4008-4008',q,hashlib.sha256(z.read(q)).hexdigest(),flush=True)
with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d)/'coupler.step';p.write_bytes(z.read(q));m=b.import_step(p)
 print('whole',m.bounding_box(optimal=True),flush=True)
 for i,s in enumerate(m.solids()):print(i,round(s.volume,4),s.bounding_box(optimal=True))
