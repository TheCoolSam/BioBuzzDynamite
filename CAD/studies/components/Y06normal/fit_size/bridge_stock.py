from pathlib import Path
exec((Path(__file__).parent/'stock.py').read_text().split('U=b.import_step')[0])
for stock in ['1502-0006-0240','2800-0004-0035']:
 p=Path('/tmp/j211_'+stock+'.zip')
 z=zipfile.ZipFile(p);nm=z.namelist()[0];data=z.read(nm);print('OEM',nm,hashlib.sha256(data).hexdigest(),flush=True)
 with tempfile.TemporaryDirectory() as d:
  m=Path(d)/'oem.step';m.write_bytes(data)
  shaft=b.import_step(str(m))
  emit(stock[:4],shaft)
post=b.import_step(str(base.parents[2]/'ragnar_inboard_drive/assets/1516-4008-0400.step'))
emit('post',post)
X0=211.;Z0=136.;x=247.;z=136.+sqrt(82.5**2-(x-211.)**2)
theta=math.asin((89.12-136.)/82.5)
low=136.-5.*math.tan(theta)-(19.5+2.975)/math.cos(theta)
high=136.+22+2.975
print('posts',low,high,flush=True)
pins=((239.,96.5),(258.,96.5),(258.,80.5))
for s,k in ((1,'L'),(-1,'R')):
 pts=[(193,94),(227,74),(264,74),(264,107)]
 if s==-1:pts +=[(272,166),(272,236),(221,236),(212,173),(193,151)]
 else:pts +=[(260,172),(192,172)]
 pl=trapezoid(pts,4,4).cut(cut(206.,low),cut(250.,high),cut(X0,Z0,7.05),*[cut(a,t)for a,t in pins])
 if s==-1:pl=pl.cut(cut(x,z,19.45),*[cut(x+i,z+j,2.2)for i in (-16,16)for j in (-16,16)])
 emit(k+'Foot',mv(pl,T(0,130*s-2,0)))
 bridge=trapezoid([(196.,104.),(214.,104.),(260.,153.),(260.,170.),(241.,170.),(195.,147.)],3.43,4.).cut(cut(206.,low),cut(250.,high),cut(X0,Z0,7.05))
 emit(k+'Bridge',mv(bridge,T(0,173.715*s-3.43/2,0)))
 emit(k+'BShim',ring(211,176.43*s,136,5.4,4.1,6.07,(0,s,0)))
np.savez_compressed(base/'bridge_stock.npz',**items)
