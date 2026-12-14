from pathlib import Path
import numpy as np,json
p=Path('/tmp/rgn_p12');item=json.loads((p/'parts.json').read_text())['PivotAxle'];raw=np.load(p/'display.npz');v=raw['v'+item['id']];f=raw['f'+item['id']]
# Preserve the actual two tessellated solid groups in the frozen OEM mesh.
mask=np.all((v[f][:,:,1]>=-212.701)&(v[f][:,:,1]<=-211.999),axis=1)
top=np.argmax(~mask);assert top in range(500,540),top
out={}
for label,faces in [('Shaft',f[top:]),('Clip',f[:top])]:
 k,inv=np.unique(faces.ravel(),return_inverse=True);vv=v[k];print(label,vv.min(0),vv.max(0));out['v'+label]=vv;out['f'+label]=inv.reshape(-1,3).astype(np.int32)
assert np.ptp(out['vShaft'][:,0])<7.001 and np.ptp(out['vClip'][:,1])<.701
np.savez_compressed(Path(__file__).parent/'shaftparts.npz',**out)
