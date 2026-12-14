import build123d as b
from pathlib import Path
import json
D=Path(__file__).parent;out={}
for stem in ('Paddle-centered-HOLD','Paddle-forward-HOLD','Conditional-yaw-receiver-HOLD'):
    B=b.import_brep(str(D/(stem+'.brep')));S=b.import_step(str(D/(stem+'.step')))
    def values(g):
        x=g.bounding_box()
        return len(g.solids()),g.volume,tuple(x.min)+tuple(x.max)
    n,v,bb=values(B);p,w,cc=values(S)
    assert n==p and abs(v-w)<1e-3 and max(abs(a-c)for a,c in zip(bb,cc))<1e-5
    out[stem]={'bodies':n,'delta_volume_mm3':abs(v-w),'max_bbox_delta_mm':max(abs(a-c)for a,c in zip(bb,cc))}
(D/'export_check.json').write_text(json.dumps(out,indent=2));print(out)
