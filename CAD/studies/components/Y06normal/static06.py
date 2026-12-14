"""Write the actual K03 full fixed Z bound and handoff axes, in a separate process to limit peak memory."""
from joint06 import *
c=routes(k3.Chassis(battery=True))
assert len(c.parts)==297
actual=json.loads(Path('inner06.json').read_text())
assert actual['plate']==[list(r)for r in c.outlines['Inner']]
assert actual['drills']==[list(r)for r in c.drills['Inner']]
z={n:round(float(bounds(p.solid)[1,2]),6)for n,p in c.parts.items()}
print('highest raw K03 AABBs',sorted(z.items(),key=lambda i:-i[1])[:4],flush=True)
assert max(z.values())<147.
Path('static06.json').write_text(json.dumps(z,indent=1))
