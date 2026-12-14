from rig import *
from updateframe import updated
from pathlib import Path
import build123d as b
D=Path(__file__).parent
import os
forward=os.getenv("PADDLE_FORWARD")=="1"
tag="Paddle-forward-HOLD" if forward else "Paddle-centered-HOLD"
AX=-39.5 if forward else -51.5; CENTERS=(37.,177.); SLOTS=(-18.,18.); T=12.73239545
def box(x,y,z,l,w,h):return b.Pos(x,y,z)*b.Box(l,w,h)
def axle(x,z,l,r):return b.Pos(x,0,z)*b.Rot(90,0,0)*b.Cylinder(r,l)
def paddle(z):
    # Replace this proof shape with bolted belt cleats after testing attachment.
    return box(-2,0,z,54,42,4) if forward else box(-8,0,z,66,42,4)
m={}
def add(k,g):
    g.label=k;m[k]=g
for j,z in enumerate(CENTERS):
    add(f'shaft_{j}_8mm_envelope',axle(AX,z,65,4.65))
    for i,y in enumerate(SLOTS):
        add(f'pulley_{j}_{i}_16T_envelope',b.Pos(0,y,0)*axle(AX,z,12,14.9))
    for s in (-1,1):
        add(f'bearing_{j}_{s}_envelope',b.Pos(0,s*29,0)*axle(AX,z,5,7.5))
for s in SLOTS:
    add(f'belt_{s}_pitch_envelope',box(AX,s,107,2*T+2.6,9,140)-box(AX,s,107,2*T-2.6,12,142))
for z in (67,157):add(f'paddle_{z}',paddle(z))
# Low-profile structural back spine. Front opens for service; no release pin/landings yet.
add('spine',box(AX-.5,0,109,4,28,151))
add('low_motor_reserve',b.Pos(0,70,0)*axle(AX,37,74,18.8))
# Lower and upper guide rails terminate away from ring in this witness; no false closed confinement.
for s in (-1,1):
    add(f'guide_{s}',box(18,s*42,110,12,4,146))
    add(f'end_wall_{s}',box(-27,s*42,110,30,4,146))
comp=b.Compound(children=list(m.values()))
assert all(a.is_valid for a in m.values())
b.export_step(comp,str(D/(tag+'.step')))
b.export_brep(comp,str(D/(tag+'.brep')))
def geom(piece):
    xyz,fs,_=mesh(piece,.15,.33)
    h=fcl.BVHModel(); h.beginModel(len(fs),len(xyz)); h.addSubModel(xyz.astype(float),fs); h.endModel()
    return fcl.CollisionObject(h), bb(xyz)
gs={k:geom(g) for k,g in m.items()}
V=updated(base()); result={}
for mode,r in [('Pollen',35.56),('Nectar-nominal',45.72),('Nectar-field-STEP',45.974)]:
  collection=[]
  for py in (-20,0,20):
    for yaw in (-145,-90,-45,0,45,90,145):
      scene0=scene(V,'Pollen' if mode=='Pollen' else 'Nectar',pitch=py,yaw=yaw)
      count=0; clashes=[]; nearest=(None,None,None)
      wheel_checks=[]
      for key,shape in scene0.items():
        B=bound(shape)
        near=[(k,m0,C)for k,(m0,C) in gs.items() if sep(B,C)<3]
        if not near and not key.startswith('H/Rhino'):continue
        o=obj(shape)
        for k,m0,C in near:
          count+=1;d=gap(m0,o)
          if d<0:clashes.append([k,key])
          if nearest[0] is None or d<nearest[0]:nearest=(d,k,key)
        if key.startswith('H/Rhino'):
          # Positive values are actual wheel proximity, not grip or pinching.
          zlist=np.arange(155,253,.5)
          for z in zlist:
            q=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([0.,0.,z])))
            wheel_checks.append([gap(q,o),float(z),key])
      collection.append(dict(pitch=py,yaw=yaw,narrowphase_pairs=count,overlaps=clashes,nearest=nearest,nearest_rhino=min(wheel_checks,default=None)))
  result[mode]=collection
summary={k:{'distinct_clashes':sorted({tuple(p)for c in rows for p in c['overlaps']}),'closest_rhino':min((c['nearest_rhino'] for c in rows if c['nearest_rhino']),default=None),'checks':sum(c['narrowphase_pairs'] for c in rows)}for k,rows in result.items()}
print(summary,flush=True)
(D/('audit_forward.json' if forward else 'audit.json')).write_text(json.dumps(dict(summary=summary,states=result,transfer_vertical_only=True,unmodeled=['drive attachment','belt tooth/clamp geometry','lower intake to lift','fasteners','ball restraint during turnover','powered Rhino handoff','wiring']),indent=2))
