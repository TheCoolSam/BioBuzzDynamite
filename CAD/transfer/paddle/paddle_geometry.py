"""Generate local paddle CAD without the full assembly fixture bank."""
import os
from pathlib import Path
import build123d as b
D = Path(__file__).resolve().parent
forward = os.getenv("PADDLE_FORWARD") == "1"
tag = "Paddle-forward-HOLD" if forward else "Paddle-centered-HOLD"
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
reopened = b.import_step(str(D / (tag + ".step")))
assert len(reopened.solids()) == len(comp.solids())
print(f"{tag}: {len(reopened.solids())} solids read back; not a release.")
