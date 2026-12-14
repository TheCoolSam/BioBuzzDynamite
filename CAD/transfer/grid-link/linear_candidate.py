"""P4 linear reciprocating paddle. Check never entering top turn; no fabrication release."""
from pathlib import Path
import math,json,numpy as np,build123d as b
from cadbank import box
D=Path(__file__).parent
src=(D/'grid_paddle.py').read_text()
ns={'b':b};exec(src[src.index('def bx('):src.index('parts=[solid]')],ns)
paddle=ns['solid'];Grid=b.import_brep(str(D/'3308-0008-0003.brep'))
A=8/(2*math.tan(math.pi/10.))
# Nominal 46-link stroke. Keep paddle ON the front straight span.
# A physical stop above the upper target avoids accidental top wrap; lateral stop member only, no cut file.
# Lower and upper sprockets are at 37/181; last flat attachment center 177.
z_samples=[41.,109.,176.]
paths={}
for z in z_samples:
 t=b.Pos(-39.5+A,0,z)*b.Rot(0,90,0)
 pieces=[t*paddle,*[b.Pos(0,y,0)*(t*Grid)for y in (-18.,18.)]]
 # Stationary end-stop witness, one padded contact outside the ball channel.
 # Chosen space must be validated and landed on stock rail before use.
 stops=[b.Pos(-39.5+A+7.2,y,182.55)*b.Box(8.,5.,3.)for y in (-26.,26.)]
 M=b.Compound(children=pieces+stops)
 f=D/f'P4-Linear-Z{int(z)}-HOLD.step';b.export_step(M,str(f))
 rb=b.import_step(str(f)); assert len(rb.solids())==len(M.solids())
 paths[str(z)]=dict(bodies=len(rb.solids()),bounds=box(rb).tolist(),ball_center_at_this_pose={'Pollen':z+6.5+35.56,'Nectar':z+6.5+45.974})
out=dict(start_sprocket_Z=37.,upper_sprocket_Z=181.,upper_paddle_limit=176.,last_front_straight_link_center=177.,nominal_travel_mm=135.,pollen_top_center_Z=218.06,nectar_top_center_Z=228.474,slides_per_sec_empty_assumptions={'312RPM':(80*312/60)/270.,'435RPM':(80*435/60)/270.},poses=paths,scope='Flat reciprocating pre-turn witness. The stops are envelopes, not validated load-bearing members. Need separate driver or independent one-way decoupling from intake bed, reversing drivetrain/slack test, complete rail clamp and capture. Verify the ball proceeds to the Rhino at both sizes and all yaw before moving the paddle down.')
(D/'linear_candidate.json').write_text(json.dumps(out,indent=2))
print(out,flush=True)
