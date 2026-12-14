"""Two phased 05B loops, stock link indexing and CAD witness. No release."""
from pathlib import Path
import math,json,numpy as np
import build123d as b
from cadbank import box
U=Path(__file__).parent
P=8.;N=10;ZLOW=37.;X=-39.5;RY=(-18.,18.)
R=P/(2*math.sin(math.pi/N))
def closed_pin_loop(links):
    C=(links-N)*P/2
    straight=round(C/P)
    assert abs(straight*P-C)<1e-8
    upper=ZLOW+C
    pos=[]
    # Forward rising, upper arc to return, downward, base arc to forward.
    pos += [(X+R,ZLOW+i*P)for i in range(straight)]
    pos += [(X+R*math.cos(t),upper+R*math.sin(t))for t in np.arange(0.,math.pi,2*math.pi/N)]
    pos += [(X-R,upper-i*P)for i in range(straight)]
    pos += [(X+R*math.cos(t),ZLOW+R*math.sin(t))for t in np.arange(math.pi,2*math.pi,2*math.pi/N)]
    assert len(pos)==links
    ds=[math.dist(a,c)for a,c in zip(pos,pos[1:]+pos[:1])];assert max(abs(d-P)for d in ds)<1e-9
    return upper,pos
def datum(A,C,Y):
    # Link pins are ±4 along local X, plus Z is away from loop.
    d=np.array([A[0]-C[0],0.,A[1]-C[1]])/P
    return b.Plane(origin=((A[0]+C[0])/2,Y,(A[1]+C[1])/2),x_dir=tuple(d),z_dir=tuple(np.cross(d,[0.,1.,0.]))).location
def note(links,indices):
    up,Q=closed_pin_loop(links)
    gaps=[(b-a)%links for a,b in zip(indices,indices[1:]+indices[:1])]
    assert all(i%2==0 for i in indices)
    return dict(links=links,distance_mm=up-ZLOW,upper_shaft_z=up,grid_links=indices,paddle_spacing_mm=[d*P for d in gaps],rpm312_no_load_ball_rate=[round(312/60*N*P/(d*P),3)for d in gaps],rpm435_no_load_ball_rate=[round(435/60*N*P/(d*P),3)for d in gaps],step_positions=Q)
options=[note(44,[0,22]),note(46,[0,22]),note(48,[0,12,24,36])]
(U/'loop_layout.json').write_text(json.dumps(dict(variants=options,scope='kinematic chain only, ideal link pitch circles. Rate is empty-loop kinematic upper bound only. Not loaded traction or repeatability; need attachment support, blade release handoff before chain turns, clear lower chain return and sprocket supports.'),indent=2))
GRID=b.import_brep(str(U/'3308-0008-0003.brep'))
src=Path(U/'grid_paddle.py').read_text()
part=src[src.index('def bx('):src.index("parts=[solid]")]
env={'b':b};exec(part,env)
blade=env['solid']
# One exact crosspiece and Grid-Links at three actual pin-to-pin sectors;
# regular links are intentionally omitted from these rotation witnesses.
o=options[0];Q=o['step_positions']
for j in (10,17,20):
    p=Q[j];q=Q[(j+1)%len(Q)];t=datum(p,q,0.)
    pieces=[t*blade]+[datum(p,q,y)*GRID for y in RY]
    comp=b.Compound(children=pieces)
    dst=U/f'Loop44-link{j}-HOLD.step';b.export_step(comp,str(dst))
    rb=b.import_step(str(dst)); assert len(rb.solids())==len(comp.solids())
print([(o['links'],o['upper_shaft_z'],o['paddle_spacing_mm'])for o in options],flush=True)
