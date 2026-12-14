"""Confirm one attractive geometric motor placement against the actual ball corridor."""
from rig import *
from pathlib import Path
D=Path(__file__).parent
# On-disc vendor geometry converted privately to BREP, not shipped with this study.
o=bd.import_brep(str(D.parent/'ragnar_gridlift/5203-2402-0005.brep'))
datum=np.array([-37.170727694274,92.855379824566,-11.078429147238])
p=np.array([100.,64.,64.])
# Use the positive volume of one actual OEM solid, not a cylinder around a proxy.
pieces=[mv(g,T(*(p-datum)))for g in sorted(o.solids(),key=lambda g:-g.volume)[:6]]
rows=[]
C=100.;zc=91-(C-42.5)*10/192.5
ball=bd.Pos(C,0,zc)*bd.Sphere(45.974)
for i,s in enumerate(pieces):
 if sep(box(s),box(ball))>0.1:continue
 q=s.intersect(ball);vol=sum(v.volume for v in q.solids())if q is not None else 0.
 rows.append([i,float(vol)])
out=dict(real_motor_sku='5203-2402-0005',motor_face_XYZ=p,field_nectar_radius=45.974,ball_center=[C,0.,zc],
         scoped_OEM_compound_solid_overlap_mm3=rows,method='Exact rigid nominal sphere against up to six largest placed vendor solids; positive intersections disqualify this bay, no implication for other orientations.')
assert max(v for k,v in rows)>800.,out
report(D/'core_conflict.json',out);print(out,flush=True)
