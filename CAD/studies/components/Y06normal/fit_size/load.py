"""Simple scaled load comparison; no direct fatigue or strength claim."""
from math import *
from pathlib import Path
import json
lo=asin(-46.88/82.5)
v=cos(lo)*82.5;x=-5.;z=x*tan(lo)-(19.5+2.975)/cos(lo);arm=x*cos(lo)+z*sin(lo)
p=20.;l=173.93-129.5;L=208.25-173.93;M=195.5-173.93
I=pi*7**4/64; E=200000.
d={}
for a in [M,L]:
 d[f'bending_{a:.2f}']=dict(steel_proxy=7.,reaction_N=p*(l+a)/l,delta_mm=p*a*a*(a+l)/(3*E*I),bending_MPa=32*p*a/(pi*7**3))
# Equal load applied vertically at B, only one arm loaded. Stops = perpendicular to flat.
for j,level in [('Pollen',arm),('Upper',39),('ReverseTab',45)]:
 f=p*(v if j!='Upper'else 82.5)/level;moment=f*(195.0-175.43)
 d[j]=dict(lever=level,contact_N=f,bridge_moment_Nmm=moment,bare4mm_bending_MPa=32*moment/(pi*4**3))
# Simple out-of-plane strip at two post line, overstates stiffness when bearing hole breaks strip, not a prediction.
span=hypot(44,160.975-(z+136))
d['plate_compare']=dict(span=span,outofplane20N_mm=p*span**3/(48*68300*(25*3.43**3/12)))
d['length']=dict(start=146+211+82.5*cos(lo)+24,reserve=457.2-(146+211+82.5*cos(lo)+24),horizontal=146+211+82.5+24,stub_width=219.5+214.86)
d['service']=dict(min_motor_extraction=157.-155.5,min_bridge_extraction=171.43-169.,min_stub_extraction=170.5-169.,remaining_shoulder=171.43-170.5)
s=json.dumps(d,indent=1);print(s);Path(__file__).with_name('load.json').write_text(s)
