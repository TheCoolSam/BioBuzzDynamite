"""D36 5M staggered idlers: pitch geometry only, independent inner support draft."""
from gear_flat34 import *
from pathlib import Path
from scipy.optimize import brentq
U=Path(__file__).parent
Rd=16*5/(2*math.pi)
def wrap(h,Ri):
 R=Rd+Ri; L=math.hypot(17,h)
 if L<=R:return None
 w=2*(math.asin(R/L)-math.atan2(h,17))
 return w,204+12*math.sqrt(L*L-R*R)+(6*w+2*math.pi)*Rd+6*w*Ri
out=[]
# Idler effective pitch radius includes belt neutral-axis offset above smooth idler.
for Ri in (5.5,6,6.5,7,7.5,8.,8.5,9.,9.5,10.):
 lo=math.sqrt(max(0,(Rd+Ri)**2-17**2))+.15
 hi=16.
 L0=wrap(lo,Ri)[1];L1=wrap(hi,Ri)[1]
 for L in np.arange(math.ceil(min(L0,L1)/5)*5,max(L0,L1),5):
  h=brentq(lambda x:wrap(x,Ri)[1]-L,lo,hi);w,_=wrap(h,Ri);teeth=16*w/(2*math.pi)
  gap=math.hypot(h,17)-(Rd+Ri)
  if (teeth<3.6 or teeth>5.4 or gap<.75):continue
  out.append(dict(idler_effective_pitch_R=Ri,length_mm=L,idler_outside_offset_mm=h,interior_wrap_deg=math.degrees(w),nominal_teeth=teeth,pitch_radial_gap_mm=gap))
print(*sorted(out,key=lambda v:(-v['nominal_teeth'],v['length_mm']))[:12],sep='\n')
(U/'belt_d36.json').write_text(json.dumps(out,indent=2))
