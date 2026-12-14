from u31_cad import *
v=base()
d=scene(v,'Nectar',0.)
for n,Q in d.items():
 if n.startswith(('H/Spine','H/Tower','H/Foot_','H/FootPost','Y/Deck')):
  from xc_scan import bound
  print(n,bound(Q).round(2).tolist())
