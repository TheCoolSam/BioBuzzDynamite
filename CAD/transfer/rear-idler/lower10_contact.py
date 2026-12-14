"""Exact native overlap check for I10 flagged intended bed seats."""
from lower10_bridge import *
def run():
 q=parts();old=assembly06();results={}
 for sign,side in ((1,'L'),(-1,'R')):
  a=q['Shared/Bridge'+str(sign)]['s'];prev=old['J/Block_'+side]['s']
  results[side]={}
  for k in ['Backstop','Bearing_'+side,'ReleaseM4_'+side+'1','Leg_'+side+'0','Leg_'+side+'1']:
   b=old['J/'+k]['s']
   results[side][k]=dict(new_common_mm3=common(a,b),old_common_mm3=common(prev,b))
  print(side,results[side],flush=True)
 report(HERE/'evidence/lower10_contact.json',results)
if __name__=='__main__':run()
