"""Offline consistency test for the checked-in result; not a full geometry replay."""
from pathlib import Path
import json,math
def main():
 p=Path(__file__).parent/'evidence'
 read=lambda n:json.loads((p/n).read_text())
 r=read('lower09_drive.json')['results']
 assert len(r)==3
 assert [a['lead']['plane'] for a in r]==[70.,72.,74.]
 for k in r:
  a=k['lead']
  assert a['pitch']==170.
  assert abs(80+2*math.hypot(a['x']+31.5,11)-170.)<1e-9
  assert k['static']['Drive/5M_Belt']['nearest_mm']>4.2
  assert len(k['motion'])==7
  assert min(b['cases']['Drive/5M_Belt']['nearest_mm'] for b in k['motion'])>3.3
  assert k['lead']['nearest_mm']>6
 b=read('lower09_support.json')['results']
 assert len(b)==3
 for k in b.values():
  assert k['groups'][0]['nearest_mm']<1e-5
  assert k['groups'][1]['nearest_mm']<1e-5
  assert all(abs(a['hole_volume']-a['ideal'])<1e-6 for a in k['yaw_hole_datum'])
 print('Three local power routes replayed; duplicate support layout rejected. RAGNAR HOLD.')
if __name__=='__main__':main()
