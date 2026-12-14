from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'H09'))
from fit09 import *
def summary(m):
 for k,q in m.ps.items():
  if k.startswith(('Pitch','Horn_','Cam_','CamBolt_','Follower_','Axon_')):continue
  print(k,q.unit,bounds(q.show(),True).round(3).tolist(),flush=True)
if __name__=='__main__':summary(adjust(study()))
