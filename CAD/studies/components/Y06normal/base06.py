from deck06 import *
from verify06 import gap
def limit():
 y,m,t,d=model();g=world_solid(m)
 p=g['YawBase'];z=bounds(p,True)[1][2]
 print('valid',p.is_valid,len(p.solids()),bounds(p,True).round(5).tolist(),p.volume*.0027,flush=True)
 print('Holes and seats',d,flush=True)
 test=vc(0,0,124.-TH,103.,TH).cut(vc(0,0,120.,73.,6.))
 info={}
 for name in ('Dog','DogAnchor','RingInner','RingOuter','OuterButton1','YFrame','YAxon','YBar1','YBridge','YAttach16.0_-32.0','FixedRiser0','StopShim1','StopPost1','BaseBolt2'):
  a=g[name];b0=bounds(a,True).round(4).tolist()
  direct=round(common(test,a),5) if name in ('Dog','DogAnchor','RingOuter','OuterButton1') else None
  fixed=round(common(p,a),5) if gap(bounds(a),bounds(p))<.001 else 0.
  info[name]=[b0,direct,fixed]
  print(name,info[name],flush=True)
 allhits=[]
 for n,a in g.items():
  if n=='YawBase' or n in info:continue
  if gap(bounds(a),bounds(p))>1e-3:continue
  v=common(p,a);print(n,round(v,4),flush=True)
  if v>1.e-4:allhits.append((n,v))
 Path('plate06.json').write_text(json.dumps(dict(name='244 x 262 upright carrier',bounds=bounds(p,True).round(5).tolist(),plate_mm3=p.volume,chart='[tight bounds, volume with plain bearing carrier Z120.57…124 if applicable, common volume with proposed plate]',parts=info,residual=allhits), indent=1))
if __name__=='__main__':limit()
