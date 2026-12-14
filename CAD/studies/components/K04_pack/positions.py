"""Look for a higher rail position with no new cuts and fewer small margin failures. No redesign of front mechanism."""
from pull import *
def run():
 overlay.combine(e)
 out={}
 for side,s in [('L',1),('R',-1)]:
  ref='K_Rail'+side+'0_I1'
  anchor=e.bounds(ref).mean(0);check={}
  assert e.unit(ref)['sku']=='2802-0004-0012'
  for ix,x in [(0,-27.),(2,150.)]:
   opts={}
   for dx in [-8.,8.]:
    for dz in [0.,2.,2.5,3.,4.]:
     p=np.array([x+dx,anchor[1],34.+dz]);delta=p-anchor
     src=rotated(ref,T(*delta))
     lo,hi=e.bounds(ref)+delta
     tests=[]
     for n in e.keys('KYPH'):
      if n.startswith(('K_Inner','K_Guard','K_Rail'+side+str(ix))):continue
      a,b=e.bounds(n)
      if min(np.minimum(b,hi)-np.maximum(a,lo))< -6.:continue
      tests.append((e.dist(src,e.item(n)),n))
     opts[str((x+dx,34+dz))]=sorted(tests)[:3]
   check[ix]=opts
   print('side',side,ix,[(c,v[0]) for c,v in opts.items() if v],flush=True)
  out[side]=check
 Path('positions.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':run()
