"""J211-C Pollen-down reconstruction of original placement manifest using Build123d OEM and native custom profiles.
Earlier smooth belt and spacer envelopes remain declared. No earlier low conveyor or P20 cassette added.
"""
from cadbank import *
sys.path.insert(0,str(ROOT/'pfiles/P10'))
import layout as L
def profiles():
 # Recover J211-C outlines and access slot from mount_v3, bridge_stock, tail17/gen, access17/slotBcad.
 mx=247.;mz=136.+math.sqrt(82.5**2-36.**2);pins=((239.,96.5),(258.,96.5),(258.,80.5))
 a=math.asin(-46.88/82.5);xb=211.-45*math.cos(a)-24.975*math.sin(a);zb=136.-45*math.sin(a)+24.975*math.cos(a)
 cut=L.cut;box=L.smoothbox
 arm=box(41.25,0,1.25,122.5,4,41.5,18).fuse(box(-22,0,12.,68.,4,20.,6.))
 for x in (0.,82.5):arm=arm.cut(cut(x,0,7.05),cut(x,-15),cut(x,17.5))
 ret=box(0,0,1.25,18,1.50,40.5,4.).cut(cut(0,0,5.9),cut(0,-15),cut(0,17.5))
 o={}
 def add(k,p,sku=None,kind='print hypothesis',col='#37bebb'):o[k]=(p,sku or k,kind,col)
 for s,k in ((1,'L'),(-1,'R')):
  pts=[(193,94),(227,74),(264,74),(264,107)]
  if s==-1:pts +=[(272,166),(272,236),(221,236),(210,193)]
  else:pts +=[(260,172),(228,172),(204,193)]
  pts +=[(178,193),(178,170),(193,138)]
  pl=L.trapezoid(pts,4,4).cut(cut(xb,zb),cut(250.,160.975),cut(211,136.,7.05),*[cut(x,z)for x,z in pins])
  if s==-1:
   pl=pl.cut(cut(mx,mz,19.45),*[cut(mx+i,mz+j)for i in(-16,16)for j in(-16,16)])
   u=math.asin(36./82.5)
   pl=pl.cut(mv(box(0,0,0,40.,32.,18.,4.),T(211.+28.5*math.sin(u),0.,136.+28.5*math.cos(u))@Yrot(math.degrees(u))))
  add(k+'Foot',mv(pl,T(0,130*s-2,0)),kind='4 mm support')
  bridge=L.trapezoid([(178.,193.),(178.,172.),(200.,122.),(221.,122.),(260.,153.),(260.,170.),(198.,193.)],3.43,4.).cut(cut(xb,zb),cut(250.,160.975),cut(211,136.,7.05))
  add(k+'Bridge',mv(bridge,T(0,173.715*s-3.43/2,0)),kind='plate',col='#a3b6c9')
  ar=T(211.,0,136.)@Yrot(-math.degrees(a))
  add(k+'Arm',mv(arm,ar@T(0,195*s,0)),kind='4 mm swing arm',col='#eeaf4e')
  for j in (0,1):
   add(k+'Arm'+str(j)+'Retain',mv(ret,ar@T(j*82.5,198.8*s,0)),kind='keeper envelope',col='#a3b6c9')
   add(k+'Takeup'+str(j),L.ring(0 if j else 211,198*s,0 if j else 136,5.4,4.1,3 if s==1 else 4.25,(0,s,0)),kind='spacing envelope')
  add(k+'Inboard',L.ring(211,192*s,136,5.4,4.1,1,(0,s,0)),kind='spacing envelope')
  add(k+'Gap',L.ring(0,116*s,0,5.4,4.1,26,(0,s,0)),kind='spacing envelope')
  add(k+'BShim',L.ring(211,176.43*s,136,5.4,4.1,6.07,(0,s,0)),kind='spacing envelope')
  for j,(x,z)in enumerate(pins):
   add(k+'M4Nut'+str(j),mv(stock('2812-0004-0007'),T(x,128*s,z)@X(90*(s+1))),'2812-0004-0007','stock','#84989f')
 add('run',mv(L.belt(((211.,136.),(mx,mz))),T(0,-150.5,0)),'3412-0009-0245','belt envelope')
 for label,sku in [('1502','1502-0006-0240'),('2800','2800-0004-0035'),('post','1516-4008-0400')]:
  add(label,stock(sku),sku,'stock','#adb8c8')
 for i,x in enumerate(sorted(stock('2106-4008-1040').solids(),key=lambda x:-x.volume)):
  add('S1040_'+str(i),x,'2106-4008-1040'+('#clip' if i else '#shaft'),'stock','#afb7ba')
 return o
def main():
 C=loadjson(ROOT/'j211.json');o=profiles();catalog=Catalog('P')
 p12,_=catalog.lib('P'); pp={q['id']:k for k,q in p12.items()}
 m=L.Intake('Pollen',fast=False)
 print('reconstructed P10',len(m.ps),flush=True)
 # F2 orientation is already the corrected P12B matrix in C; no double phase change.
 for n,d in C['Pollen'].items():
  tag,ident=d['ref'];old=None
  if tag=='p12':
   p=m.ps[pp[ident]];old=('P',ident);s=p.part;sku=p.sku;kind=p.kind;col=p12[pp[ident]]['hex']
  elif tag=='k03':
   s=stock('2802-0004-0012');sku='2802-0004-0012';kind='stock';col='#afbecf'
  else:s,sku,kind,col=o[ident]
  mt={t:mat(C[t][n]['T'])for t in ['Pollen','Nectar','Service','Stop']}
  unit='fixed'
  if not np.allclose(mt['Pollen'],mt['Nectar']):
   unit='bank' if np.allclose(mt['Pollen'][:3,:3],mt['Nectar'][:3,:3]) else 'swing'
  catalog.add(n,s,d['T'],sku,kind,unit,col,idkey=(tag,ident),prior=old,options=mt)
 catalog.finish()
 b=stagebounds(catalog.spec);errors=sorted([(float(np.max(abs(b[n]-np.array(q['B'])))),n)for n,q in C['Pollen'].items()],reverse=True)
 print('front delta mm',errors[:10])
 report(BANK/'P_to_history.json',errors)
 assert len(b)==110 and errors[0][0]<.24
if __name__=='__main__':main()
