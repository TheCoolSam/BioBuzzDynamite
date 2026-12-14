"""Compare stock 192 mm lift shaft and axial room for positive retention. HOLD."""
from mount11 import *
def span_z(s):
 lo,hi=box(s)
 return [lo[1],hi[1]]
def run():
 p=prep()
 shafts={s:(b.import_step(str(STOCK_DIR/(s+'.step'))) if s.endswith('1920') else source(s))for s in ('2106-4008-1680','2106-4008-1920')}
 info={}
 keep={n:q for n,q in p.items()if n.startswith(('K/','Y/','P/','J/'))}
 W=Set(keep);L=parts()
 station=packed(move_chain(0.),'I08')
 gear=[rig.bound(s) for n,s in station.items() if n.startswith('Sprocket') and n.endswith('/37')]
 stock=source('2910-0920-4008');c=box(stock);print('STOCK',c.tolist(),flush=True)
 for sku,full in shafts.items():
  s=max(full.solids(),key=lambda x:x.volume);m=box(s).mean(axis=0)
  rows=[]
  for dy in [0.,-2.,2.,-4.,4.]:
   q={}
   put(q,'Axle/Stock',sku,s,T(LX,dy,LZ)@T(*(-m)),'axle','#afbed0',key='shaft'+sku)
   pk=packed(q,'I12')
   test=Set(pk).cross(W,.01)
   row=dict(shift_y=dy,axle=span_z(q['Axle/Stock']['s']),result=test)
   rows.append(row)
   print(sku,dy,row['axle'],test['nearest_mm'],test['nearest_pair'],test['flags'],flush=True)
  info[sku]=rows
 report(HERE/'evidence/retainer11.json',dict(shafts=info,collar_bounding_box=c,sprockets_y_spans=[g[:,1] for g in gear],bearing_y_spans=[span_z(v['s'])for n,v in L.items()if n.startswith('Support/Bearing')],scope='Fixed K/P/Y and I06 old bed except edited support; stock shaft only, no collar/clip or rotation. Spot pass does not verify axial retention. HOLD.'))
if __name__=='__main__':run()
