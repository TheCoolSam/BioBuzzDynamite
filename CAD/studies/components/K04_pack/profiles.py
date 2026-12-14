"""Export actual K04A stock thickness plate faces, NOT CAM. Read DXFs back and validate drill arrays and edges."""
from variant import *
import ezdxf,build123d as b,math
from ezdxf import bbox
from collections import Counter
from itertools import combinations
def rounded(v):return [round(float(q),6)for q in v]
def drillrec(face):
 holes=face.inner_wires()
 assert all(len(w.edges())==1 and w.edges()[0].geom_type==b.GeomType.CIRCLE for w in holes)
 circles=[w.edges()[0] for w in holes]
 data=sorted(rounded([e.arc_center.X,e.arc_center.Z,e.radius*2])for e in circles)
 return data
def flatface(sh):
 fs=sorted([f for f in sh.faces() if f.geom_type==b.GeomType.PLANE and abs(f.normal_at().Y)>.999999],key=lambda x:x.center().Y)
 assert len(fs)==2
 a,d=fs
 assert abs(d.center().Y-a.center().Y-3.43)<1e-5
 assert abs(a.area-d.area)<1e-6 and abs(a.area*3.43-sh.volume)<1e-4
 assert drillrec(a)==drillrec(d)
 return a
def check(kname,sh,drills=None):
 lo,hi=k.bo(sh,True)
 ax=flatface(sh)
 detected=drillrec(ax)
 if drills:
  assert detected==sorted(rounded(d)for d in drills)
 arr=sorted(rounded([x-lo[0],z-lo[2],d]) for x,z,d in detected)
 ext=hi-lo
 world=rounded([lo[0],lo[2]])
 # Put a real planar X/Z face into XY, with orthogonal bounding-box datum at (0,0)
 p=b.Rot(X=-90)*b.Pos(-lo[0],-lo[1],-lo[2])*ax
 outer=p.outer_wire()
 f=Path('K04A_CHECK_ONLY_'+kname+'.dxf')
 out=b.ExportDXF(unit=b.Unit.MM)
 out.add_shape(p);out.write(f)
 doc=ezdxf.readfile(f)
 assert doc.units==4 and not doc.audit().has_errors
 space=doc.modelspace();counts=Counter(x.dxftype() for x in space)
 assert set(counts)<=set(['LINE','ARC','CIRCLE'])
 verified=[];pair=Counter();perimeter=0.;rad=[]
 for item in space:
  if item.dxftype()=='CIRCLE':
   center=item.dxf.center
   assert abs(center.z)<1e-6
   verified.append(rounded([center.x,center.y,item.dxf.radius*2]))
  else:
   if item.dxftype()=='LINE':
    ends=[item.dxf.start,item.dxf.end]
    perimeter+=ends[0].distance(ends[1])
   else:
    d=item.dxf
    ends=[item.start_point,item.end_point]
    a=(d.end_angle-d.start_angle)%360
    perimeter+=a*math.pi/180*d.radius
    rad.append(round(float(d.radius),6))
   for v in ends:pair[tuple(rounded(v.xyz))]+=1
 assert all(x==2 for x in pair.values()) and abs(perimeter-outer.length)<.0001,(pair,perimeter,outer.length)
 assert sorted(verified)==arr
 limits=bbox.extents(space)
 assert max(abs(v) for v in limits.extmin)<1e-5
 assert np.max(abs(np.array(limits.extmax.xyz)[:2]-ext[[0,2]]))<1e-5
 edge=min((outer.distance_to(b.Vertex(x,z,0))-d/2,[x,z,d]) for x,z,d in arr)
 ligament=min((math.hypot(a[0]-d[0],a[1]-d[1])-.5*(a[2]+d[2]),a,d) for a,d in combinations(arr,2))
 center=sorted([a for a in arr if a[2]==14])
 mm=rounded(ext[[0,2]])
 side=304.8-mm[1];end=914.4-mm[0]
 print(kname,mm,'circles:',counts['CIRCLE'],'minimum edge',edge,'minimum hole web',ligament,flush=True)
 return dict(file=f.name,outline_size_mm=mm,stock_thickness=3.43,world_xz_origin=world,centered_work_area_reserve_each_side=[end/2,side/2],area=round(ax.area,6),perimeter=round(perimeter,6),corners_R=rad,entity_counts=dict(counts),holes=arr,diameters=dict(Counter(a[2]for a in arr)),nominal_14mm_seats=center,narrowest_hole_to_edge=edge,narrowest_hole_to_hole=ligament)
def run():
 m=new_body();rows={}
 for word in ('Inner','Guard'):
  a=m[word+'_L'];d=m[word+'_R']
  assert drillrec(flatface(a))==drillrec(flatface(d))
  rows[word]=check(word,a,m.drills[word])
 d=m['FL_bridge']
 u=check('Bridge',d)
 for x in ('FL','FR','RL','RR'):
  v=m[x+'_bridge']
  points=drillrec(flatface(v)); lo=k.bo(v,True)[0]
  matching=sorted(rounded([x-lo[0],z-lo[2],d])for x,z,d in points)
  assert matching==u['holes']
 rows['Bridge']=u
 # Combined blank accounting: 12x36 inches, 12.7 mm perimeter allow, 9.525 mm part spacing, contour-to-contour. Not a workholding claim.
 sx=2*412+9.525;sy=106.5+108+9.525
 print('2x2 layout',sx,sy, 'centered blank margin', (914.4-sx)/2,(304.8-sy)/2,flush=True)
 report=dict(scope='geometry only; no final fits, tool selection, cam paths, kerf or machine inspection',plates=rows,two_by_two_illustration=[sx,sy,(914.4-sx)/2,(304.8-sy)/2])
 Path('profiles.json').write_text(json.dumps(report,indent=1))
if __name__=='__main__':run()
