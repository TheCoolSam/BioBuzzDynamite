"""I02 • full P4 straight stroke, nominal idler rotation and service corridors. CAD only."""
from scene_i import *
from math import sqrt,hypot
TRAVEL=135.
def add(d,n,s,unit='proof',col='#60c7e5'):
 d[n]=dict(master=s,s=s,key=n.replace('/','_'),T=mat(),sku='constructed bound',unit=unit,col=col)
def boundsbox(a,d):
 return bx(*((np.array(a)+d)/2),*(np.array(d)-a))
def sweeps(m):
 q={}
 low,hi=box(m['J/Fork']['s']);dx=-39.5+8/(2*tan(pi/10))
 root=boundsbox(low,[dx+9.4,hi[1],hi[2]+TRAVEL])
 blade=boundsbox([low[0],low[1],42.5],hi+[0,0,TRAVEL])
 for u in (-1,1):
  # The full 13 mm slot only begins after the 2 mm round. Fill the rounded ends as a conservative bound.
  blade=blade.cut(boundsbox([XR-G.R-2.25+2.,u*15-6.5,30],[40,u*15+6.5,200]))
 add(q,'Sweep/Root',root);add(q,'Sweep/Blade',blade)
 for k,g in m.items():
  if g['unit']=='fork' and k!='J/Fork':
   a,c=box(g['s']);add(q,'Sweep/'+k,boundsbox(a,c+[0,0,TRAVEL]))
 return q
def rotating():
 q={}
 add(q,'Spin/REX',cyl((XR,-84.,ZR),(0,1,0),4.,168.))
 for h in (-1,1):
  # 16T flange OD 27.95814. Round outward to 28.0. Width 12.
  add(q,'Spin/Pulley'+str(h),cyl((XR,h*15-6,ZR),(0,1,0),14.,12.))
  add(q,'Spin/Clamp'+str(h),cyl((XR,h*66.-7,ZR),(0,1,0),15.,14.))
 return q
def corridors():
 tools={};extract={}
 for x in (XR-DX,XR+DX):
  for y in (-AY,AY):
   suf=f'{x:.3f}_{y:+.1f}'
   add(tools,'Driver/'+suf,cyl((x,y,BOTTOM-124),(0,0,1),4.,120.))
   add(extract,'ScrewExit/'+suf,cyl((x,y,BOTTOM-124),(0,0,1),3.55,124.))
 return tools,extract
def measure(m):
 j=packed(m);f=select(j,['fork']);idle=select(j,['remove','drop','fixed','belt']);sub=select(j,['remove','drop','fixed'])
 a=sweeps(m);p=packed(a,'I02')
 b=rotating();t=packed(b,'I02')
 z,g,_=site();v=Set(z)
 # Rebuilt bound must contain real fork at bottom and top. All its points then translate through vertical prisms.
 u=a['Sweep/Root']['s'].fuse(a['Sweep/Blade']['s']).clean()
 r={}
 for h in [0.,135.]:
  d=mv(m['J/Fork']['s'],T(0,0,h)).cut(u)
  r[str(h)]=0. if not d else sum(i.volume for i in d.solids())
 assert max(r.values())<1e-6
 out=dict(uncovered_fork_mm3=r,scope='Z41..176, rigid travel only. Full height overbounds + derivative samples. P4 fork and two actual Grid-Links. No belt flex, drive chain, forces, loaded tracking, controller or unrepresented wiring.')
 paths=HERE/'evidence'
 def chk(n,u,v,margin=.3):
  a=Set(u).cross(v if isinstance(v,Set)else Set(v),margin)
  out[n]=a;print(n,a['nearest_mm'],a['nearest_pair'],a['narrow'],'/',a['pairs'],'flags',a['flags'][:6],flush=True)
  report(paths/'sweep02.json',out);return a
 chk('swept_vs_installed',p,idle)
 chk('swept_vs_spinning',p,t)
 chk('swept_vs_belt',p,select(j,['belt']))
 chk('swept_vs_fixture',p,v)
 chk('swept_vs_original_pack',p,g)
 # The upper stop witness is undrilled and was not an installed component. Check separately.
 s={}
 for y in [-26,26]:
  add(s,'P4/OldStop'+str(y),bx(-39.5+8/(2*tan(pi/10))+7.2,y,182.55,8.,5.,3.))
 st=packed(s,'I02')
 n='J/Fork'
 g1=m[n]['s']
 out['old_stop_common_mm3']={str(h):sum(common(mv(g1,T(0,0,h)),k['s'])for k in s.values())for h in (132.,133.,133.55,134.,135.)}
 print('stop',out['old_stop_common_mm3'])
 chk('top_vs_old_stop',tr(f,T(0,0,135)),st)
 # Repeat with sample-wise distances. Avoid interpreting triangle surfaces as interference volumes.
 rows=[];ii=Set(idle)
 for d in np.arange(0.,135.001,.5):
  q=Set(tr(f,T(0,0,d))).cross(ii,.05)
  rows.append([d,q['nearest_mm'],*q['nearest_pair'],q['pairs'],q['narrow'],len(q['flags'])])
 with (paths/'travel02.csv').open('w')as w:
  cw=csv.writer(w);cw.writerow(['rise','gap','moving','fixed','pairs','narrow','within_0.05']);cw.writerows(rows)
 out['sampled']=dict(samples=len(rows),whole_min=min(rows,key=lambda a:a[1]),contact_samples=sum(a[-1]>0 for a in rows),pairs=sum(a[-3]for a in rows),narrow=sum(a[-2]for a in rows))
 print('stroke',out['sampled'],flush=True)
 tools,exit=corridors()
 keep={**z,**select(j,['fixed','belt','drop']),**p}
 tt=packed(tools,'I02');ee=packed(exit,'I02')
 chk('straight_driver_vs_robot_and_full_stroke',tt,keep)
 chk('screw_exit_vs_fixture_and_fork',ee,{**z,**p,**{n:q for n,q in select(j,['drop','belt','fixed']).items()if 'Block'not in n}})
 chk('tools_vs_old_pack',tt,g)
 # Drop the complete rigid idler after backing out the four underside screws.
 # Belts stay on their pulleys. Nominal loop length available is evaluated separately.
 frame=Set({**z,**p}); posts=Set(select(j,['fixed']));post=select(j,['fixed'])
 moves=[(0.,0.),(0.,-12.),(20.,-12.),(20.,-63.)];out['removal_moves_XZ']=moves
 rows=[]
 for i,(a1,a2) in enumerate(zip(moves,moves[1:])):
  samples=int(np.linalg.norm(np.subtract(a2,a1))/.5)
  for x,d in np.linspace(a1,a2,samples+1)[int(i>0):]:
   moved=tr(select(j,['drop']),T(x,0,d))
   v1=Set(moved);j1=v1.cross(frame,.005);j2=v1.cross(posts,.005)
   C=hypot(G.FRONT_X-XR-x,G.FRONT_Z-ZR-d)
   rows.append([x,d,2*(CENTER-C),j1['nearest_mm'],*j1['nearest_pair'],j2['nearest_mm'],*j2['nearest_pair'],j1['pairs']+j2['pairs'],j1['narrow']+j2['narrow']])
 with (paths/'remove02.csv').open('w')as w:
  cw=csv.writer(w);cw.writerow(['+X','+Z','slack_mm','frame_gap','moving','fixed','post_gap','moving_post','fixed_post','pairs','narrow']);cw.writerows(rows)
 out['removal']=dict(samples=len(rows),min_frame=min(rows,key=lambda a:a[3]),min_posts_after_separation=min(rows[1:],key=lambda a:a[6]),max_loop_slack=max(a[2]for a in rows),min_loop_slack=min(a[2]for a in rows),pairs=sum(a[-2]for a in rows),narrow=sum(a[-1]for a in rows))
 report(paths/'sweep02.json',out)
 print('removal',out['removal'])
 picture({**j,**tt},'I02-service.png','I02    /    Straight access from underneath','120 mm tool corridors shown in blue     •     Retain guards on a raised stand     •     Isolate power first',eye=(1.3,-1.25,-.85),focus=(17,0,24),span=285)
if __name__=='__main__':measure(make())

