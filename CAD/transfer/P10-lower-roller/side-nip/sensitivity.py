"""Centerline and offset sensitivity, with modeled wheel-edge direction."""
from side_nip import *
def main():
  plan=json.loads((D/'side_nip.json').read_text())
  cands=[q for n in (48,72)for q in [r for r in plan['adjustable_candidates'] if r['diameter']==n][:2]]
  ret=[]
  for c in cands:
    a=c['X'];z=c['Z'];R=c['diameter']/2;W=c['width']
    for mode,r in RADIUS.items():
      x,h=route(r); y0=c[mode][0]
      cs=[]
      for epsilon in (0,.5,1.,1.5,2.):
        rr=[]
        for g in (-epsilon,epsilon):
          dy=y0-g
          over=cyl_score(a,dy,z,R,W,(x,h,r))
          d=np.hypot(x-a,dy)
          dxy=np.maximum(d-R,0.);dz=np.maximum(abs(h-z)-W/2.,0.)
          angle=np.degrees(np.arctan2(dz,dxy));bearing=np.degrees(np.arctan2(abs(x-a),dy))
          rr.append([float(over.min()),float(over.max()),float(angle.max()),float(bearing.max())])
        cs.append(dict(wander_mm=epsilon,min_overlap=min(v[0]for v in rr),max_overlap=max(v[1]for v in rr),max_ball_to_contact_normal_elevation_deg=max(v[2]for v in rr),max_radial_direction_off_lateral_deg=max(v[3]for v in rr)))
      ret.append(dict(diameter=c['diameter'],X=a,Z=z,Y=y0,mode=mode,cases=cs))
  (D/'sensitivity.json').write_text(json.dumps(dict(results=ret,scope='Off-center sensitivity on same vertical path. High elevation means low tread-normal component; no claim of active controllability or known compression tolerance.'),indent=2)+'\n')
if __name__=='__main__':main()
