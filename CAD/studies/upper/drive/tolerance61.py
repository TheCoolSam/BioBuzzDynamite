from pair_util import *
U=Path(__file__).parent
out={}
for tag,r0 in RADII.items():
 zs=np.arange(145.,158.0001,.025); p=np.column_stack((np.zeros(len(zs)),np.zeros(len(zs)),zs))
 results=[]
 for zc,fs,sq in itertools.product((168.5,168.75,169.,169.25),(6.5,6.75,7.0,7.25),(7.2,7.4,7.6)):
  outcomes=[]
  for gf,gp,rz,sz_ in itertools.product((-.25,.25),(-.2,.2),(-.25,.25),(-.25,.25)):
   rotor=alter(0,zc+rz,r0,90.,0.,16.,sq+gp)
   C=cP(r0,rotor,p,16.)
   R=14.415
   F=r0-.5+R-np.hypot(r0-(fs+gf)+1.5+R,np.maximum(0,zs-(134.585+sz_)))
   ii=np.flatnonzero(np.minimum(C,F)>=1.5)
   travel=0 if len(ii)<2 else float(zs[ii[-1]]-zs[ii[0]])
   gapz=zc+rz-16-(149+sz_)
   hard_core=10-(sq+gp)
   outcomes.append([travel,gapz,hard_core,[gf,gp,rz,sz_]])
  row=dict(center_z=zc,nominal_fixed_squeeze=fs,nominal_wheel_squeeze=sq,
           worst_overlap=min(m[0]for m in outcomes),worst_package_gap=min(m[1]for m in outcomes),worst_core=min(m[2]for m in outcomes))
  results.append(row)
 out[tag]=dict(assumptions='mode-relative datum +/-0.25mm each side; calibrated geometric squeeze +/-0.25 fixed, +/-0.2 rotor; 16 modeled deterministic corner cases, not characterized robot tolerances',rows=results)
 ranked=sorted(results,key=lambda u:(u['nominal_fixed_squeeze'],u['nominal_wheel_squeeze'],-u['worst_package_gap']))
 print(tag,[u for u in ranked if u['worst_overlap']>=1.5 and u['worst_package_gap']>=2.5 and u['worst_core']>=2.0][:7],flush=True)
(U/'tolerance61.json').write_text(json.dumps(out,indent=2))
