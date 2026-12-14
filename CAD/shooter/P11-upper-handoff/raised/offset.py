"""Move receiver bearings along unchanged wheel axes, conserving both-size capture geometry."""
from fixture import *
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--assembly-source',type=Path,required=True)
    args=p.parse_args();sys.path.insert(0,str(args.assembly_source));import assembly98 as A
    j=A.Joined();u=np.array([-np.sin(np.pi/4),0,np.cos(np.pi/4)])
    out=[]
    for offset in [-7.,-6.,-5.,-4.,-3.,-2.,-1.,0.,1.,2.,3.,4.,5.,6.,7.]:
        group={}
        # ≥5.0 mm clear of the modeled tire axial face for shoulder/keeper reservation.
        b0=23.+offset;inner=b0-2.5;ext=b0+2.5
        assert inner>8.
        for mode,y in zip(('Pollen','Nectar'),(46.5,54.)):
            f=int(mode=='Nectar');land=A.moved(j.R,28.*f)
            guide=j.solid(land['Guide'])
            for h in (-1,1):
                c=np.array([10.,h*y,216.]);B=A.cylinder(c+b0*u,u,7.5,5.)
                ds=B.distance_to(guide);V=overlap(B,guide)[0] if ds<.01 else 0.
                group[f'{mode}:{h}']=[float(ds),float(V)]
        row=dict(offset_mm=offset,bearing_center_axial_mm=b0,inner_face_to_nominal_tire_axial_mm=inner-8.,
                 gap_or_overlap_with_exact_guide=group,minimum_distance_mm=min(a[0]for a in group.values()),shaft_end_at_least_axial_mm=ext+1.)
        out.append(row)
        print(row,flush=True)
    report(D/'offset.json',dict(rows=out,scope='Exact receiver bearing reserve Ø15×5 vs actual R95 Guide extent at the two travel endpoints. Identical adjustment for both sides. Shaft projection must be resized after the selected bearing position. No real bearing SKU, bearing keepers, tool access or drive modeled; neither Pollen nor Nectar running clearances established.'))
if __name__=='__main__':main()
