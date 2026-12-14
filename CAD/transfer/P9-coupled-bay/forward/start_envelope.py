"""Measure a partial R98 successor's Pollen-down size without rejected feed."""
import argparse,csv,json
from pathlib import Path
from rig import *
def report_sizes(items,mesh_reserve=.30):
    names,A0=zip(*items)
    A=np.stack(A0);B=np.stack([A[:,0,:].min(axis=0),A[:,1,:].max(axis=0)])
    near_limit=[[names[int(i)] for i in A[:,0,:].argmin(axis=0)],[names[int(i)] for i in A[:,1,:].argmax(axis=0)]]
    upper=B+np.array([[-mesh_reserve]*3,[mesh_reserve]*3])
    # Ground datum is fixed; the floor of the inspection box is at min(z,0).
    nominal=B[1]-np.minimum(B[0],np.array([np.inf,np.inf,0.]));high=upper[1]-np.minimum(upper[0],np.array([np.inf,np.inf,0.]))
    return dict(placements=len(names),bounds=B,nominal_size_mm=nominal,padded_size_mm=high,padded_start_spare_mm=457.2-high,limit_parts=near_limit)
def main():
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--placement-csv',type=Path,required=True);a.add_argument('--mesh-cache',type=Path,action='append',required=True)
    a.add_argument('--overlay',action='append',type=Path,required=True);a.add_argument('--battery',type=Path);a.add_argument('--out',type=Path,required=True)
    q=a.parse_args();keep=[];skip=[]
    with q.placement_csv.open(newline='') as fp:
        for row in csv.DictReader(fp):
            n=row['name'];k=row['key']
            if n.startswith(('F/','R/','K/Pack','K/Shoe','K/Cable','K/Strap')):
                skip.append(n);continue
            source=next((r/(k+'.npz')for r in q.mesh_cache if (r/(k+'.npz')).exists()),None)
            if source is None:raise FileNotFoundError(f'{n}: {k}')
            with np.load(source) as f: vertices=f['v']
            M=np.array([float(i) for i in row['4x4 row-major pose mm'].split()]).reshape(4,4)
            keep.append((n,bb(points(vertices,M))))
    assert sum(n.startswith('F/')for n in skip)>20 and sum(n.startswith('R/')for n in skip)==12
    joined=keep.copy()
    for p in q.overlay:
        m=bd.import_brep(str(p)) if p.suffix=='.brep' else bd.import_step(str(p))
        assert m.solids()
        for i,s in enumerate(m.solids()):joined.append((f'{p.stem}/body{i}',box(s)))
    if q.battery:
        d=loadjson(q.battery);pack=mv(restore('K_033'),np.asarray(d['transform']))
        joined.append(('Battery case at new datum HOLD',box(pack)))
    r=dict(reference_after_removal=report_sizes(keep),after_overlays=report_sizes(joined),excluded=skip,mesh_reserve_each_side_mm=.30,battery_installed=bool(q.battery),
      scope='Static extent for scope-listed R98 Pollen-down/−20° placement meshes plus exact overlay solids, not a proof of fit, ball transfer or collision freedom. Includes the P6 blade proxy only as an envelope alongside the P4 witness. Does not include full new P4 mechanism, motor mounts, restraint and wiring, final Flower ramp, or validated receiver; no production release.')
    report(q.out,r);print(r,flush=True)
if __name__=='__main__':main()
