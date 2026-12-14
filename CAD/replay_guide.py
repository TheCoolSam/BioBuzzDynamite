"""Portable R86/R93 local exact geometry replay; not the full-robot collision screen."""
import tempfile
from pathlib import Path
import build123d as b
import numpy as np

ROOT = Path(__file__).resolve().parent
O = np.array([90.0, 248.0])

def vec(a):
    a = np.radians(a)
    return np.array([-np.cos(a), np.sin(a)]).T

def xzp(poly, y, w):
    wire = b.Wire.make_polygon([(x, y, z) for x, z in poly], close=True)
    return b.Solid.extrude(b.Face(wire), (0, w, 0))

def main():
    old = ROOT / "studies/upper/guide/tie86.py"
    new = ROOT / "studies/upper/guide_mount/saddle93.py"
    # Run the preserved geometry definitions, excluding workstation-specific imports
    # and their separate workbench collision/evidence entry points.
    import json
    shared = {"b": b, "np": np, "json": json, "O": O, "vec": vec, "xzp": xzp, "U": old.parent}
    data = old.read_text()
    exec(data[data.index("R=json.loads"):data.index("out={}")], shared)
    out = Path(tempfile.mkdtemp(prefix="RAGNAR-R93-HOLD-"))
    src = new.read_text()
    local_src = src[src.index("X=-61."):src.index("def fob")]
    local_src = local_src.replace("b.import_brep(str(OLD/'R86-Pollen-shuttle-not-loaded.brep'))", "G")
    exec(local_src, shared)
    x, y, z = (shared[n] for n in ("X", "Y", "Z"))
    guide, keeper, rail = shared["shaped"](x, y, z)
    whole_stroke = shared["bx"](x, y, z, 8.0, 80.0, 8.0)
    vol = shared["vol"]
    assert all(shared["solid"](g) for g in (guide, keeper, rail))
    volumes = [vol(guide.intersect(whole_stroke)), vol(keeper.intersect(whole_stroke)), vol(guide.intersect(keeper))]
    assert max(volumes) < 1e-5, volumes
    for mode, travel in (("Pollen", 0.0), ("Nectar", 28.0)):
        move = b.Pos(0.0, travel, 0.0)
        path = out / f"R93-{mode}-HOLD.brep"
        b.export_brep(b.Compound(children=[move * guide, move * keeper, rail]), str(path))
        assert len(b.import_brep(str(path)).solids()) == 3
    print("R93 local 28 mm full-stroke overlap volumes (mm³):", volumes)
    print("Read back both three-body files:", out)

if __name__ == "__main__":
    main()
