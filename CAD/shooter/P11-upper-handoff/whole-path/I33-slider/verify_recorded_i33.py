"""Check held study artifacts without access to the CAD fixture bank."""
from pathlib import Path
import json
import tarfile

p = Path(__file__).resolve().parent
motion = json.loads((p / "evidence/upper33_motion.json").read_text())["results"]
assert len(motion) == 2 and {r["sign"] for r in motion} == {-1, 1}
for r in motion:
    assert r["stock_mount_hole_fill"] == [1.0, 1.0]
    assert r["checked_stock_face_overlap_mm3"] == 0
    assert len(r["rows"]) == 96
    assert all(not s["against_other_hood"]["flags"] for s in r["rows"])
pos = next(r for r in motion if r["sign"] == 1)
checks = {r["key"]: r for r in pos["checks"]}
assert 0.61 < checks["synchronous/against_other_hood"]["nearest_mm"] < 0.62
assert 0.63 < checks["receiver_first/against_other_hood"]["nearest_mm"] < 0.65
balls = json.loads((p / "evidence/upper33_ball.json").read_text())["rows"]
assert [(r["mode"], r["sampled_centers"], r["hard_flags"]) for r in balls] == [
    ("Pollen", 10179, 0), ("Nectar", 2106, 0)
]
with tarfile.open(p / "I33-editable-solids-HOLD.tar.gz", "r:gz") as archive:
    assert set(archive.getnames()) == {
        f"I33-{part}-{side}-HOLD.brep" for part in ("root", "moving") for side in (-1, 1)
    }
    assert all(archive.extractfile(n).read(80).startswith(b"DBRep_DrawableShape") for n in archive.getnames())
print("I33 study artifacts checked; geometry, hardware, and fabrication remain HOLD.")
