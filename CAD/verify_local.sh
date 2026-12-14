#!/usr/bin/env bash
# Verify only witnesses that can replay from a public checkout. No downloads.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$here"
sha256sum -c SHA256SUMS
work="$(mktemp -d)"
trap 'rm -rf -- "$work"' EXIT
cp -R replay_guide.py studies transfer shooter integration "$work/"
cd "$work"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OCP_NUM_THREADS=2
unset PYTHONPATH
python -c 'import sys; sys.exit(0 if sys.version_info[:2] == (3,12) else "Use Python 3.12 for the pinned CAD replay")'
python -B replay_guide.py
python -B transfer/paddle/paddle_geometry.py
PADDLE_FORWARD=1 python -B transfer/paddle/paddle_geometry.py
python -B transfer/rollers/envelope.py
python -B transfer/P6-entry/paddle_entry.py | cmp transfer/P6-entry/paddle_entry.json
python -B transfer/P6-entry/entry_solids.py
python -B transfer/P10-lower-roller/floating.py
python - <<'CHECK'
import json
from pathlib import Path
d = Path("transfer/P10-lower-roller")
result = json.loads((d / "floating.json").read_text())
for witness in result["witnesses"]:
    witness.pop("samples")
assert result == json.loads((d / "floating_summary.json").read_text()), "P10 float comparison failed"
CHECK
python -B transfer/P10-lower-roller/transfer.py
cmp transfer/P10-lower-roller/{transfer.json,transfer_summary.json}
cp shooter/P11-upper-handoff/handoff.json handoff-expected.json
python -B shooter/P11-upper-handoff/handoff.py
cmp shooter/P11-upper-handoff/handoff.json handoff-expected.json
cp transfer/fork-bed/geometry.json fork-expected.json
python -B transfer/fork-bed/geometry.py
cmp transfer/fork-bed/geometry.json fork-expected.json
python -B transfer/rear-idler/verify_lower09.py
python -B transfer/rear-idler/verify_mount13.py
python -B shooter/P11-upper-handoff/whole-path/verify_handoff21.py
python -B shooter/P11-upper-handoff/whole-path/I33-slider/verify_recorded_i33.py
python -B integration/I35-I36-HOLD/verify_records.py
echo 'Public geometry replay passed. P7–P9, full R99, and P10/P11 hardware mesh checks still require the matching CAD fixture bank. No fabrication approval.'
