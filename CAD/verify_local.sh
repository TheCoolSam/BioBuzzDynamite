#!/usr/bin/env bash
# Verify only witnesses that can replay from a public checkout. No downloads.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$here"
sha256sum -c SHA256SUMS
work="$(mktemp -d)"
trap 'rm -rf -- "$work"' EXIT
cp -R replay_guide.py studies transfer "$work/"
cd "$work"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OCP_NUM_THREADS=2
unset PYTHONPATH
python -B replay_guide.py
python -B transfer/paddle/paddle_geometry.py
PADDLE_FORWARD=1 python -B transfer/paddle/paddle_geometry.py
python -B transfer/rollers/envelope.py
python -B transfer/P6-entry/paddle_entry.py | cmp transfer/P6-entry/paddle_entry.json
python -B transfer/P6-entry/entry_solids.py
echo 'Public geometry replay passed. P7 and full R99 still require the matching CAD fixture bank. No fabrication approval.'
