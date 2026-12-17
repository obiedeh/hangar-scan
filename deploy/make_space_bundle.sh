#!/usr/bin/env bash
# Build the folder that is uploaded to the Hugging Face Space (Docker SDK).
# Usage: bash deploy/make_space_bundle.sh runs/b787  -> dist/space/
set -euo pipefail
RUN=${1:-runs/b787}
rm -rf dist/space && mkdir -p dist/space/jobs/sample
cp -r hangarscan config web data run_sim.py requirements.txt Dockerfile dist/space/
cp deploy/SPACE_README.md dist/space/README.md
cp "$RUN"/run_log.json "$RUN"/report.json "$RUN"/preview.bin dist/space/jobs/sample/
cp data/b787_10.stl dist/space/jobs/sample/object.stl
python3 - "$RUN" <<'PY'
import sys, sys as _s
sys.path.insert(0, "scripts")
from build_pages import decimate_ply
print("sample ply points:", decimate_ply(sys.argv[1] + "/scan.ply", "dist/space/jobs/sample/scan.ply", 0.03))
PY
echo '{"status": "done", "name": "b787_10.stl (reference run)"}' > dist/space/jobs/sample/status.json
find dist/space -name __pycache__ -prune -exec rm -rf {} +
du -sh dist/space
