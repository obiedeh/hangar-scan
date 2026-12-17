#!/usr/bin/env bash
# Build a flat, browser-uploadable copy of the Space: the app as 3.7 MB archive parts plus
# deploy/Dockerfile.split, which reassembles them at build time. Used when the Space is
# updated through the Hugging Face web uploader (it flattens folders and takes small files).
# Usage: bash deploy/make_space_bundle.sh runs/<run> && bash deploy/make_split_upload.sh
set -euo pipefail
OUT=dist/split && rm -rf "$OUT" && mkdir -p "$OUT"
(cd dist/space && tar czf "../../$OUT/app.tgz" --exclude=./README.md --exclude=./Dockerfile .)
(cd "$OUT" && split -b 3700000 -d -a 2 app.tgz app.tgz.part && rm app.tgz)
cp deploy/Dockerfile.split "$OUT/Dockerfile"; cp deploy/SPACE_README.md "$OUT/README.md"
ls -la "$OUT"
