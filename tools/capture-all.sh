#!/usr/bin/env bash
# Capture observations for every scene listed in inference/instructions.json (needs `vite preview` on 127.0.0.1:4173).
set -euo pipefail
for s in $(python3 -c "import json;print(' '.join(json.load(open('inference/instructions.json'))))"); do
  node tools/capture-observation.mjs http://127.0.0.1:4173/ "$s" | sed 's/; median.*//'
done
