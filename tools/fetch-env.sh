#!/usr/bin/env bash
# CC0 assets from Poly Haven (https://polyhaven.com): studio HDRI, oak veneer table PBR textures (1k).
set -euo pipefail
D="$(cd "$(dirname "$0")/.." && pwd)/public/playground"
B=https://dl.polyhaven.org/file/ph-assets
curl -fsSL "$B/HDRIs/hdr/1k/poly_haven_studio_1k.hdr" -o "$D/env/poly_haven_studio_1k.hdr"
for m in diff rough nor_gl; do
  curl -fsSL "$B/Textures/jpg/1k/oak_veneer_01/oak_veneer_01_${m}_1k.jpg" -o "$D/textures/oak_veneer_01_${m}_1k.jpg"
done
ls -la "$D/env" "$D/textures"
