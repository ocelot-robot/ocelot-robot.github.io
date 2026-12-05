#!/usr/bin/env bash
# Fetch scanned household objects at pinned commits into .cache/ (gitignored).
#   Google Scanned Objects (CC-BY 4.0) via kevinzakka/mujoco_scanned_objects (MIT): textured meshes + convex collision parts
#   YCB objects (CC-BY 4.0) via elpis-lab/YCB_Dataset (MIT): textured meshes + CoACD collision parts
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)/.cache"
fetch() { # repo commit dest paths...
  local repo=$1 commit=$2 dest=$ROOT/$3; shift 3
  if [ -d "$dest/.git" ] && [ "$(git -C "$dest" rev-parse HEAD)" = "$commit" ]; then return; fi
  rm -rf "$dest"
  git clone -q --filter=blob:none --sparse "https://github.com/$repo.git" "$dest"
  git -C "$dest" sparse-checkout set "$@"
  git -C "$dest" checkout -q "$commit"
  echo "$repo @ $commit -> $dest"
}
fetch kevinzakka/mujoco_scanned_objects 6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c gso \
  models/Cole_Hardware_Mug_Classic_Blue models/Cole_Hardware_Bowl_Scirocco_YellowBlue models/Now_Designs_Bowl_Akita_Black \
  models/Threshold_Salad_Plate_Square_Rim_Porcelain models/Great_Dinos_Triceratops_Toy
fetch elpis-lab/YCB_Dataset 9e8c6488a2ff673d9aa48a91492fb89423c1b106 ycb ycb/apple ycb/orange ycb/banana
