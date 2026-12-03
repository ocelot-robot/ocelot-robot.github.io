#!/usr/bin/env bash
# Fetch the Franka Panda model from MuJoCo Menagerie at a pinned commit into .cache/ (gitignored).
set -euo pipefail
COMMIT=79a68d43c43bf2a2b281495be4c0fe7759506db2
DEST="$(cd "$(dirname "$0")/.." && pwd)/.cache/mujoco_menagerie"
if [ -d "$DEST/.git" ] && [ "$(git -C "$DEST" rev-parse HEAD)" = "$COMMIT" ]; then exit 0; fi
rm -rf "$DEST"
git clone -q --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git "$DEST"
git -C "$DEST" sparse-checkout set franka_emika_panda
git -C "$DEST" checkout -q "$COMMIT"
echo "Menagerie @ $COMMIT -> $DEST"
