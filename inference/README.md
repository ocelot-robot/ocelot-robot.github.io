# Cached OCELOT predictions for the playground

The playground's cached mode only shows genuine OCELOT output computed on the exact scene the browser renders.

1. `npm run build && npx vite preview --port 4173` then `node tools/capture-observation.mjs` renders the observation
   camera (640x480 RGB, metric depth, K, camera pose) into `observations/<scene>/`. The scene config hash is recorded.
2. On a GPU machine with the OCELOT code and the `ctrl-lgoff` checkpoint_6, run `run_ocelot.py` (see its docstring).
   It uses the paper's model call (`model_server.py`) unchanged and writes
   `public/playground/predictions/<scene>/*.json` with `provenance.source = "ocelot-cached"`.
3. Commit the predictions. Re-capture and re-run whenever the scene config or the renderer changes.
