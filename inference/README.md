# Cached OCELOT predictions for the playground

The playground only shows genuine OCELOT output computed on the exact scene the browser renders.
`tools/capture-observation.mjs` renders the observation camera (RGB, metric depth, K, camera pose) into
`inference/observations/<scene>/`; predictions are computed offline with the released checkpoint and committed to
`public/playground/predictions/<scene>/` with `provenance.source = "ocelot-cached"`.
