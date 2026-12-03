# ocelot-robot.github.io
OCELOT project website

## Interactive playground

- `src/playground/` – lazy-loaded playground: `sim/` MuJoCo WASM wrapper, `render/` Three.js scene, `data/types.ts` shared data formats (scene configs, predictions with provenance, SE(3) trajectories)
- `sim/scene.xml` – tabletop scene; includes the MuJoCo Menagerie Franka Panda (Apache-2.0)
- `public/playground/` – compiled physics model (`.mjb`), decimated visual meshes (`visual.json/.bin`), scene configs

```bash
npm run build:model   # fetch Menagerie (pinned) into .cache/, compile sim/scene.xml -> public/playground/
npm run check:sim     # headless 20 s stability check
```

The model is compiled with the same MuJoCo WASM build the browser uses, so the binary format always matches.
