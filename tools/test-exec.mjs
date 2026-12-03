import fs from 'node:fs';
import { build } from 'vite';
const out = await build({ logLevel: 'silent', build: { write: false, ssr: true, rollupOptions: { input: 'tools/exec-harness.ts', external: ['mujoco'] } } });
fs.writeFileSync('tools/.exec-harness.mjs', out.output[0].code);
const { run } = await import('./.exec-harness.mjs');
const scene = process.env.SCENE ?? 'tabletop_v2';
const cfg = JSON.parse(fs.readFileSync(`public/playground/scenes/${scene}.json`));
const bytes = new Uint8Array(fs.readFileSync(`public/playground/${cfg.model}`));
const cases = scene === 'tabletop_pick' ? [['apple', 'black_bowl'], ['apple', 'blue_box'], ['orange', 'black_bowl']] : scene === 'tabletop_v2'
  ? [['apple', 'yellow_bowl'], ['pink_block', 'blue_box'], ['orange', 'black_bowl'], ['green_block', 'yellow_bowl']]
  : [['pink_block', 'blue_box'], ['orange', 'blue_box']];
for (const [obj, tgt] of cases) {
  const t = cfg.objects[tgt].pos;
  const r = await run(cfg, bytes, obj, [t[0], t[1], 0.10]);
  if (r.error) { console.log(obj, 'ERROR', r.error); continue; }
  const d = Math.hypot(r.end[0] - t[0], r.end[1] - t[1]);
  console.log(`${obj} -> ${tgt}: end ${(d * 100).toFixed(1)} cm from target centre (xy), z ${r.end[2].toFixed(3)}, peak z ${r.maxZ.toFixed(2)}, ${r.duration.toFixed(1)} s`);
}
fs.rmSync('tools/.exec-harness.mjs');
