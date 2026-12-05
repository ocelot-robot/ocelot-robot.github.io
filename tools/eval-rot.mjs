// Evaluate rotation-task predictions end to end: node tools/eval-rot.mjs <pred scene dir>...  (dir .../predictions/<scene>)
import fs from 'node:fs';
import { build } from 'vite';
const out = await build({ logLevel: 'silent', build: { write: false, ssr: true, rollupOptions: { input: 'tools/rot-eval-harness.ts', external: ['mujoco'] } } });
const tmp = `tools/.rot-eval-${process.pid}.mjs`;
fs.writeFileSync(tmp, out.output[0].code);
const { evaluate } = await import(`./${tmp.slice(6)}`);
const rows = [];
for (const dir of process.argv.slice(2)) {
  const scene = dir.split('/predictions/')[1].replace(/\/$/, '');
  const cfg = JSON.parse(fs.readFileSync(`public/playground/scenes/${scene}.json`));
  const bytes = new Uint8Array(fs.readFileSync(`public/playground/${cfg.model}`));
  for (const e of JSON.parse(fs.readFileSync(`${dir}/index.json`)).predictions) {
    const pred = JSON.parse(fs.readFileSync(`${dir}/${e.file}`));
    const T = pred.camera.T_world_cam;
    const W = (q) => [0, 1, 2].map((r) => T[4 * r] * q[0] + T[4 * r + 1] * q[1] + T[4 * r + 2] * q[2] + T[4 * r + 3]);
    const c0 = [0, 1, 2].map((i) => pred.points.reduce((a, tr) => a + W(tr[0])[i], 0) / pred.points.length);
    const vis = Object.keys(cfg.objects).filter((n) => !(cfg.hidden ?? []).includes(n));
    const near = vis.reduce((b, n) => (Math.hypot(...[0, 1, 2].map((i) => cfg.objects[n].pos[i] - c0[i])) < Math.hypot(...[0, 1, 2].map((i) => cfg.objects[b].pos[i] - c0[i])) ? n : b));
    if (near !== e.object) { rows.push([dir, e.instruction, `fail    wrong object: points on the ${near}`]); continue; }
    const r = await evaluate(cfg, bytes, pred, e.object, e.check);
    rows.push([dir, e.instruction, r.error ? `fail    execution: ${r.error}` : `${r.ok ? 'SUCCESS' : 'fail   '} ${r.text}`]);
  }
}
fs.rmSync(tmp);
for (const r of rows) console.log(r.join(' | '));
console.log(`\n${rows.filter((r) => r[2].startsWith('SUCCESS')).length}/${rows.length} executions succeed`);
