// Feasibility of the rotation tasks with IDEAL object trajectories (not predictions): can the executor do them?
import fs from 'node:fs';
import { build } from 'vite';
const out = await build({ logLevel: 'silent', build: { write: false, ssr: true, rollupOptions: { input: 'tools/rot-eval-harness.ts', external: ['mujoco'] } } });
fs.writeFileSync('tools/.rot-harness.mjs', out.output[0].code);
const { ideal } = await import('./.rot-harness.mjs');
const cfg = JSON.parse(fs.readFileSync(`public/playground/scenes/${process.env.SCENE}.json`));
const bytes = new Uint8Array(fs.readFileSync(`public/playground/${cfg.model}`));
const tasks = JSON.parse(fs.readFileSync(process.argv[2]));
const D = Math.PI / 180;
for (const t of tasks) {
  let axis = [0, 0, 1], angle = 0, to;
  if (t.check.type === 'yaw') angle = t.check.deg * D;
  if (t.check.type === 'face') {
    const p = cfg.objects[t.object].pos, q = cfg.objects[t.object].quat, yaw = 2 * Math.atan2(q[3], q[0]);
    const want = Math.atan2(-p[1], -p[0]);
    angle = Math.atan2(Math.sin(want - yaw), Math.cos(want - yaw));
  }
  if (t.check.type === 'pour') {
    const p = cfg.objects[t.object].pos, b = cfg.objects[t.check.target].pos;
    const d = [b[0] - p[0], b[1] - p[1]], n = Math.hypot(...d), u = [d[0] / n, d[1] / n];
    axis = [-u[1], u[0], 0]; angle = Number(process.env.POUR_DEG ?? 95) * D; to = [b[0] - Number(process.env.POUR_OFF ?? 0.06) * u[0], b[1] - Number(process.env.POUR_OFF ?? 0.06) * u[1]];
  }
  const r = await ideal(cfg, bytes, t.object, t.check, axis, angle, to, 0.06, t.check.type === 'pour' ? 0.08 : 0);
  console.log(`${t.text}: ${r.error ? 'ERROR ' + r.error : (r.ok ? '✓ ' : '✗ ') + r.text}`);
}
fs.rmSync('tools/.rot-harness.mjs');
