// Evaluate the browser executor on every cached prediction set given: node tools/eval-exec.mjs <pred scene dir>...
import fs from 'node:fs';
import path from 'node:path';
import { build } from 'vite';
const out = await build({ logLevel: 'silent', build: { write: false, ssr: true, rollupOptions: { input: 'tools/exec-eval-harness.ts', external: ['mujoco'] } } });
fs.writeFileSync('tools/.eval-harness.mjs', out.output[0].code);
const { evaluate } = await import('./.eval-harness.mjs');
const SHAPE = { blue_box: ['rect', 0.09, 0.07], orange_plate: ['disc', 0.10], yellow_bowl: ['disc', 0.057], black_bowl: ['disc', 0.08], white_bowl: ['disc', 0.085], white_plate: ['rect', 0.08, 0.08] };
const DEFAULT_META = { 'pick up the apple and put it in the orange plate': ['apple', 'orange_plate'], 'pick up the pink block and put it in the blue box': ['pink_block', 'blue_box'],
  'pick up the orange and put it in the blue box': ['orange', 'blue_box'], 'pick up the green block and put it on the orange plate': ['green_block', 'orange_plate'] };
const inTarget = (tgt, pose, p, margin) => {
  const [kind, a, b] = SHAPE[tgt]; const [x0, y0] = pose.pos; const [w, , , qz] = pose.quat; const yaw = 2 * Math.atan2(qz, w);
  const dx = p[0] - x0, dy = p[1] - y0, lx = Math.cos(-yaw) * dx - Math.sin(-yaw) * dy, ly = Math.sin(-yaw) * dx + Math.cos(-yaw) * dy;
  return kind === 'disc' ? Math.hypot(lx, ly) <= a - margin : Math.abs(lx) <= a - margin && Math.abs(ly) <= b - margin;
};
const rows = [];
for (const dir of process.argv.slice(2)) {
  const scene = dir.includes('/predictions/') ? dir.split('/predictions/')[1].replace(/\/$/, '') : path.basename(dir);
  const cfg = JSON.parse(fs.readFileSync(`public/playground/scenes/${scene}.json`));
  const bytes = new Uint8Array(fs.readFileSync(`public/playground/${cfg.model}`));
  for (const e of JSON.parse(fs.readFileSync(`${dir}/index.json`)).predictions) {
    const [obj, tgt] = e.object ? [e.object, e.target] : DEFAULT_META[e.instruction] ?? [];
    if (!tgt) continue;
    const pred = JSON.parse(fs.readFileSync(`${dir}/${e.file}`));
    // As in the page: the executed object is the configured object nearest the predicted points' knot-0 centroid.
    const T = pred.camera.T_world_cam;
    const W = (q) => [0, 1, 2].map((r) => T[4 * r] * q[0] + T[4 * r + 1] * q[1] + T[4 * r + 2] * q[2] + T[4 * r + 3]);
    const c0 = [0, 1, 2].map((i) => pred.points.reduce((a, tr) => a + W(tr[0])[i], 0) / pred.points.length);
    const near = Object.keys(cfg.objects).reduce((b, n) => (Math.hypot(...[0, 1, 2].map((i) => cfg.objects[n].pos[i] - c0[i])) < Math.hypot(...[0, 1, 2].map((i) => cfg.objects[b].pos[i] - c0[i])) ? n : b));
    if (near !== obj) { rows.push([dir, e.instruction, `fail    points on the ${near}, not the ${obj}`]); continue; }
    const r = await evaluate(cfg, bytes, pred, obj, process.env.SNAP === '1');
    if (r.skipped) continue;
    if (r.error) { rows.push([dir, e.instruction, 'ERROR ' + r.error]); continue; }
    const ok = inTarget(tgt, cfg.objects[tgt], r.end, 0.01) && r.end[2] < 0.12;
    const predOk = inTarget(tgt, cfg.objects[tgt], r.predEnd, 0.0);
    const d = Math.hypot(r.end[0] - cfg.objects[tgt].pos[0], r.end[1] - cfg.objects[tgt].pos[1]) * 100;
    const sn = r.snapInfo ? (r.snapInfo.error ? ` snap=REJECTED(${r.snapInfo.error.slice(0, 40)})` : ` snap s=${r.snapInfo.scale.toFixed(3)} gap ${(r.snapInfo.gapBefore * 100).toFixed(1)}->${(r.snapInfo.gapAfter * 100).toFixed(1)}cm`) : '';
    rows.push([dir, e.instruction, `${ok ? 'SUCCESS' : 'fail   '} pred_end_in=${predOk ? 'y' : 'n'} final ${d.toFixed(1)} cm from ${tgt} centre, z=${r.end[2].toFixed(3)}${sn}`]);
  }
}
fs.rmSync('tools/.eval-harness.mjs');
for (const r of rows) console.log(r.join(' | '));
console.log(`\n${rows.filter((r) => r[2].startsWith('SUCCESS')).length}/${rows.length} executions succeed`);
