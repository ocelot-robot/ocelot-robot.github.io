// Headless check: load the compiled scene, reset to the scene config, simulate, and report drift.
import fs from 'node:fs';
import loadMujoco from 'mujoco';
const cfg = JSON.parse(fs.readFileSync(`public/playground/scenes/${process.env.SCENE ?? 'tabletop_default'}.json`, 'utf8'));
const mj = await loadMujoco();
mj.FS.writeFile('/m.mjb', fs.readFileSync('public/playground/' + cfg.model));
const m = mj.MjModel.mj_loadBinary('/m.mjb', new mj.MjVFS());
const d = new mj.MjData(m);
const jid = (n) => mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT.value, n);
mj.mj_resetData(m, d);
cfg.robot.joints.forEach((j, i) => (d.qpos[m.jnt_qposadr[jid(j)]] = cfg.robot.home[i]));
d.ctrl.set(cfg.robot.homeCtrl);
const hidden = new Set(cfg.hidden ?? []); let parked = 0;
for (const [n, p] of Object.entries(cfg.objects)) { const a = m.jnt_qposadr[jid(n)]; if (hidden.has(n)) { d.qpos.set([-1.4, -1.2 + 0.35 * parked++, -0.6], a); d.qpos.set([1, 0, 0, 0], a + 3); continue; } d.qpos.set(p.pos, a); d.qpos.set(p.quat, a + 3); }
const seconds = Number(process.argv[2] ?? 10);
const t0 = performance.now();
for (let i = 0; i < seconds / m.opt.timestep; i++) mj.mj_step(m, d);
console.log(`simulated ${seconds}s in ${((performance.now() - t0) / 1000).toFixed(2)}s wall, ncon=${d.ncon}`);
const armErr = cfg.robot.joints.slice(0, 7).map((j, i) => Math.abs(d.qpos[m.jnt_qposadr[jid(j)]] - cfg.robot.home[i]));
console.log('max arm joint error (rad):', Math.max(...armErr).toFixed(4));
for (const [n, p] of Object.entries(cfg.objects)) {
  if (hidden.has(n)) continue;
  const a = m.jnt_qposadr[jid(n)];
  const drift = Math.hypot(...[0, 1, 2].map((k) => d.qpos[a + k] - p.pos[k]));
  console.log(`${n.padEnd(13)} drift ${(drift * 1000).toFixed(1)} mm  z=${d.qpos[a + 2].toFixed(4)}`);
}
