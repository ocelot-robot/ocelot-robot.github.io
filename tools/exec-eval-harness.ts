// Run the simplified executor on a real cached prediction, headless; report where the object actually ends.
import loadMujoco from 'mujoco';
import type { MainModule } from 'mujoco';
import { MujocoSim } from '../src/playground/sim/MujocoSim';
import { planPickPlace, runExecution, canExecute } from '../src/playground/exec/PickPlace';
import { fitTrajectoryRansac, objectPoses } from '../src/playground/geometry/se3';
import { pointsInWorld } from '../src/playground/data/predictions';
import type { Prediction, SceneConfig } from '../src/playground/data/types';
import { snapEndpoint } from '../src/playground/exec/endpointSnap';

let mj: MainModule | null = null;
export async function evaluate(config: SceneConfig, bytes: Uint8Array, pred: Prediction, object: string, snap = false) {
  if (!canExecute(object)) return { skipped: true };
  mj ??= (await loadMujoco()) as MainModule;
  const sim = MujocoSim.fromBytes(mj, bytes, config);
  for (let i = 0; i < 250; i++) sim.advance(0.002);
  const b = sim.id('body', object);
  const x = sim.data.xpos as Float64Array, q = sim.data.xquat as Float64Array;
  const world = pointsInWorld(pred);
  let { fits } = fitTrajectoryRansac(world);
  let poses = objectPoses(fits, {
    pos: [x[3 * b], x[3 * b + 1], x[3 * b + 2]], quat: [q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]] });
  let snapInfo: unknown = null;
  if (snap) {
    const r = snapEndpoint(sim, pred, world, fits, poses, object);
    if ('error' in r) snapInfo = { error: r.error };
    else { poses = r.poses; fits = r.fits; snapInfo = r.info; }
  }
  const plan = planPickPlace(sim, object, poses, { place: !(snapInfo && !(snapInfo as { error?: string }).error), motion: fits });
  if ('error' in plan) { sim.dispose(); return { error: plan.error }; }
  let done = false;
  let phase = '';
  const trace: string[] = [];
  runExecution(sim, plan, object, (l) => (phase = l), () => (done = true));
  let maxZ = 0, lastLog = -1;
  for (let i = 0; i < (plan.duration + 2) / 0.002 && !done; i++) {
    sim.advance(0.002);
    maxZ = Math.max(maxZ, x[3 * b + 2]);
    if (process.env.TRACE && sim.time - lastLog > 0.25) { lastLog = sim.time; trace.push(`${sim.time.toFixed(2)} ${phase} obj=${[0,1,2].map((k) => x[3*b+k].toFixed(3)).join(',')} grip=${(sim.data.qpos as Float64Array)[7].toFixed(3)} hand=${[0,1,2].map((k) => x[3*sim.id('body','hand')+k].toFixed(3)).join(',')} ctrl0-6=${Array.from((sim.data.ctrl as Float64Array).slice(0,7)).map((v)=>v.toFixed(2)).join(',')}`); }
  }
  if (process.env.TRACE) { console.log(trace.join('\n')); console.log('PLAN END TCP target', JSON.stringify(poses[poses.length-1].pos.map((v)=>+v.toFixed(3)))); }
  for (let i = 0; i < 500; i++) sim.advance(0.002); // let it settle
  const end = [x[3 * b], x[3 * b + 1], x[3 * b + 2]];
  const predEnd = poses[poses.length - 1].pos;
  sim.dispose();
  return { end, predEnd, snapInfo, maxZ };
}
