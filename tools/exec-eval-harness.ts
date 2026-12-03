// Run the simplified executor on a real cached prediction, headless; report where the object actually ends.
import loadMujoco from 'mujoco';
import type { MainModule } from 'mujoco';
import { MujocoSim } from '../src/playground/sim/MujocoSim';
import { planPickPlace, runExecution, canExecute } from '../src/playground/exec/PickPlace';
import { fitTrajectory, objectPoses } from '../src/playground/geometry/se3';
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
  const fits = fitTrajectory(world);
  let poses = objectPoses(fits, {
    pos: [x[3 * b], x[3 * b + 1], x[3 * b + 2]], quat: [q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]] });
  let snapInfo: unknown = null;
  if (snap) {
    const r = snapEndpoint(sim, pred, world, fits, poses, object);
    if ('error' in r) snapInfo = { error: r.error };
    else { poses = r.poses; snapInfo = r.info; }
  }
  const plan = planPickPlace(sim, object, poses);
  if ('error' in plan) { sim.dispose(); return { error: plan.error }; }
  let done = false;
  runExecution(sim, plan, object, () => {}, () => (done = true));
  for (let i = 0; i < (plan.duration + 2) / 0.002 && !done; i++) sim.advance(0.002);
  for (let i = 0; i < 500; i++) sim.advance(0.002); // let it settle
  const end = [x[3 * b], x[3 * b + 1], x[3 * b + 2]];
  const predEnd = poses[poses.length - 1].pos;
  sim.dispose();
  return { end, predEnd, snapInfo };
}
