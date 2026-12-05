// Headless rotation-task evaluation: same steps as the page (RANSAC SE(3) fit, endpoint correction, executor,
// MuJoCo recording), judged by src/playground/exec/rotationCheck.ts. Also runs ideal (synthetic) trajectories.
import loadMujoco from 'mujoco';
import type { MainModule } from 'mujoco';
import { MujocoSim } from '../src/playground/sim/MujocoSim';
import { planPickPlace, canExecute } from '../src/playground/exec/PickPlace';
import { recordExecution } from '../src/playground/exec/record';
import { fitTrajectoryRansac, objectPoses, type RigidFit } from '../src/playground/geometry/se3';
import { pointsInWorld } from '../src/playground/data/predictions';
import { snapEndpoint } from '../src/playground/exec/endpointSnap';
import { checkRotation, type RotationCheck } from '../src/playground/exec/rotationCheck';
import type { Pose, Prediction, SceneConfig } from '../src/playground/data/types';

let mj: MainModule | null = null;
async function settled(config: SceneConfig, bytes: Uint8Array) {
  mj ??= (await loadMujoco()) as MainModule;
  const sim = MujocoSim.fromBytes(mj, bytes, config);
  for (let i = 0; i < 250; i++) sim.advance(0.002);
  return sim;
}
function pose(sim: MujocoSim, object: string): Pose {
  const b = sim.id('body', object), x = sim.data.xpos as Float64Array, q = sim.data.xquat as Float64Array;
  return { pos: [x[3 * b], x[3 * b + 1], x[3 * b + 2]], quat: [q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]] };
}
function run(sim: MujocoSim, object: string, poses: Pose[], fits: RigidFit[], check: RotationCheck, place: boolean) {
  const plan = planPickPlace(sim, object, poses, { place, motion: fits });
  if ('error' in plan) return { error: plan.error };
  const rec = recordExecution(sim, plan, object);
  if (process.env.TRACE) {
    const hand = sim.id('body', 'hand');
    // replay recorded qpos to get hand yaw
    for (let i = 0; i < rec.qpos.length; i += 30) {
      (sim.data.qpos as Float64Array).set(rec.qpos[i]); sim.mj.mj_forward(sim.model, sim.data);
      const xm = sim.data.xmat as Float64Array; const hy = Math.atan2(xm[9 * hand + 3], xm[9 * hand]) * 57.3;
      const q = rec.objQuat[i]; const oy = 2 * Math.atan2(q[3], q[0]) * 57.3;
      console.log(`t=${(i / 60).toFixed(1)} seg=${plan.segments[rec.seg[i]].label} handYaw=${hy.toFixed(0)} objYaw=${oy.toFixed(0)} objZ=${rec.objPath[i][2].toFixed(3)} grip=${rec.qpos[i][7].toFixed(3)}`);
    }
  }
  return checkRotation(check, rec.objPath, rec.objQuat, sim.config.objects);
}

export async function evaluate(config: SceneConfig, bytes: Uint8Array, pred: Prediction, object: string, check: RotationCheck) {
  if (!canExecute(object)) return { error: `no grasp for ${object}` };
  const sim = await settled(config, bytes);
  const world = pointsInWorld(pred);
  let { fits } = fitTrajectoryRansac(world);
  let poses = objectPoses(fits, pose(sim, object));
  // Endpoint correction only where the task ends with the object back on the table (not for pouring).
  let snapped = false;
  if (check.type !== 'pour') {
    const r = snapEndpoint(sim, pred, world, fits, poses, object);
    if (!('error' in r)) { poses = r.poses; fits = r.fits; snapped = true; }
  }
  const out = run(sim, object, poses, fits, check, !snapped);
  sim.dispose();
  return out;
}

/** Ideal trajectory: lift 6 cm, apply rotation R(s) about the grasp-free object centre, (optionally) move to `to`, lower. */
export async function ideal(config: SceneConfig, bytes: Uint8Array, object: string, check: RotationCheck, axis: number[], angle: number, to?: number[], lift = 0.06, pivotZ = 0) {
  const sim = await settled(config, bytes);
  const o = pose(sim, object).pos;
  const p0 = [o[0], o[1], o[2] + pivotZ];
  const K = 16;
  const fits: RigidFit[] = [];
  for (let k = 0; k < K; k++) {
    const s = k / (K - 1);
    const a = angle * Math.min(1, Math.max(0, (s - 0.2) / 0.6));
    const [ux, uy, uz] = axis, c = Math.cos(a), sn = Math.sin(a), C = 1 - c;
    const R = [c + ux * ux * C, ux * uy * C - uz * sn, ux * uz * C + uy * sn, uy * ux * C + uz * sn, c + uy * uy * C, uy * uz * C - ux * sn,
      uz * ux * C - uy * sn, uz * uy * C + ux * sn, c + uz * uz * C];
    const dz = lift * Math.sin(Math.PI * s);
    const f = Math.sin((Math.PI / 2) * Math.min(1, s * 1.5));
    const tgt = to ? [p0[0] + (to[0] - p0[0]) * f, p0[1] + (to[1] - p0[1]) * f, p0[2] + 0.15 * Math.min(1, s * 3)] : [p0[0], p0[1], p0[2] + dz];
    // T(x) = R (x - p0) + tgt
    const t = [0, 1, 2].map((i) => tgt[i] - (R[3 * i] * p0[0] + R[3 * i + 1] * p0[1] + R[3 * i + 2] * p0[2]));
    fits.push({ R, t } as RigidFit);
  }
  const poses = objectPoses(fits, pose(sim, object));
  const out = run(sim, object, poses, fits, check, check.type !== 'pour');
  sim.dispose();
  return out;
}
