// Headless executor test: carry an object along a TEST arc (not an OCELOT prediction) and report tracking.
import loadMujoco from 'mujoco';
import type { MainModule } from 'mujoco';
import { MujocoSim } from '../src/playground/sim/MujocoSim';
import { planPickPlace, runExecution } from '../src/playground/exec/PickPlace';
import type { Pose, SceneConfig } from '../src/playground/data/types';

export async function run(config: SceneConfig, bytes: Uint8Array, object: string, target: number[]) {
  const mj = (await loadMujoco()) as MainModule;
  const sim = MujocoSim.fromBytes(mj, bytes, config);
  for (let i = 0; i < 500; i++) sim.advance(0.002); // settle
  const b = sim.id('body', object);
  const x = sim.data.xpos, q = sim.data.xquat;
  const p0 = [x[3 * b], x[3 * b + 1], x[3 * b + 2]];
  const poses: Pose[] = Array.from({ length: 32 }, (_, k) => {
    const s = k / 31;
    return { pos: [p0[0] + (target[0] - p0[0]) * s, p0[1] + (target[1] - p0[1]) * s, p0[2] + (target[2] - p0[2]) * s + 0.15 * Math.sin(Math.PI * s)],
      quat: [q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]] };
  });
  const plan = planPickPlace(sim, object, poses);
  if ('error' in plan) return { error: plan.error };
  let result: number[][] | null = null;
  const phases: string[] = [];
  runExecution(sim, plan, object, (l) => phases.push(l), (path) => (result = path));
  const steps = Math.ceil((plan.duration + 1) / 0.002);
  for (let i = 0; i < steps && !result; i++) sim.advance(0.002);
  const end = [x[3 * b], x[3 * b + 1], x[3 * b + 2]];
  // grasp diagnostics: finger joint positions at the end of the 'Grasp' segment are not recorded; report contacts now
  void 0;
  return { duration: plan.duration, phases: [...new Set(phases)], end, target, maxZ: Math.max(...(result ?? []).map((p) => p[2])) };
}
