/**
 * Simulate a planned execution with MuJoCo (in the browser, ahead of display) and record every frame, so the
 * cinematic playback, slow motion and timeline scrubbing replay exactly what the physics produced.
 */
import type { MujocoSim } from '../sim/MujocoSim';
import { runExecution, type Execution } from './PickPlace';

export interface Recording {
  fps: number;
  qpos: Float64Array[];
  /** Plan segment index at each frame (to label phases and map carry frames to prediction knots). */
  seg: number[];
  /** Object position at each frame. */
  objPath: number[][];
  /** Object orientation (w, x, y, z) at each frame. */
  objQuat: number[][];
  final: number[];
}

export function recordExecution(sim: MujocoSim, plan: Execution, object: string, fps = 60): Recording {
  const body = sim.id('body', object);
  const qpos = sim.data.qpos as Float64Array;
  const xpos = sim.data.xpos as Float64Array;
  const xquat = sim.data.xquat as Float64Array;
  const starts: number[] = [];
  plan.segments.reduce((acc, s) => (starts.push(acc), acc + s.dur), 0);
  const segAt = (t: number) => {
    let i = 0;
    while (i < starts.length - 1 && t >= starts[i + 1]) i++;
    return i;
  };
  const rec: Recording = { fps, qpos: [], seg: [], objPath: [], objQuat: [], final: [] };
  let done = false;
  const t0 = sim.time;
  runExecution(sim, plan, object, () => {}, () => (done = true));
  const h = sim.model.opt.timestep;
  let next = 0;
  const wasPaused = sim.paused;
  sim.paused = false;
  for (let i = 0; i < (plan.duration + 3) / h; i++) {
    const t = sim.time - t0;
    if (t >= next) {
      next += 1 / fps;
      rec.qpos.push(qpos.slice());
      rec.seg.push(segAt(t));
      rec.objPath.push([xpos[3 * body], xpos[3 * body + 1], xpos[3 * body + 2]]);
      rec.objQuat.push([xquat[4 * body], xquat[4 * body + 1], xquat[4 * body + 2], xquat[4 * body + 3]]);
    }
    if (done && t > plan.duration + 0.9) break; // ~0.5 s after the controller finishes: let the object settle
    sim.advance(h);
  }
  sim.controller = null;
  sim.paused = wasPaused;
  rec.final = rec.objPath[rec.objPath.length - 1];
  return rec;
}
