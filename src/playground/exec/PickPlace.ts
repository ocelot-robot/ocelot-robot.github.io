/**
 * Simplified browser-side execution of an OCELOT object trajectory with the Franka Panda.
 *
 * NOT the paper's pipeline (GraspGen grasps + cuRobo planning + operational-space control). Here: a predefined
 * top-down grasp per object, damped least-squares IK, vertical approach/retreat, joint-space interpolation tracked by
 * the Panda's position actuators. The carried object follows the fitted object translation at every knot; the object
 * itself is moved only by MuJoCo contact physics.
 */
import type { MujocoSim } from '../sim/MujocoSim';
import type { Pose } from '../data/types';
import { PandaIK, topDown } from './ik';
import { apply, matMul3, type RigidFit } from '../geometry/se3';

/**
 * Objects the simplified executor can grasp top-down. tcpZ: grasp height. Optional object-frame grasp: `local` is the
 * grasp point's (x, y) offset in the object frame, `close` the finger-closing direction (object-frame angle) and `sym`
 * the grasp's symmetry period (the wrist yaw nearest home among close + 90deg + k * sym is used).
 */
interface Grasp { tcpZ: (pose: Pose) => number; yawFromObject: boolean; local?: [number, number]; close?: number; sym?: number }
const GRASPABLE: Record<string, Grasp> = {
  apple: { tcpZ: (p) => p.pos[2], yawFromObject: false },
  orange: { tcpZ: (p) => p.pos[2], yawFromObject: false },
  pink_block: { tcpZ: (p) => p.pos[2] + 0.004, yawFromObject: true },
  green_block: { tcpZ: (p) => p.pos[2] + 0.004, yawFromObject: true },
  // YCB banana: across its middle (long axis = object y).
  banana: { tcpZ: (p) => p.pos[2] + 0.002, yawFromObject: true, local: [0.008, 0], close: 0, sym: Math.PI },
  // GSO mug: pinch the rim wall on the side (body axis at x = -0.017, radius ~0.062, rim at z = 0.095; handle at +x).
  blue_cup: { tcpZ: (p) => p.pos[2] + 0.078, yawFromObject: true, local: [-0.017, 0.058], close: Math.PI / 2, sym: Math.PI },
  // Blue box: pinch the +x short wall (x = 0.087, wall top at z = 0.07).
  blue_box: { tcpZ: (p) => p.pos[2] + 0.052, yawFromObject: true, local: [0.087, 0], close: 0, sym: Math.PI },
};

export const canExecute = (object: string) => object in GRASPABLE;

interface Segment {
  label: string;
  q: number[];
  grip: number; // gripper actuator: 255 open, 0 closed
  dur: number;
}

export interface Execution {
  segments: Segment[];
  duration: number;
}

const OPEN = 255, CLOSED = 0;

function yawOf(q: Pose['quat']): number {
  const [w, x, y, z] = q;
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

/** Plan joint-space segments that make the grasped object follow `poses` (object poses per knot). */
/** Plan a pick and a carry in which the gripper follows T_k * G for the object motion `motion` (per-knot rigid
 *  transforms of the object relative to knot 0), i.e. the runtime's default 'forecast' carry orientation. */
export function planPickPlace(sim: MujocoSim, object: string, poses: Pose[], opts: { place?: boolean; motion?: RigidFit[] } = {}): Execution | { error: string } {
  const g = GRASPABLE[object];
  if (!g) return { error: `The browser executor has no grasp for the ${object.replace('_', ' ')}.` };
  const joints = sim.config.robot.joints.slice(0, 7);
  const home = sim.config.robot.home.slice(0, 7);
  const ik = new PandaIK(sim.mj, sim.model, joints);
  try {
    // Wrist yaw: the hand's yaw at home, or the block's face direction nearest to it (avoids wrist wraps).
    const homeR = ik.fk(home).R;
    const homeYaw = Math.atan2(homeR[3], homeR[0]);
    let yaw = homeYaw;
    const objYaw = yawOf(poses[0].quat);
    if (g.yawFromObject) {
      // Hand y (the finger-closing axis) is at hand yaw - 90deg.
      const base = g.close !== undefined ? objYaw + g.close + Math.PI / 2 : objYaw;
      const sym = g.sym ?? Math.PI / 2;
      const cands = [0, 1, 2, 3].map((k) => base + k * sym);
      const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
      yaw = cands.reduce((b, c) => (Math.abs(wrap(c - homeYaw)) < Math.abs(wrap(b - homeYaw)) ? c : b));
    }
    const R = topDown(yaw);
    const p0 = poses[0].pos;
    const [lx, ly] = g.local ?? [0, 0];
    const c0 = Math.cos(objYaw), s0 = Math.sin(objYaw);
    const grasp = [p0[0] + c0 * lx - s0 * ly, p0[1] + s0 * lx + c0 * ly, g.tcpZ(poses[0])];
    const offset = [grasp[0] - p0[0], grasp[1] - p0[1], grasp[2] - p0[2]];
    const above = (p: number[], dz: number) => [p[0], p[1], p[2] + dz];

    const segs: Segment[] = [];
    let q = home;
    // Hand orientation for reach(): the grasp orientation until the carry, then the carry's last orientation, so
    // placing / retreating keeps whatever rotation the object was given.
    let Rcur = R;
    const reach = (label: string, target: number[], grip: number, dur: number) => {
      const r = ik.solve(target, Rcur, q);
      if (r.posErr > 0.01) throw new Error(`${label}: target out of reach (${(r.posErr * 100).toFixed(1)} cm IK error)`);
      q = r.q;
      segs.push({ label, q, grip, dur });
    };
    reach('Approach', above(grasp, 0.12), OPEN, 1.6);
    reach('Approach', grasp, OPEN, 1.0);
    segs.push({ label: 'Grasp', q, grip: CLOSED, dur: 0.8 });
    const K = poses.length;
    for (let k = 1; k < K; k++) {
      if (opts.motion) {
        const { R: Rk, t: tk } = opts.motion[k];
        const tcp = apply(Rk, tk, grasp as [number, number, number]);
        Rcur = matMul3(Rk, R);
        const r = ik.solve(tcp, Rcur, q);
        if (r.posErr > 0.01) throw new Error(`Follow predicted object motion: target out of reach (${(r.posErr * 100).toFixed(1)} cm IK error)`);
        q = r.q;
        segs.push({ label: 'Follow predicted object motion', q, grip: CLOSED, dur: 3.6 / (K - 1) });
      } else {
        const p = poses[k].pos;
        const t = [p[0] + offset[0], p[1] + offset[1], Math.max(p[2] + offset[2], grasp[2])];
        reach('Follow predicted object motion', t, CLOSED, 3.6 / (K - 1));
      }
    }
    // Execution-side choice (not part of the prediction): lower the object a little before opening, so it is not
    // dropped from the predicted carry height (cf. the real-robot runtime's optional endpoint correction).
    if (opts.place ?? true) {
      const end = ik.fk(q).p;
      reach('Place', [end[0], end[1], Math.max(end[2] - 0.06, grasp[2] + 0.04)], CLOSED, 0.8);
    }
    segs.push({ label: 'Release', q, grip: OPEN, dur: 0.7 });
    const last = ik.fk(q).p;
    reach('Retreat', above(last, 0.1), OPEN, 0.8);
    segs.push({ label: 'Return home', q: home, grip: OPEN, dur: 1.6 });
    return { segments: segs, duration: segs.reduce((s, x) => s + x.dur, 0) };
  } catch (e) {
    return { error: (e as Error).message };
  } finally {
    ik.dispose();
  }
}

/** A controller for MujocoSim that tracks the plan; records the object's achieved path. */
export function runExecution(
  sim: MujocoSim,
  exec: Execution,
  object: string,
  onPhase: (label: string) => void,
  onDone: (path: number[][]) => void,
): () => void {
  const qadr = sim.config.robot.joints.slice(0, 7).map((j) => sim.model.jnt_qposadr[sim.id('joint', j)]);
  const body = sim.id('body', object);
  const ctrl = sim.data.ctrl as Float64Array;
  const qpos = sim.data.qpos as Float64Array;
  const start = qadr.map((a) => qpos[a]);
  const t0 = sim.time;
  const path: number[][] = [];
  let lastSample = -1, phase = '', done = false;
  const smooth = (u: number) => u * u * (3 - 2 * u);
  const stop = () => (sim.controller = null);
  sim.controller = () => {
    const t = sim.time - t0;
    let acc = 0, prev = start, i = 0;
    for (; i < exec.segments.length - 1 && t > acc + exec.segments[i].dur; i++) {
      acc += exec.segments[i].dur;
      prev = exec.segments[i].q;
    }
    const s = exec.segments[i];
    const u = smooth(Math.min(Math.max((t - acc) / s.dur, 0), 1));
    for (let k = 0; k < 7; k++) ctrl[k] = prev[k] + (s.q[k] - prev[k]) * u;
    ctrl[7] = s.grip;
    if (s.label !== phase) onPhase((phase = s.label));
    if (t - lastSample >= 0.04) {
      lastSample = t;
      const x = sim.data.xpos as Float64Array;
      path.push([x[3 * body], x[3 * body + 1], x[3 * body + 2]]);
    }
    if (!done && t > exec.duration + 0.4) {
      done = true;
      stop();
      onDone(path);
    }
  };
  return stop;
}
