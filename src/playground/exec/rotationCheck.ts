/**
 * Success checks for the rotation tasks (unlisted lab page), evaluated on the physics recording of the object.
 * Shared by the page and the headless evaluator so both judge a run identically.
 */
export type RotationCheck =
  | { type: 'yaw'; deg: number; tol: number; period?: number } // turn in place by `deg` (mod `period`), +/- tol
  | { type: 'face'; dir: 'robot' | 'away' } // rotate so the object's +x (mug handle) points at / away from the robot
  | { type: 'pour'; target: string; minTilt: number; radius: number }; // tilt >= minTilt while over the target

type Q = number[]; // [w, x, y, z]
const cross = (a: number[], b: number[]) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
/** Rotate v by unit quaternion q: v + w t + u x t, with t = 2 u x v. */
const rot = (q: Q, v: number[]) => {
  const u = [q[1], q[2], q[3]];
  const t = cross(u, v).map((c) => 2 * c);
  const ut = cross(u, t);
  return [0, 1, 2].map((i) => v[i] + q[0] * t[i] + ut[i]);
};
const deg = (r: number) => (r * 180) / Math.PI;
const yawOf = (q: Q) => { const v = rot(q, [1, 0, 0]); return Math.atan2(v[1], v[0]); };
const tiltOf = (q: Q) => deg(Math.acos(Math.max(-1, Math.min(1, rot(q, [0, 0, 1])[2]))));
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

export interface RotationResult { ok: boolean; text: string }

/** path/quats: the object's recorded positions and orientations; objects: scene poses (for the pour target). */
export function checkRotation(check: RotationCheck, path: number[][], quats: Q[], objects: Record<string, { pos: number[] }>): RotationResult {
  const q0 = quats[0], q1 = quats[quats.length - 1];
  const p0 = path[0], p1 = path[path.length - 1];
  const moved = Math.hypot(p1[0] - p0[0], p1[1] - p0[1]);
  const upright = tiltOf(q1) < 25;
  if (check.type === 'yaw') {
    const d = Math.abs(deg(wrap(yawOf(q1) - yawOf(q0))));
    const period = check.period ?? 360;
    const m = d % period, err = Math.min(Math.abs(m - check.deg), Math.abs(m - check.deg + period), Math.abs(m - check.deg - period));
    const ok = err <= check.tol && upright && moved < 0.1;
    return { ok, text: `turned ${d.toFixed(0)}°${upright ? '' : ', tipped over'}${moved >= 0.1 ? `, moved ${(moved * 100).toFixed(0)} cm` : ''}` };
  }
  if (check.type === 'face') {
    const h = rot(q1, [1, 0, 0]);
    const toRobot = [-p1[0], -p1[1]];
    const want = check.dir === 'robot' ? toRobot : [-toRobot[0], -toRobot[1]];
    const err = Math.abs(deg(wrap(Math.atan2(h[1], h[0]) - Math.atan2(want[1], want[0]))));
    const ok = err <= 45 && upright;
    return { ok, text: `handle ${err.toFixed(0)}° from ${check.dir === 'robot' ? 'the robot' : 'away from the robot'}${upright ? '' : ', tipped over'}` };
  }
  const t = objects[check.target].pos;
  let best = 0;
  for (let i = 0; i < path.length; i++) {
    if (Math.hypot(path[i][0] - t[0], path[i][1] - t[1]) <= check.radius) best = Math.max(best, tiltOf(quats[i]));
  }
  return { ok: best >= check.minTilt, text: `tilted ${best.toFixed(0)}° over the ${check.target === 'black_bowl' ? 'patterned bowl' : check.target.replace('_', ' ')}` };
}
