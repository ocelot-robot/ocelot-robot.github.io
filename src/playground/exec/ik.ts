/**
 * Damped least-squares inverse kinematics for the Panda's tool centre point (between the fingertips), solved on a
 * scratch MjData so the live simulation is untouched.
 */
import type { MainModule, MjData, MjModel } from 'mujoco';

export const TCP_OFFSET = 0.1034; // hand frame -> fingertip centre along hand z (Franka hand)

export interface IkResult {
  q: number[];
  posErr: number;
  rotErr: number;
}

function solve6(A: number[][], b: number[]): number[] {
  const n = 6;
  const M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}

export class PandaIK {
  private data: MjData;
  private jacp: { GetView(): Float64Array; delete(): void };
  private jacr: { GetView(): Float64Array; delete(): void };
  private qadr: number[];
  private dadr: number[];
  private range: [number, number][];
  readonly hand: number;

  constructor(private mj: MainModule, private model: MjModel, joints: string[]) {
    this.data = new mj.MjData(model);
    this.jacp = new mj.DoubleBuffer(3 * model.nv);
    this.jacr = new mj.DoubleBuffer(3 * model.nv);
    const jid = (n: string) => mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT.value, n);
    this.qadr = joints.map((j) => model.jnt_qposadr[jid(j)]);
    this.dadr = joints.map((j) => model.jnt_dofadr[jid(j)]);
    this.range = joints.map((j) => [model.jnt_range[2 * jid(j)], model.jnt_range[2 * jid(j) + 1]]);
    this.hand = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, 'hand');
  }

  /** TCP position and hand rotation (row-major) for arm joints q. */
  fk(q: number[]): { p: number[]; R: number[] } {
    const qpos = this.data.qpos as Float64Array;
    this.qadr.forEach((a, i) => (qpos[a] = q[i]));
    this.mj.mj_kinematics(this.model, this.data);
    const h = this.hand;
    const R = Array.from((this.data.xmat as Float64Array).subarray(9 * h, 9 * h + 9));
    const x = (this.data.xpos as Float64Array).subarray(3 * h, 3 * h + 3);
    return { p: [x[0] + R[2] * TCP_OFFSET, x[1] + R[5] * TCP_OFFSET, x[2] + R[8] * TCP_OFFSET], R };
  }

  solve(target: number[], Rd: number[], q0: number[], iters = 200): IkResult {
    const q = q0.slice();
    const nv = this.model.nv;
    let posErr = Infinity, rotErr = Infinity;
    for (let it = 0; it < iters; it++) {
      const { p, R } = this.fk(q);
      const ep = [target[0] - p[0], target[1] - p[1], target[2] - p[2]];
      // Rotation error 0.5 * sum_i (R e_i) x (Rd e_i).
      const er = [0, 0, 0];
      for (let c = 0; c < 3; c++) {
        const a = [R[c], R[3 + c], R[6 + c]], b = [Rd[c], Rd[3 + c], Rd[6 + c]];
        er[0] += 0.5 * (a[1] * b[2] - a[2] * b[1]);
        er[1] += 0.5 * (a[2] * b[0] - a[0] * b[2]);
        er[2] += 0.5 * (a[0] * b[1] - a[1] * b[0]);
      }
      posErr = Math.hypot(...ep);
      rotErr = Math.hypot(...er);
      if (posErr < 5e-4 && rotErr < 5e-3) break;
      this.mj.mj_comPos(this.model, this.data);
      this.mj.mj_jac(this.model, this.data, this.jacp, this.jacr, p, this.hand);
      const JP = this.jacp.GetView(), JR = this.jacr.GetView();
      const J = [0, 1, 2].map((r) => this.dadr.map((d) => JP[r * nv + d]))
        .concat([0, 1, 2].map((r) => this.dadr.map((d) => JR[r * nv + d])));
      const e = [...ep, ...er];
      const lam2 = 0.02;
      const A = J.map((ri) => J.map((rj) => ri.reduce((s, v, k) => s + v * rj[k], 0)));
      for (let i = 0; i < 6; i++) A[i][i] += lam2;
      const y = solve6(A, e);
      let dq = this.dadr.map((_, k) => J.reduce((s, row, r) => s + row[k] * y[r], 0));
      const mx = Math.max(...dq.map(Math.abs));
      if (mx > 0.25) dq = dq.map((v) => (v * 0.25) / mx);
      for (let k = 0; k < q.length; k++) q[k] = Math.min(Math.max(q[k] + dq[k], this.range[k][0] + 1e-3), this.range[k][1] - 1e-3);
    }
    return { q, posErr, rotErr };
  }

  dispose(): void {
    this.jacp.delete();
    this.jacr.delete();
    this.data.delete();
  }
}

/** Top-down hand rotation (hand z = world -z) with the fingers closing along (sin yaw, -cos yaw, 0). Row-major. */
export function topDown(yaw: number): number[] {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  // columns: x_h = (c, s, 0), y_h = (s, -c, 0), z_h = (0, 0, -1)
  return [c, s, 0, s, -c, 0, 0, 0, -1];
}
