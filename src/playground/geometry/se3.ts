/**
 * Rigid (SE(3)) object motion from OCELOT's point tracks.
 *
 * Browser re-implementation of the paper's step "fit T^k = argmin_T sum_i ||T a_i - x_i^k||^2 with Kabsch inside
 * RANSAC" (1 cm inlier threshold, 100 hypotheses). The least-squares rotation is solved with Horn's closed-form
 * quaternion method (equivalent to SVD-based Kabsch, no SVD needed). Each knot is fitted independently against the
 * knot-0 points.
 */
import type { Pose, Quat, Vec3 } from '../data/types';

export interface RigidFit {
  /** World-frame transform taking knot-0 points to knot-k points: x = R a + t. */
  R: number[]; // row-major 3x3
  t: Vec3;
  inliers: number[];
  rms: number; // RMS residual over inliers, metres
}

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];

function centroid(ps: Vec3[]): Vec3 {
  const c: Vec3 = [0, 0, 0];
  for (const p of ps) for (let i = 0; i < 3; i++) c[i] += p[i] / ps.length;
  return c;
}

/** Eigenvector of the largest eigenvalue of a symmetric 4x4 matrix (cyclic Jacobi). */
function topEigenvector4(A: number[][]): number[] {
  const a = A.map((r) => r.slice());
  const V = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  for (let sweep = 0; sweep < 50; sweep++) {
    let off = 0;
    for (let p = 0; p < 4; p++) for (let q = p + 1; q < 4; q++) off += a[p][q] ** 2;
    if (off < 1e-20) break;
    for (let p = 0; p < 4; p++) {
      for (let q = p + 1; q < 4; q++) {
        if (Math.abs(a[p][q]) < 1e-15) continue;
        const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1);
        const s = t * c;
        for (let k = 0; k < 4; k++) {
          const akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (let k = 0; k < 4; k++) {
          const apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
        for (let k = 0; k < 4; k++) {
          const vkp = V[k][p], vkq = V[k][q];
          V[k][p] = c * vkp - s * vkq;
          V[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }
  let best = 0;
  for (let i = 1; i < 4; i++) if (a[i][i] > a[best][best]) best = i;
  return [V[0][best], V[1][best], V[2][best], V[3][best]];
}

export function quatToMat([w, x, y, z]: Quat): number[] {
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}

export function matToQuat(R: number[]): Quat {
  const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = R;
  const tr = m00 + m11 + m22;
  let q: Quat;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q = [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s];
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    q = [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s];
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    q = [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s];
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    q = [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s];
  }
  const n = Math.hypot(...q);
  return q.map((v) => v / n) as Quat;
}

export const apply = (R: number[], t: Vec3, p: Vec3): Vec3 => [
  R[0] * p[0] + R[1] * p[1] + R[2] * p[2] + t[0],
  R[3] * p[0] + R[4] * p[1] + R[5] * p[2] + t[1],
  R[6] * p[0] + R[7] * p[1] + R[8] * p[2] + t[2],
];

/** Least-squares rigid transform taking src[i] to dst[i] (Horn 1987). */
export function kabsch(src: Vec3[], dst: Vec3[]): { R: number[]; t: Vec3 } {
  const cs = centroid(src);
  const cd = centroid(dst);
  const S = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < src.length; i++) {
    const a = sub(src[i], cs);
    const b = sub(dst[i], cd);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) S[r][c] += a[r] * b[c];
  }
  const [[Sxx, Sxy, Sxz], [Syx, Syy, Syz], [Szx, Szy, Szz]] = S;
  const N = [
    [Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx],
    [Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz],
    [Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy],
    [Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz],
  ];
  const q = topEigenvector4(N) as Quat;
  const R = quatToMat(q);
  const Rc = apply(R, [0, 0, 0], cs);
  return { R, t: [cd[0] - Rc[0], cd[1] - Rc[1], cd[2] - Rc[2]] };
}

/** Deterministic PRNG so the fit (and the page) is reproducible. */
function mulberry32(seed: number) {
  return () => {
    seed |= 0;
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function ransacKabsch(src: Vec3[], dst: Vec3[], threshold = 0.01, hypotheses = 100, seed = 0): RigidFit {
  const n = src.length;
  const rand = mulberry32(seed);
  const residual = (R: number[], t: Vec3, i: number) => {
    const p = apply(R, t, src[i]);
    return Math.hypot(p[0] - dst[i][0], p[1] - dst[i][1], p[2] - dst[i][2]);
  };
  let best: number[] = [];
  for (let h = 0; h < hypotheses && n >= 3; h++) {
    const idx = new Set<number>();
    while (idx.size < 3) idx.add(Math.floor(rand() * n));
    const s = [...idx];
    const { R, t } = kabsch(s.map((i) => src[i]), s.map((i) => dst[i]));
    const inl = [];
    for (let i = 0; i < n; i++) if (residual(R, t, i) < threshold) inl.push(i);
    if (inl.length > best.length) best = inl;
  }
  if (best.length < 3) best = [...Array(n).keys()];
  const { R, t } = kabsch(best.map((i) => src[i]), best.map((i) => dst[i]));
  const rms = Math.sqrt(best.reduce((acc, i) => acc + residual(R, t, i) ** 2, 0) / best.length);
  return { R, t, inliers: best, rms };
}

/** Per-knot rigid fits of world-frame tracks (points[p][k]) against knot 0. */
export function fitTrajectory(points: Vec3[][]): RigidFit[] {
  const K = points[0].length;
  const src = points.map((tr) => tr[0]);
  return Array.from({ length: K }, (_, k) => ransacKabsch(src, points.map((tr) => tr[k]), 0.01, 100, k));
}

/** Object pose at each knot: T_k applied to the object's initial world pose. */
export function objectPoses(fits: RigidFit[], initial: Pose): Pose[] {
  const R0 = quatToMat(initial.quat);
  return fits.map(({ R, t }) => {
    const Rk = [0, 1, 2].flatMap((r) => [0, 1, 2].map((c) => R[3 * r] * R0[c] + R[3 * r + 1] * R0[3 + c] + R[3 * r + 2] * R0[6 + c]));
    return { pos: apply(R, t, initial.pos), quat: matToQuat(Rk) };
  });
}

/**
 * Translation-only object poses for execution: the object follows the fitted motion of the predicted points'
 * centroid (R_k c + t_k), keeping its initial orientation. Unlike applying the full fit to the object's origin, this
 * is insensitive to noisy fitted rotations when the points sit on one side of the object.
 */
export function translationPoses(fits: RigidFit[], points: Vec3[][], initial: Pose): Pose[] {
  const c = centroid(points.map((tr) => tr[0]));
  return fits.map(({ R, t }) => {
    const ck = apply(R, t, c);
    return { pos: [initial.pos[0] + ck[0] - c[0], initial.pos[1] + ck[1] - c[1], initial.pos[2] + ck[2] - c[2]], quat: initial.quat };
  });
}

/**
 * Port of trackplan `traceplan.rigid_fit.fit_pose_trajectory_ransac` (used by the real-robot runtime's
 * carry_motion.fit_motion): each RANSAC hypothesis takes 3 complete trajectories and fits a Kabsch transform at every
 * knot; every trajectory is scored by its RMS error over time; the pose sequence is refit on all inlier trajectories.
 * The runtime calls it with threshold 0.03 m and 100 hypotheses.
 */
export function fitTrajectoryRansac(points: Vec3[][], threshold = 0.03, hypotheses = 100, seed = 0): { fits: RigidFit[]; inliers: number[] } {
  const N = points.length, K = points[0].length;
  const pts0 = points.map((tr) => tr[0]);
  const poseSeq = (idx: number[]) =>
    Array.from({ length: K }, (_, k) => kabsch(idx.map((i) => pts0[i]), idx.map((i) => points[i][k])));
  const trajRms = (seq: { R: number[]; t: Vec3 }[]) =>
    points.map((tr, i) => {
      let s = 0;
      for (let k = 0; k < K; k++) {
        const p = apply(seq[k].R, seq[k].t, pts0[i]);
        s += (p[0] - tr[k][0]) ** 2 + (p[1] - tr[k][1]) ** 2 + (p[2] - tr[k][2]) ** 2;
      }
      return Math.sqrt(s / K);
    });
  const rand = mulberry32(seed);
  let best: number[] = [];
  for (let h = 0; h < hypotheses; h++) {
    const idx = new Set<number>();
    while (idx.size < 3) idx.add(Math.floor(rand() * N));
    const errs = trajRms(poseSeq([...idx]));
    const inl = errs.map((e, i) => (e < threshold ? i : -1)).filter((i) => i >= 0);
    if (inl.length > best.length) best = inl;
  }
  if (best.length < 3) best = [...Array(N).keys()];
  const seq = poseSeq(best);
  const errs = trajRms(seq);
  const inliers = errs.map((e, i) => (e < threshold ? i : -1)).filter((i) => i >= 0);
  const fits = seq.map(({ R, t }, k) => {
    const res = inliers.map((i) => {
      const p = apply(R, t, pts0[i]);
      return (p[0] - points[i][k][0]) ** 2 + (p[1] - points[i][k][1]) ** 2 + (p[2] - points[i][k][2]) ** 2;
    });
    return { R, t, inliers, rms: Math.sqrt(res.reduce((a, b) => a + b, 0) / Math.max(res.length, 1)) };
  });
  // The runtime pins knot 0 to identity (poses[0] = eye(4)).
  fits[0] = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0], inliers, rms: fits[0].rms };
  return { fits, inliers };
}

export const matMul3 = (A: number[], B: number[]): number[] =>
  [0, 1, 2].flatMap((r) => [0, 1, 2].map((c) => A[3 * r] * B[c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c]));
