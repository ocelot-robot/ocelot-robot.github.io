/**
 * Endpoint depth correction, ported from the real-robot runtime (vlp-franka-trackplan eval/franka/live/endpoint_snap.py,
 * `--fix-endpoint-depth`, default margin 1 cm). An execution-side correction applied on top of OCELOT's prediction.
 *
 * Keeps the fitted rotation; slides the fitted object centre along its own camera ray, by a scale that ramps linearly
 * from 1 at knot 0 to `s` at the last knot, choosing `s` in [0.8, 1.2] (bisection) so that the object's bottom
 * (5th-percentile height of its points) ends `margin` above the destination surface. The surface height is the median
 * height of the depth around each forecast end pixel (7x7 patch, carried object excluded); here "depth" is a MuJoCo
 * ray cast through the observation camera, the browser's stand-in for measured depth.
 */
import type { MujocoSim } from '../sim/MujocoSim';
import type { Pose, Prediction, Vec3 } from '../data/types';
import type { RigidFit } from '../geometry/se3';
import { apply } from '../geometry/se3';

export interface SnapInfo {
  surface: number;
  endPixels: number;
  scale: number;
  gapBefore: number; // object bottom above the surface, before correction (m)
  gapAfter: number;
  endShift: number; // centre shift at the last knot (m)
}

const pct = (xs: number[], p: number) => {
  const s = xs.slice().sort((a, b) => a - b);
  const i = (p / 100) * (s.length - 1);
  const lo = Math.floor(i), hi = Math.ceil(i);
  return s[lo] + (s[hi] - s[lo]) * (i - lo);
};
const median = (xs: number[]) => pct(xs, 50);

/** World-frame points on the object's geoms (sphere/box/mesh), in the current simulation state. */
export function objectPoints(sim: MujocoSim, object: string): Vec3[] {
  const { mj, model, data } = sim;
  const b = sim.id('body', object);
  const G = mj.mjtGeom;
  const pts: Vec3[] = [];
  const xpos = data.geom_xpos as Float64Array, xmat = data.geom_xmat as Float64Array;
  for (let g = 0; g < model.ngeom; g++) {
    if (model.geom_bodyid[g] !== b) continue;
    const R = Array.from(xmat.subarray(9 * g, 9 * g + 9));
    const t = Array.from(xpos.subarray(3 * g, 3 * g + 3)) as Vec3;
    const s = model.geom_size.subarray(3 * g, 3 * g + 3);
    const local: Vec3[] = [];
    const type = model.geom_type[g];
    if (type === G.mjGEOM_SPHERE.value) {
      for (let i = 0; i < 200; i++) {
        const z = 1 - (2 * (i + 0.5)) / 200, r = Math.sqrt(1 - z * z), ph = i * 2.39996;
        local.push([s[0] * r * Math.cos(ph), s[0] * r * Math.sin(ph), s[0] * z]);
      }
    } else if (type === G.mjGEOM_BOX.value) {
      for (const x of [-1, 0, 1]) for (const y of [-1, 0, 1]) for (const z of [-1, 0, 1]) local.push([x * s[0], y * s[1], z * s[2]]);
    } else if (type === G.mjGEOM_MESH.value) {
      const m = model.geom_dataid[g];
      const va = model.mesh_vertadr[m], vn = model.mesh_vertnum[m];
      const step = Math.max(1, Math.floor(vn / 60));
      for (let v = 0; v < vn; v += step) local.push(Array.from(model.mesh_vert.subarray(3 * (va + v), 3 * (va + v) + 3)) as Vec3);
    } else if (type === G.mjGEOM_CYLINDER.value) {
      for (let i = 0; i < 24; i++) for (const z of [-1, 1]) local.push([s[0] * Math.cos(i / 3.82), s[0] * Math.sin(i / 3.82), z * s[1]]);
    }
    for (const p of local) pts.push(apply(R, t, p));
  }
  return pts;
}

export function snapEndpoint(
  sim: MujocoSim,
  pred: Prediction,
  world: Vec3[][],
  fits: RigidFit[],
  poses: Pose[],
  object: string,
  margin = 0.01,
): { poses: Pose[]; fits: RigidFit[]; info: SnapInfo } | { error: string } {
  const { mj, model, data } = sim;
  const cam = pred.camera;
  const T = cam.T_world_cam;
  const C: Vec3 = [T[3], T[7], T[11]];
  const [fx, , cx, , fy, cy] = cam.K;
  const objPts = objectPoints(sim, object);
  const body = sim.id('body', object);
  const c0: Vec3 = [0, 1, 2].map((i) => objPts.reduce((a, p) => a + p[i], 0) / objPts.length) as Vec3;

  // Destination surface from rays through the forecast end pixels (OCELOT's last knot, camera frame).
  const geomid = new mj.IntBuffer(1);
  const normal = new mj.DoubleBuffer(3);
  const groups = [1, 1, 1, 1, 0, 0];
  const perPoint: number[] = [];
  for (const tr of pred.points) {
    const [x, y, z] = tr[tr.length - 1];
    const u0 = Math.round((fx * x) / z + cx), v0 = Math.round((fy * y) / z + cy);
    const hs: number[] = [];
    for (let v = v0 - 3; v <= v0 + 3; v++) {
      for (let u = u0 - 3; u <= u0 + 3; u++) {
        if (u < 0 || v < 0 || u >= cam.width || v >= cam.height) continue;
        const d = [(u - cx) / fx, (v - cy) / fy, 1];
        const dir: Vec3 = [0, 1, 2].map((r) => T[4 * r] * d[0] + T[4 * r + 1] * d[1] + T[4 * r + 2] * d[2]) as Vec3;
        const n = Math.hypot(...dir);
        const unit = dir.map((q) => q / n);
        const dist = mj.mj_ray(model, data, C, unit, groups, 1, body, geomid, normal);
        if (dist > 0) hs.push(C[2] + unit[2] * dist); // table plane n = +z, c = 0
      }
    }
    if (hs.length >= 5) perPoint.push(median(hs));
  }
  geomid.delete();
  normal.delete();
  if (perPoint.length < 4)
    return { error: `only ${perPoint.length} forecast end pixels see a destination surface (need 4)` };
  const surface = median(perPoint);
  const target = surface + margin;

  const K = poses.length;
  const centers = fits.map((f) => apply(f.R, f.t, c0));
  const centersAt = (s: number) =>
    centers.map((c, k) => {
      const a = 1 + ((s - 1) * k) / (K - 1);
      return [C[0] + a * (c[0] - C[0]), C[1] + a * (c[1] - C[1]), C[2] + a * (c[2] - C[2])] as Vec3;
    });
  const Re = fits[K - 1].R;
  const rotatedEnd = objPts.map((p) => apply(Re, [0, 0, 0], [p[0] - c0[0], p[1] - c0[1], p[2] - c0[2]]));
  const bottom = (s: number) => {
    const ce = centersAt(s)[K - 1];
    return pct(rotatedEnd.map((p) => p[2] + ce[2]), 5);
  };
  let lo = 0.8, hi = 1.2;
  let fLo = bottom(lo) - target;
  const fHi = bottom(hi) - target;
  if (!Number.isFinite(fLo) || !Number.isFinite(fHi) || fLo * fHi > 0)
    return { error: `no along-ray scale in [0.8, 1.2] puts the object on the destination surface (surface ${surface.toFixed(3)} m)` };
  for (let i = 0; i < 30; i++) {
    const mid = 0.5 * (lo + hi), fMid = bottom(mid) - target;
    if (fMid > 0 === fLo > 0) [lo, fLo] = [mid, fMid];
    else hi = mid;
  }
  const scale = 0.5 * (lo + hi);
  const after = centersAt(scale);
  const out = poses.map((p, k) => ({
    pos: [p.pos[0] + after[k][0] - centers[k][0], p.pos[1] + after[k][1] - centers[k][1], p.pos[2] + after[k][2] - centers[k][2]] as Vec3,
    quat: p.quat,
  }));
  const shifted = fits.map((f, k) => ({ ...f, t: [f.t[0] + after[k][0] - centers[k][0], f.t[1] + after[k][1] - centers[k][1], f.t[2] + after[k][2] - centers[k][2]] as Vec3 }));
  return {
    poses: out,
    fits: shifted,
    info: {
      surface, endPixels: perPoint.length, scale, gapBefore: bottom(1) - surface, gapAfter: bottom(scale) - surface,
      endShift: Math.hypot(...[0, 1, 2].map((i) => after[K - 1][i] - centers[K - 1][i])),
    },
  };
}
