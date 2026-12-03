// Quick numeric check of the SE(3) fit: recover a known rotation + translation, with 3 outliers.
import { build } from 'vite';
const out = await build({ logLevel: 'silent', build: { write: false, lib: { entry: 'src/playground/geometry/se3.ts', formats: ['es'], fileName: 'se3' } } });
const code = out[0].output[0].code;
const m = await import('data:text/javascript,' + encodeURIComponent(code));
const ang = 0.7, R = [Math.cos(ang), -Math.sin(ang), 0, Math.sin(ang), Math.cos(ang), 0, 0, 0, 1], t = [0.2, -0.1, 0.15];
const src = Array.from({ length: 16 }, (_, i) => [Math.sin(i) * 0.03, Math.cos(i * 1.7) * 0.03, (i % 4) * 0.01]);
const dst = src.map((p) => m.apply(R, t, p));
for (const i of [2, 7, 11]) dst[i] = [dst[i][0] + 0.05, dst[i][1], dst[i][2]];
const fit = m.ransacKabsch(src, dst);
const errR = Math.max(...fit.R.map((v, i) => Math.abs(v - R[i]))), errT = Math.max(...fit.t.map((v, i) => Math.abs(v - t[i])));
console.log(`inliers ${fit.inliers.length}/16  max|dR| ${errR.toExponential(2)}  max|dt| ${errT.toExponential(2)}  rms ${fit.rms.toExponential(2)}`);
if (errR > 1e-6 || errT > 1e-6 || fit.inliers.length !== 13) process.exit(1);
// Trajectory-level RANSAC (trackplan port): recover a rotating + translating motion with 3 corrupted trajectories.
const K = 32, tracksTrue = src.map((p) => Array.from({ length: K }, (_, k) => {
  const a = (0.8 * k) / (K - 1), Rk = [Math.cos(a), -Math.sin(a), 0, Math.sin(a), Math.cos(a), 0, 0, 0, 1];
  return m.apply(Rk, [0.3 * k / (K - 1), 0, 0.1 * Math.sin(Math.PI * k / (K - 1))], p);
}));
for (const i of [1, 5, 9]) tracksTrue[i] = tracksTrue[i].map((q, k) => [q[0], q[1] + 0.12 * k / (K - 1), q[2]]);
const tr = m.fitTrajectoryRansac(tracksTrue);
const last = tr.fits[K - 1], aEnd = 0.8;
const errEnd = Math.max(Math.abs(last.R[0] - Math.cos(aEnd)), Math.abs(last.R[3] - Math.sin(aEnd)), Math.abs(last.t[0] - 0.3));
console.log(`trajectory RANSAC: inliers ${tr.inliers.length}/16, end-pose error ${errEnd.toExponential(2)}`);
if (tr.inliers.length !== 13 || errEnd > 1e-6) process.exit(1);
