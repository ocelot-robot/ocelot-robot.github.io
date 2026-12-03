import type { Prediction, Vec3 } from './types';

export interface PredictionIndex {
  sceneId: string;
  predictions: { instruction: string; file: string }[];
}

export async function loadPredictionIndex(base: URL, sceneId: string): Promise<PredictionIndex | null> {
  const r = await fetch(new URL(`predictions/${sceneId}/index.json`, base));
  return r.ok ? r.json() : null;
}

export async function loadPrediction(base: URL, sceneId: string, file: string): Promise<Prediction> {
  const p: Prediction = await fetch(new URL(`predictions/${sceneId}/${file}`, base)).then((r) => r.json());
  if (p.format !== 'ocelot-prediction/1') throw new Error(`Unsupported prediction format ${p.format}`);
  return p;
}

/** Prediction points in the world frame: points[p][k] = xyz. */
export function pointsInWorld(p: Prediction): Vec3[][] {
  if (p.frame === 'world') return p.points;
  const T = p.camera.T_world_cam; // row-major 4x4, OpenCV camera axes
  return p.points.map((track) =>
    track.map(([x, y, z]) => [
      T[0] * x + T[1] * y + T[2] * z + T[3],
      T[4] * x + T[5] * y + T[6] * z + T[7],
      T[8] * x + T[9] * y + T[10] * z + T[11],
    ]),
  );
}

export function provenanceLabel(p: Prediction): string {
  const s = p.provenance.source;
  if (s === 'ocelot-cached') return `OCELOT prediction · ${p.provenance.checkpoint} · precomputed`;
  if (s === 'ocelot-live') return `OCELOT prediction · ${p.provenance.checkpoint} · live`;
  if (s === 'edited') return 'Edited by you · not an OCELOT prediction';
  return 'SYNTHETIC · not an OCELOT prediction';
}
