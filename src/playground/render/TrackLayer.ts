import * as THREE from 'three';
import { Line2 } from 'three/examples/jsm/lines/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
import type { Vec3 } from '../data/types';

// Time along the path, light -> dark on one warm ramp (as in the paper's trace figures).
const RAMP = ['#fdd49e', '#fdae6b', '#fd8d3c', '#f16913', '#d94801', '#a63603', '#7f2704'].map((c) => new THREE.Color(c));

export function timeColor(t: number, out = new THREE.Color()): THREE.Color {
  const x = THREE.MathUtils.clamp(t, 0, 1) * (RAMP.length - 1);
  const i = Math.min(Math.floor(x), RAMP.length - 2);
  return out.copy(RAMP[i]).lerp(RAMP[i + 1], x - i);
}

interface Track {
  points: THREE.Vector3[];
  full: Line2;
  done: Line2;
  head: THREE.Mesh;
}

/** Predicted point tracks in the world frame, with a progress parameter t in [0, 1]. */
export class TrackLayer {
  readonly group = new THREE.Group();
  private tracks: Track[] = [];
  private materials: LineMaterial[] = [];
  private knots = 0;
  t = 0;

  constructor(private readonly renderer: THREE.WebGLRenderer) {}

  setTracks(world: Vec3[][]): void {
    this.clear();
    this.knots = world[0]?.length ?? 0;
    const res = this.renderer.getDrawingBufferSize(new THREE.Vector2());
    const fullMat = new LineMaterial({ linewidth: 2, transparent: true, opacity: 0.22, color: 0x8a5a3c, depthWrite: false });
    const doneMat = new LineMaterial({ linewidth: 3, vertexColors: true, depthWrite: false });
    for (const m of [fullMat, doneMat]) m.resolution.copy(res);
    this.materials = [fullMat, doneMat];

    const anchorGeo = new THREE.SphereGeometry(0.0045, 16, 12);
    const anchorMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.4 });
    const ringMat = new THREE.MeshBasicMaterial({ color: 0x2b2b2b, side: THREE.BackSide });
    const headGeo = new THREE.SphereGeometry(0.0065, 20, 14);

    world.forEach((track, idx) => {
      const pts = track.map((p) => new THREE.Vector3(...p));
      const pos = pts.flatMap((p) => [p.x, p.y, p.z]);
      const colors = pts.flatMap((_, k) => timeColor(k / (pts.length - 1)).toArray());

      const g1 = new LineGeometry();
      g1.setPositions(pos);
      const full = new Line2(g1, fullMat);
      const g2 = new LineGeometry();
      g2.setPositions(pos);
      g2.setColors(colors);
      const done = new Line2(g2, doneMat);
      full.renderOrder = done.renderOrder = 2;

      const anchor = new THREE.Mesh(anchorGeo, anchorMat);
      anchor.position.copy(pts[0]);
      const ring = new THREE.Mesh(anchorGeo, ringMat);
      ring.scale.setScalar(1.35);
      anchor.add(ring);

      const head = new THREE.Mesh(headGeo, new THREE.MeshStandardMaterial({ roughness: 0.35 }));
      const headRing = new THREE.Mesh(headGeo, new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.BackSide }));
      headRing.scale.setScalar(1.3);
      head.add(headRing);
      head.userData = { track: idx };

      this.group.add(full, done, anchor, head);
      this.tracks.push({ points: pts, full, done, head });
    });
    this.setTime(this.t);
  }

  get numKnots(): number {
    return this.knots;
  }

  /** Continuous knot position for progress t. */
  knotAt(t: number): number {
    return t * (this.knots - 1);
  }

  setTime(t: number): void {
    t = THREE.MathUtils.clamp(Number.isFinite(t) ? t : 0, 0, 1);
    this.t = t;
    const s = this.knotAt(t);
    const k = Math.min(Math.floor(s), Math.max(this.knots - 1, 0));
    const f = s - k;
    const c = timeColor(t);
    for (const tr of this.tracks) {
      const a = tr.points[k];
      const b = tr.points[Math.min(k + 1, tr.points.length - 1)];
      tr.head.position.lerpVectors(a, b, f);
      (tr.head.material as THREE.MeshStandardMaterial).color.copy(c);
      // Segments fully traversed, plus the partial one drawn via the head.
      (tr.done.geometry as LineGeometry).instanceCount = Math.max(k + (f > 0 ? 1 : 0), 0);
    }
  }

  /** Travelled path length of track i up to progress t, metres. */
  travelled(i: number, t: number): number {
    const pts = this.tracks[i].points;
    const s = this.knotAt(t);
    let d = 0;
    for (let k = 0; k < Math.floor(s); k++) d += pts[k].distanceTo(pts[k + 1]);
    const k = Math.floor(s);
    if (k < pts.length - 1) d += pts[k].distanceTo(pts[k + 1]) * (s - k);
    return d;
  }

  heads(): THREE.Object3D[] {
    return this.tracks.map((t) => t.head);
  }

  resize(w: number, h: number): void {
    for (const m of this.materials) m.resolution.set(w, h);
  }

  clear(): void {
    for (const o of [...this.group.children]) {
      this.group.remove(o);
      o.traverse((x) => (x as THREE.Mesh).geometry?.dispose());
    }
    this.tracks = [];
  }
}
