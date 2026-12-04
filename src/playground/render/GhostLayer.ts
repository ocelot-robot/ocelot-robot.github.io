import * as THREE from 'three';
import type { Pose } from '../data/types';

const AXIS = [0xe0402f, 0x2fa84f, 0x2f6fe0]; // x, y, z (conventional RGB frame colours)

function frame(length: number): THREE.Group {
  const g = new THREE.Group();
  const dirs = [new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1)];
  dirs.forEach((d, i) => {
    const geo = new THREE.CylinderGeometry(0.0016, 0.0016, length, 8);
    geo.translate(0, length / 2, 0);
    const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: AXIS[i], depthTest: false, transparent: true }));
    m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d);
    m.renderOrder = 5;
    g.add(m);
  });
  return g;
}

function ghostOf(template: THREE.Object3D, opacity: number): THREE.Group {
  const g = new THREE.Group();
  template.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh) return;
    const src = mesh.material as THREE.MeshPhysicalMaterial;
    const m = new THREE.Mesh(
      mesh.geometry,
      new THREE.MeshStandardMaterial({ color: src.color ?? 0xffffff, map: src.map ?? null, transparent: true, opacity, depthWrite: false, roughness: 0.4 }),
    );
    m.position.copy(mesh.position);
    m.quaternion.copy(mesh.quaternion);
    m.renderOrder = 3;
    g.add(m);
  });
  return g;
}

const setPose = (o: THREE.Object3D, p: Pose) => {
  o.position.set(...p.pos);
  o.quaternion.set(p.quat[1], p.quat[2], p.quat[3], p.quat[0]);
};

/** Translucent copies of the object at its predicted SE(3) poses, plus a coordinate frame at the current knot. */
export class GhostLayer {
  readonly group = new THREE.Group();
  private poses: Pose[] = [];
  private current?: THREE.Group;
  private currentFrame?: THREE.Group;

  private trail: { obj: THREE.Object3D; k: number }[] = [];

  set(template: THREE.Object3D, poses: Pose[], trailEvery = 6): void {
    this.clear();
    this.poses = poses;
    const K = poses.length;
    for (let k = trailEvery; k < K - 1; k += trailEvery) {
      const g = ghostOf(template, 0.12);
      setPose(g, poses[k]);
      this.group.add(g);
      this.trail.push({ obj: g, k });
    }
    const end = ghostOf(template, 0.3);
    setPose(end, poses[K - 1]);
    const endFrame = frame(0.05);
    setPose(endFrame, poses[K - 1]);
    this.trail.push({ obj: end, k: K - 1 }, { obj: endFrame, k: K - 1 });
    this.current = ghostOf(template, 0.45);
    this.currentFrame = frame(0.06);
    this.group.add(end, endFrame, this.current, this.currentFrame);
  }

  /** Show the pose at continuous knot position s (interpolated between knots). */
  setKnot(s: number): void {
    if (!this.current || !this.poses.length) return;
    const k = Math.min(Math.floor(s), this.poses.length - 1);
    const b = Math.min(k + 1, this.poses.length - 1);
    const f = s - k;
    const pa = this.poses[k], pb = this.poses[b];
    const qa = new THREE.Quaternion(pa.quat[1], pa.quat[2], pa.quat[3], pa.quat[0]);
    const qb = new THREE.Quaternion(pb.quat[1], pb.quat[2], pb.quat[3], pb.quat[0]);
    for (const o of [this.current, this.currentFrame!]) {
      o.position.set(...pa.pos).lerp(new THREE.Vector3(...pb.pos), f);
      o.quaternion.copy(qa).slerp(qb, f);
    }
  }

  /** Move the existing ghosts to new poses (same knot count), e.g. to blend between two motions. */
  setPoses(poses: Pose[]): void {
    this.poses = poses;
    for (const { obj, k } of this.trail) setPose(obj, poses[k]);
  }

  clear(): void {
    for (const o of [...this.group.children]) this.group.remove(o);
    this.trail = [];
    this.poses = [];
    this.current = this.currentFrame = undefined;
  }
}
