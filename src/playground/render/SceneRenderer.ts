import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import type { MujocoSim } from '../sim/MujocoSim';
import { buildPackGeometry, type VisualPack } from './visualPack';
import { captureObservation, type Observation } from './observation';
import { TrackLayer } from './TrackLayer';
import { GhostLayer } from './GhostLayer';

// MuJoCo is z-up; keep the whole Three.js scene in MuJoCo world coordinates.
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const PANDA_COLLISION_GROUP = 3;

export type ViewMode = 'orbit' | 'observation';

function material(rgba: ArrayLike<number>, opts: Partial<THREE.MeshPhysicalMaterialParameters> = {}) {
  return new THREE.MeshPhysicalMaterial({
    color: new THREE.Color().setRGB(rgba[0], rgba[1], rgba[2], THREE.SRGBColorSpace),
    opacity: rgba[3],
    transparent: rgba[3] < 1,
    roughness: 0.55,
    metalness: 0,
    clearcoat: 0.15,
    clearcoatRoughness: 0.4,
    ...opts,
  });
}

/** Procedural wood-ish texture for the tabletop (no external image assets). */
function woodTexture(): THREE.CanvasTexture {
  const c = document.createElement('canvas');
  c.width = 1024;
  c.height = 256;
  const ctx = c.getContext('2d')!;
  ctx.fillStyle = '#c9a77f';
  ctx.fillRect(0, 0, c.width, c.height);
  for (let i = 0; i < 260; i++) {
    const y = Math.random() * c.height;
    ctx.strokeStyle = `rgba(${110 + Math.random() * 40}, ${75 + Math.random() * 25}, ${45 + Math.random() * 20}, ${0.05 + Math.random() * 0.12})`;
    ctx.lineWidth = 0.5 + Math.random() * 2.5;
    ctx.beginPath();
    ctx.moveTo(0, y);
    for (let x = 0; x <= c.width; x += 32) ctx.lineTo(x, y + Math.sin(x * 0.006 + i) * 3 + (Math.random() - 0.5) * 1.5);
    ctx.stroke();
  }
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.anisotropy = 8;
  return t;
}

export class SceneRenderer {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly orbitCamera: THREE.PerspectiveCamera;
  readonly observationCamera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  view: ViewMode = 'orbit';
  readonly tracks: TrackLayer;
  readonly ghosts = new GhostLayer();

  /** One group per MuJoCo body (index = body id), posed from data.xpos / data.xquat. */
  private bodies: THREE.Group[] = [];

  constructor(
    private readonly container: HTMLElement,
    private readonly sim: MujocoSim,
    pack: VisualPack,
    bin: ArrayBuffer,
  ) {
    const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' }));
    r.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.0;
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFShadowMap;
    container.appendChild(r.domElement);

    const pmrem = new THREE.PMREMGenerator(r);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.55;
    this.scene.background = new THREE.Color('#f3f4f6');
    this.scene.fog = new THREE.Fog('#f3f4f6', 4, 9);

    this.addLights();
    this.buildBodies(pack, bin);

    this.orbitCamera = new THREE.PerspectiveCamera(40, 1, 0.02, 30);
    this.orbitCamera.position.set(1.75, -1.45, 1.25);
    this.controls = new OrbitControls(this.orbitCamera, r.domElement);
    this.controls.target.set(0.36, 0, 0.26);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.3;
    this.controls.maxDistance = 4;
    this.controls.maxPolarAngle = THREE.MathUtils.degToRad(88);
    this.controls.update();

    this.observationCamera = this.makeObservationCamera();
    this.tracks = new TrackLayer(r);
    this.scene.add(this.tracks.group, this.ghosts.group);

    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
  }

  private addLights(): void {
    const key = new THREE.DirectionalLight('#ffffff', 2.4);
    key.position.set(0.9, -1.1, 2.2);
    key.target.position.set(0.45, 0, 0);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.left = -1.1;
    key.shadow.camera.right = 1.1;
    key.shadow.camera.top = 1.1;
    key.shadow.camera.bottom = -1.1;
    key.shadow.camera.near = 0.5;
    key.shadow.camera.far = 5;
    key.shadow.bias = -0.0004;
    key.shadow.normalBias = 0.01;
    key.shadow.radius = 4;
    this.scene.add(key, key.target);

    const rim = new THREE.DirectionalLight('#dfe8ff', 0.7);
    rim.position.set(-1.2, 1.4, 1.2);
    this.scene.add(rim);
    this.scene.add(new THREE.HemisphereLight('#ffffff', '#c9c2b8', 0.35));
  }

  private buildBodies(pack: VisualPack, bin: ArrayBuffer): void {
    const { mj, model } = this.sim;
    for (let b = 0; b < model.nbody; b++) {
      const g = new THREE.Group();
      g.name = this.sim.bodyName(b);
      this.bodies.push(g);
      this.scene.add(g);
    }
    const G = mj.mjtGeom;
    const wood = woodTexture();
    for (let i = 0; i < model.ngeom; i++) {
      if (model.geom_group[i] === PANDA_COLLISION_GROUP) continue;
      const type = model.geom_type[i];
      const s = model.geom_size.subarray(3 * i, 3 * i + 3);
      const mat = model.geom_matid[i];
      const rgba = mat >= 0 ? model.mat_rgba.subarray(4 * mat, 4 * mat + 4) : model.geom_rgba.subarray(4 * i, 4 * i + 4);
      const name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM.value, i) ?? '';
      let geo: THREE.BufferGeometry;
      let m = material(rgba);
      if (type === G.mjGEOM_PLANE.value) {
        geo = new THREE.PlaneGeometry(20, 20);
        m = material(rgba, { roughness: 0.9, clearcoat: 0 });
      } else if (type === G.mjGEOM_BOX.value) {
        geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
        if (name === 'table_top') {
          const t = wood.clone();
          t.repeat.set(1, 1);
          m = material([1, 1, 1, 1], { map: t, roughness: 0.62, clearcoat: 0.25 });
        }
      } else if (type === G.mjGEOM_SPHERE.value) {
        geo = new THREE.SphereGeometry(s[0], 48, 32);
        m = material(rgba, { roughness: 0.38, clearcoat: 0.6, clearcoatRoughness: 0.25 });
      } else if (type === G.mjGEOM_CYLINDER.value) {
        geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 64);
        geo.rotateX(Math.PI / 2); // Three cylinders are y-aligned, MuJoCo's are z-aligned.
      } else if (type === G.mjGEOM_CAPSULE.value) {
        geo = new THREE.CapsuleGeometry(s[0], 2 * s[1], 8, 24);
        geo.rotateX(Math.PI / 2);
      } else {
        continue; // Remaining Panda collision meshes are not drawn.
      }
      const mesh = new THREE.Mesh(geo, m);
      mesh.name = name;
      mesh.position.fromArray(model.geom_pos, 3 * i);
      const q = model.geom_quat.subarray(4 * i, 4 * i + 4);
      mesh.quaternion.set(q[1], q[2], q[3], q[0]);
      mesh.castShadow = type !== G.mjGEOM_PLANE.value;
      mesh.receiveShadow = true;
      this.bodies[model.geom_bodyid[i]].add(mesh);
    }

    // Panda visual meshes from the decimated pack.
    const panda = new Map<string, THREE.MeshPhysicalMaterial>();
    pack.meshes.forEach((entry, i) => {
      const b = this.sim.id('body', entry.body);
      const key = entry.rgba.join(',');
      if (!panda.has(key)) {
        const dark = entry.rgba[0] < 0.3;
        panda.set(key, material(entry.rgba, { roughness: dark ? 0.5 : 0.32, clearcoat: dark ? 0.1 : 0.5, clearcoatRoughness: 0.3 }));
      }
      const mesh = new THREE.Mesh(buildPackGeometry(pack, bin, i), panda.get(key));
      mesh.position.fromArray(entry.pos);
      mesh.quaternion.set(entry.quat[1], entry.quat[2], entry.quat[3], entry.quat[0]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.bodies[b].add(mesh);
    });
  }

  /** Three.js camera matching the MuJoCo observation camera (pose + vertical FOV). */
  private makeObservationCamera(): THREE.PerspectiveCamera {
    const { model, data } = this.sim;
    const c = this.sim.id('camera', this.sim.config.observationCamera);
    const cam = new THREE.PerspectiveCamera(model.cam_fovy[c], 4 / 3, 0.02, 30);
    cam.position.fromArray(data.cam_xpos, 3 * c);
    // MuJoCo and Three cameras both look down their local -z with +y up.
    const R = data.cam_xmat.subarray(9 * c, 9 * c + 9);
    cam.quaternion.setFromRotationMatrix(
      new THREE.Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1),
    );
    return cam;
  }

  /** The scene-graph group of a MuJoCo body (its rendered geoms). */
  bodyGroup(id: number): THREE.Group {
    return this.bodies[id];
  }

  /** Camera currently used for display. */
  get activeCamera(): THREE.PerspectiveCamera {
    return this.view === 'orbit' ? this.orbitCamera : this.observationCamera;
  }

  setView(v: ViewMode): void {
    this.view = v;
    this.controls.enabled = v === 'orbit';
    this.resize();
  }

  /** Render what the robot's observation camera sees (RGB + metric depth + calibration). */
  captureObservation(width = 640, height = 480): Observation {
    this.sync();
    return captureObservation(this.renderer, this.scene, this.observationCamera, width, height);
  }

  /** Copy body poses from MuJoCo into the scene graph. */
  sync(): void {
    const { xpos, xquat } = this.sim.data;
    for (let b = 1; b < this.bodies.length; b++) {
      const g = this.bodies[b];
      g.position.set(xpos[3 * b], xpos[3 * b + 1], xpos[3 * b + 2]);
      g.quaternion.set(xquat[4 * b + 1], xquat[4 * b + 2], xquat[4 * b + 3], xquat[4 * b]);
    }
  }

  render(): void {
    if (this.view === 'orbit') this.controls.update();
    this.renderer.render(this.scene, this.activeCamera);
  }

  private resize(): void {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    this.renderer.setSize(w, h, false);
    const px = this.renderer.getDrawingBufferSize(new THREE.Vector2());
    this.tracks?.resize(px.x, px.y);
    for (const cam of [this.orbitCamera, this.observationCamera]) {
      cam.aspect = w / h;
      cam.updateProjectionMatrix();
    }
  }

  dispose(): void {
    this.controls.dispose();
    this.renderer.dispose();
  }
}
