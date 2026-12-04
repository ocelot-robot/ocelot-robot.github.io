import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { HDRLoader } from 'three/examples/jsm/loaders/HDRLoader.js';
import { GroundedSkybox } from 'three/examples/jsm/objects/GroundedSkybox.js';
import { EffectComposer } from 'three/examples/jsm/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/examples/jsm/postprocessing/RenderPass.js';
import { GTAOPass } from 'three/examples/jsm/postprocessing/GTAOPass.js';
import { OutputPass } from 'three/examples/jsm/postprocessing/OutputPass.js';
import type { MujocoSim } from '../sim/MujocoSim';
import { buildPackGeometry, type VisualPack } from './visualPack';
import { captureObservation, type Observation } from './observation';
import { TrackLayer } from './TrackLayer';
import { GhostLayer } from './GhostLayer';

// MuJoCo is z-up; keep the whole Three.js scene in MuJoCo world coordinates.
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const PANDA_COLLISION_GROUP = 3;

export type ViewMode = 'orbit' | 'observation';

/** Set a camera's projection from pinhole intrinsics K (OpenCV, row-major) for a width x height image. */
export function applyIntrinsics(cam: THREE.PerspectiveCamera, K: number[], w: number, h: number): void {
  const [fx, , cx, , fy, cy] = K;
  const n = cam.near, f = cam.far;
  cam.projectionMatrix.set(
    (2 * fx) / w, 0, 1 - (2 * cx) / w, 0,
    0, (2 * fy) / h, (2 * cy) / h - 1, 0,
    0, 0, -(f + n) / (f - n), (-2 * f * n) / (f - n),
    0, 0, -1, 0,
  );
  cam.projectionMatrixInverse.copy(cam.projectionMatrix).invert();
  cam.fov = THREE.MathUtils.radToDeg(2 * Math.atan(h / 2 / fy));
  cam.aspect = w / h;
}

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
  // (also satisfies ObservationSource)
  readonly scene = new THREE.Scene();
  readonly orbitCamera: THREE.PerspectiveCamera;
  readonly observationCamera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  view: ViewMode = 'orbit';
  /** When true, the camera is driven by the cinematic director, not by OrbitControls. */
  cinematic = false;
  readonly tracks: TrackLayer;
  readonly ghosts = new GhostLayer();

  /** One group per MuJoCo body (index = body id), posed from data.xpos / data.xquat. */
  private bodies: THREE.Group[] = [];

  constructor(
    private readonly container: HTMLElement,
    private readonly sim: MujocoSim,
    packs: { pack: VisualPack; bin: ArrayBuffer }[],
    private readonly base: URL,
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
    this.buildBodies(packs);
    this.applyHidden();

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

  private buildBodies(packs: { pack: VisualPack; bin: ArrayBuffer }[]): void {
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

    // Visual meshes from the packs: decimated Panda meshes (v1) and textured scanned objects (v2).
    const panda = new Map<string, THREE.MeshPhysicalMaterial>();
    const textures = new THREE.TextureLoader();
    for (const { pack, bin } of packs) pack.meshes.forEach((entry, i) => {
      const b = this.sim.id('body', entry.body);
      let mat: THREE.Material;
      if (entry.texture) {
        const map = textures.load(new URL(entry.texture, this.base).href);
        map.colorSpace = THREE.SRGBColorSpace;
        map.anisotropy = 8;
        map.flipY = true;
        mat = new THREE.MeshPhysicalMaterial({ map, roughness: 0.55, clearcoat: 0.2, clearcoatRoughness: 0.35 });
      } else {
        const key = entry.rgba.join(',');
        if (!panda.has(key)) {
          const dark = entry.rgba[0] < 0.3;
          panda.set(key, material(entry.rgba, { roughness: dark ? 0.5 : 0.32, clearcoat: dark ? 0.1 : 0.5, clearcoatRoughness: 0.3 }));
        }
        mat = panda.get(key)!;
      }
      const mesh = new THREE.Mesh(buildPackGeometry(pack, bin, i), mat);
      mesh.position.fromArray(entry.pos);
      mesh.quaternion.set(entry.quat[1], entry.quat[2], entry.quat[3], entry.quat[0]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.bodies[b].add(mesh);
    });
  }

  private composers = new Map<THREE.Camera, { composer: EffectComposer; w: number; h: number }>();
  private realistic = false;

  /** v2 look: HDRI lighting + background, PBR oak table, darker floor, ambient occlusion. */
  async useRealisticLook(): Promise<void> {
    const hdr = await new HDRLoader().loadAsync(new URL('env/poly_haven_studio_1k.hdr', this.base).href);
    hdr.mapping = THREE.EquirectangularReflectionMapping;
    // Rotate the room so that the HDRI's z-up-less equirect maps sensibly onto our z-up world.
    this.scene.environment = hdr;
    this.scene.environmentIntensity = 0.9;
    this.scene.environmentRotation.set(Math.PI / 2, 0, 0);
    this.scene.fog = null;
    const backdrop = this.sim.config.backdrop ?? 'none';
    if (backdrop === 'blur') {
      this.scene.background = hdr;
      this.scene.backgroundBlurriness = 0.22;
      this.scene.backgroundIntensity = 0.85;
      this.scene.backgroundRotation.set(Math.PI / 2, 0, 0);
    } else if (backdrop === 'room') {
      const h = 1.25; // HDRI camera height above its floor
      const sky = new GroundedSkybox(hdr, h, 30, 96);
      sky.rotation.x = Math.PI / 2;
      sky.position.z = -0.76 + h - 0.005;
      sky.name = 'skybox';
      this.scene.add(sky);
      this.scene.background = new THREE.Color('#b9b7b3');
    } else {
      // No backdrop: a neutral studio background; the HDRI only lights the scene.
      this.scene.background = new THREE.Color('#f3f4f6');
    }

    const tl = new THREE.TextureLoader();
    const tex = (f: string, srgb = false) => {
      const t = tl.load(new URL(`textures/${f}`, this.base).href);
      t.wrapS = t.wrapT = THREE.RepeatWrapping;
      t.repeat.set(1.6, 0.9);
      t.anisotropy = 8;
      if (srgb) t.colorSpace = THREE.SRGBColorSpace;
      return t;
    };
    const top = this.scene.getObjectByName('table_top') as THREE.Mesh | undefined;
    if (top) {
      top.material = new THREE.MeshPhysicalMaterial({
        map: tex('oak_veneer_01_diff_1k.jpg', true), roughnessMap: tex('oak_veneer_01_rough_1k.jpg'),
        normalMap: tex('oak_veneer_01_nor_gl_1k.jpg'), roughness: 1, clearcoat: 0.15, clearcoatRoughness: 0.5,
      });
    }
    // The floor only catches the table's shadow.
    const floor = this.scene.getObjectByName('floor') as THREE.Mesh | undefined;
    if (floor) floor.material = new THREE.ShadowMaterial({ opacity: 0.18 });
    this.renderer.toneMappingExposure = 0.95;
    this.realistic = true;
  }

  private composerFor(camera: THREE.Camera): EffectComposer {
    const size = this.renderer.getDrawingBufferSize(new THREE.Vector2());
    let c = this.composers.get(camera);
    if (!c || c.w !== size.x || c.h !== size.y) {
      c?.composer.dispose();
      const composer = new EffectComposer(this.renderer);
      composer.setPixelRatio(1);
      composer.setSize(size.x, size.y);
      composer.addPass(new RenderPass(this.scene, camera));
      const ao = new GTAOPass(this.scene, camera, size.x, size.y);
      ao.updateGtaoMaterial({ radius: 0.12, distanceExponent: 1.5, thickness: 1, scale: 1.2, samples: 16 });
      ao.blendIntensity = 0.9;
      composer.addPass(ao);
      composer.addPass(new OutputPass());
      c = { composer, w: size.x, h: size.y };
      this.composers.set(camera, c);
    }
    return c.composer;
  }

  /** Three.js camera for the robot's observation: an explicit calibrated camera from the scene config, else the
   *  MuJoCo camera named `observationCamera`. */
  private makeObservationCamera(): THREE.PerspectiveCamera {
    const obs = this.sim.config.observation;
    if (obs) {
      const cam = new THREE.PerspectiveCamera(50, obs.width / obs.height, 0.02, 30);
      // Pose: OpenCV camera-to-world -> Three camera (looks down -z, +y up) = T * diag(1, -1, -1).
      const T = obs.T_world_cam;
      const m = new THREE.Matrix4().set(T[0], T[1], T[2], T[3], T[4], T[5], T[6], T[7], T[8], T[9], T[10], T[11], 0, 0, 0, 1);
      m.multiply(new THREE.Matrix4().makeScale(1, -1, -1));
      m.decompose(cam.position, cam.quaternion, new THREE.Vector3());
      cam.userData.K = obs.K;
      cam.userData.size = [obs.width, obs.height];
      applyIntrinsics(cam, obs.K, obs.width, obs.height);
      return cam;
    }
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
  captureObservation(width?: number, height?: number): Observation {
    this.sync();
    const size = this.observationCamera.userData.size as [number, number] | undefined;
    return captureObservation(this, width ?? size?.[0] ?? 640, height ?? size?.[1] ?? 480);
  }

  /**
   * Render an eye-in-hand view matching robosuite's Panda `eye_in_hand` camera (the wrist view LIBERO fine-tunes read):
   * in the hand body at pos (0.05, 0, 0), quat (w 0, x .7071, y .7071, z 0), fovy 75, square. Rows are top-left origin,
   * i.e. the same orientation as LIBERO's `[::-1]` frames.
   */
  captureWrist(size = 384): Observation {
    this.sync();
    const hand = this.bodies[this.sim.id('body', 'hand')];
    hand.updateWorldMatrix(true, false);
    const local = new THREE.Matrix4().compose(
      new THREE.Vector3(0.05, 0, 0),
      new THREE.Quaternion(Math.SQRT1_2, Math.SQRT1_2, 0, 0), // three.js order (x, y, z, w)
      new THREE.Vector3(1, 1, 1),
    );
    const cam = new THREE.PerspectiveCamera(75, 1, 0.01, 10);
    new THREE.Matrix4().multiplyMatrices(hand.matrixWorld, local).decompose(cam.position, cam.quaternion, new THREE.Vector3());
    cam.updateMatrixWorld(true);
    return captureObservation({ renderer: this.renderer, scene: this.scene, observationCamera: cam,
      drawFrame: (c) => this.drawFrame(c), releaseCamera: (c) => this.releaseCamera(c) }, size, size);
  }

  /** Draw one frame of the display pipeline (also used for observation capture, so both look identical). */
  drawFrame(camera: THREE.Camera): void {
    if (this.realistic) this.composerFor(camera).render();
    else this.renderer.render(this.scene, camera);
  }

  /** Drop cached post-processing for a temporary camera (used after observation capture). */
  releaseCamera(camera: THREE.Camera): void {
    this.composers.get(camera)?.composer.dispose();
    this.composers.delete(camera);
  }

  /** Hide the bodies of objects removed from the layout. */
  applyHidden(): void {
    for (const n of this.sim.config.hidden ?? []) this.bodies[this.sim.id('body', n)].visible = false;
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
    if (this.view === 'orbit' && !this.cinematic) this.controls.update();
    this.drawFrame(this.activeCamera);
  }

  private resize(): void {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    this.renderer.setSize(w, h, false);
    const px = this.renderer.getDrawingBufferSize(new THREE.Vector2());
    this.tracks?.resize(px.x, px.y);
    for (const cam of [this.orbitCamera, this.observationCamera]) {
      if (cam.userData.K) continue; // calibrated camera keeps its exact intrinsics
      cam.aspect = w / h;
      cam.updateProjectionMatrix();
    }
  }

  dispose(): void {
    this.controls.dispose();
    this.renderer.dispose();
  }
}
