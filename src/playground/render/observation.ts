import * as THREE from 'three';
import type { CameraCalibration } from '../data/types';

/** What OCELOT sees: an RGB frame, metric depth, and the calibration that produced them. */
export interface Observation {
  width: number;
  height: number;
  /** RGBA8, row-major, top row first. */
  rgba: Uint8Array;
  /** Camera-frame z-depth in metres (OpenCV convention), row-major, top row first. 0 = no hit. */
  depth: Float32Array;
  calibration: CameraCalibration;
}

const depthMaterial = new THREE.ShaderMaterial({
  vertexShader: /* glsl */ `
    varying float vViewZ;
    void main() {
      vec4 mv = modelViewMatrix * vec4(position, 1.0);
      vViewZ = -mv.z;
      gl_Position = projectionMatrix * mv;
    }`,
  fragmentShader: /* glsl */ `
    varying float vViewZ;
    void main() { gl_FragColor = vec4(vViewZ, 0.0, 0.0, 1.0); }`,
});

/** Pinhole intrinsics for a Three.js perspective camera rendered at width x height. */
export function intrinsics(cam: THREE.PerspectiveCamera, width: number, height: number): CameraCalibration['K'] {
  const fy = height / 2 / Math.tan(THREE.MathUtils.degToRad(cam.fov) / 2);
  return [fy, 0, width / 2, 0, fy, height / 2, 0, 0, 1];
}

/** Camera-to-world transform with OpenCV axes (x right, y down, z forward), row-major 4x4. */
export function cameraToWorldCV(cam: THREE.PerspectiveCamera): number[] {
  cam.updateMatrixWorld();
  const m = cam.matrixWorld.clone().multiply(new THREE.Matrix4().makeScale(1, -1, -1));
  return m.transpose().toArray(); // toArray is column-major; transpose -> row-major
}

function flipRows<T extends Uint8Array | Float32Array>(src: T, width: number, height: number, channels: number): T {
  const out = new (src.constructor as { new (n: number): T })(src.length);
  const row = width * channels;
  for (let y = 0; y < height; y++) out.set(src.subarray((height - 1 - y) * row, (height - y) * row), y * row);
  return out;
}

/** What captureObservation needs from the scene renderer. */
export interface ObservationSource {
  renderer: THREE.WebGLRenderer;
  scene: THREE.Scene;
  observationCamera: THREE.PerspectiveCamera;
  drawFrame(camera: THREE.Camera): void;
  releaseCamera?(camera: THREE.Camera): void;
}

/**
 * Render the observation camera exactly as the page displays it (same tone mapping, colour space, post-processing),
 * at width x height, and read back RGB; then render metric z-depth with an override material.
 */
export function captureObservation(src: ObservationSource, width = 640, height = 480): Observation {
  const { renderer, scene } = src;
  const cam = src.observationCamera.clone();
  const K: number[] | undefined = src.observationCamera.userData.K;
  if (K) {
    const [w0, h0] = src.observationCamera.userData.size as [number, number];
    const sx = width / w0, sy = height / h0;
    applyK(cam, [K[0] * sx, 0, K[2] * sx, 0, K[4] * sy, K[5] * sy, 0, 0, 1], width, height);
  } else {
    cam.aspect = width / height;
    cam.updateProjectionMatrix();
  }

  const prevSize = renderer.getSize(new THREE.Vector2());
  const prevRatio = renderer.getPixelRatio();
  renderer.setPixelRatio(1);
  renderer.setSize(width, height, false);

  // RGB through the display pipeline into the canvas, read back immediately (same task, no preserveDrawingBuffer).
  renderer.setRenderTarget(null);
  src.drawFrame(cam);
  const gl = renderer.getContext();
  const rgba = new Uint8Array(width * height * 4);
  gl.readPixels(0, 0, width, height, gl.RGBA, gl.UNSIGNED_BYTE, rgba);

  // Metric z-depth.
  const depthRT = new THREE.WebGLRenderTarget(width, height, { type: THREE.FloatType });
  const prevBg = scene.background;
  const prevFog = scene.fog;
  const prevEnvBg = scene.backgroundIntensity;
  const sky = scene.getObjectByName('skybox');
  if (sky) sky.visible = false; // depth of the room backdrop is not scene geometry
  scene.overrideMaterial = depthMaterial;
  scene.background = new THREE.Color(0, 0, 0);
  scene.fog = null;
  renderer.setRenderTarget(depthRT);
  renderer.render(scene, cam);
  const depth4 = new Float32Array(width * height * 4);
  renderer.readRenderTargetPixels(depthRT, 0, 0, width, height, depth4);
  scene.overrideMaterial = null;
  if (sky) sky.visible = true;
  scene.background = prevBg;
  scene.fog = prevFog;
  scene.backgroundIntensity = prevEnvBg;
  renderer.setRenderTarget(null);
  depthRT.dispose();

  renderer.setPixelRatio(prevRatio);
  renderer.setSize(prevSize.x, prevSize.y, false);
  src.releaseCamera?.(cam);

  const depth = new Float32Array(width * height);
  for (let i = 0; i < depth.length; i++) depth[i] = depth4[4 * i];
  return {
    width,
    height,
    rgba: flipRows(rgba, width, height, 4),
    depth: flipRows(depth, width, height, 1),
    calibration: {
      width,
      height,
      K: (cam.userData.Kcap ?? intrinsics(cam, width, height)) as CameraCalibration['K'],
      T_world_cam: cameraToWorldCV(cam),
    },
  };
}

function applyK(cam: THREE.PerspectiveCamera, K: number[], w: number, h: number) {
  const [fx, , cx, , fy, cy] = K;
  const n = cam.near, f = cam.far;
  cam.projectionMatrix.set((2 * fx) / w, 0, 1 - (2 * cx) / w, 0, 0, (2 * fy) / h, (2 * cy) / h - 1, 0,
    0, 0, -(f + n) / (f - n), (-2 * f * n) / (f - n), 0, 0, -1, 0);
  cam.projectionMatrixInverse.copy(cam.projectionMatrix).invert();
  cam.userData.Kcap = K;
}
