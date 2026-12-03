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

export function captureObservation(
  renderer: THREE.WebGLRenderer,
  scene: THREE.Scene,
  source: THREE.PerspectiveCamera,
  width = 640,
  height = 480,
): Observation {
  const cam = source.clone();
  cam.aspect = width / height;
  cam.updateProjectionMatrix();

  const color = new THREE.WebGLRenderTarget(width, height, { samples: 4, colorSpace: THREE.SRGBColorSpace });
  const depthRT = new THREE.WebGLRenderTarget(width, height, { type: THREE.FloatType });
  const prevTarget = renderer.getRenderTarget();
  const prevBg = scene.background;
  const prevFog = scene.fog;

  renderer.setRenderTarget(color);
  renderer.render(scene, cam);
  const rgba = new Uint8Array(width * height * 4);
  renderer.readRenderTargetPixels(color, 0, 0, width, height, rgba);

  scene.overrideMaterial = depthMaterial;
  scene.background = new THREE.Color(0, 0, 0);
  scene.fog = null;
  renderer.setRenderTarget(depthRT);
  renderer.render(scene, cam);
  const depth4 = new Float32Array(width * height * 4);
  renderer.readRenderTargetPixels(depthRT, 0, 0, width, height, depth4);
  scene.overrideMaterial = null;
  scene.background = prevBg;
  scene.fog = prevFog;
  renderer.setRenderTarget(prevTarget);
  color.dispose();
  depthRT.dispose();

  const depth = new Float32Array(width * height);
  for (let i = 0; i < depth.length; i++) depth[i] = depth4[4 * i];

  return {
    width,
    height,
    rgba: flipRows(rgba, width, height, 4),
    depth: flipRows(depth, width, height, 1),
    calibration: { width, height, K: intrinsics(cam, width, height), T_world_cam: cameraToWorldCV(cam) },
  };
}
