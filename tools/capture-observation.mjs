// Render the playground's observation camera headlessly and save what OCELOT should see:
//   inference/observations/<scene>/{rgb.png, depth.npy, observation.json}
// Usage: node tools/capture-observation.mjs [url] [sceneId]   (default: local `vite preview` on 127.0.0.1:4173)
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { chromium } from 'playwright';

const url = process.argv[2] ?? 'http://127.0.0.1:4173/';
const sceneId = process.argv[3] ?? 'tabletop_default';
const outDir = path.join('inference/observations', sceneId);

const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
page.on('pageerror', (e) => console.error('pageerror', e));
await page.goto(`${url}?scene=${sceneId}`, { waitUntil: 'networkidle' });
await page.locator('#playground-root').scrollIntoViewIfNeeded();
await page.waitForSelector('#playground-root.is-ready', { timeout: 120000 });

const obs = await page.evaluate(() => {
  const pg = window.__ocelotPlayground;
  const o = pg.capture();
  const c = document.createElement('canvas');
  c.width = o.width;
  c.height = o.height;
  c.getContext('2d').putImageData(new ImageData(new Uint8ClampedArray(o.rgba), o.width, o.height), 0, 0);
  return { png: c.toDataURL('image/png'), depth: Array.from(o.depth), calibration: o.calibration, config: pg.config };
});
await browser.close();

fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, 'rgb.png'), Buffer.from(obs.png.split(',')[1], 'base64'));

// depth.npy (float32, H x W)
const { width: W, height: H } = obs.calibration;
let header = `{'descr': '<f4', 'fortran_order': False, 'shape': (${H}, ${W}), }`;
header += ' '.repeat(64 - ((10 + header.length + 1) % 64)) + '\n';
const pre = Buffer.alloc(10);
pre.write('\x93NUMPY', 0, 'latin1');
pre[6] = 1;
pre[7] = 0;
pre.writeUInt16LE(header.length, 8);
fs.writeFileSync(path.join(outDir, 'depth.npy'), Buffer.concat([pre, Buffer.from(header, 'latin1'), Buffer.from(new Float32Array(obs.depth).buffer)]));

const sceneHash = crypto.createHash('sha256').update(JSON.stringify(obs.config)).digest('hex');
fs.writeFileSync(path.join(outDir, 'observation.json'), JSON.stringify({
  format: 'ocelot-observation/1',
  sceneId,
  sceneHash,
  renderer: 'three.js (headless Chromium, SwiftShader)',
  rgb: 'rgb.png',
  depth: { file: 'depth.npy', units: 'metres', convention: 'camera-frame z, OpenCV', invalid: 0 },
  camera: obs.calibration,
  capturedAt: new Date().toISOString(),
}, null, 2));

// Sanity check: back-project valid pixels and report the table height (should be ~0 m).
const [fx, , cx, , fy, cy] = obs.calibration.K;
const T = obs.calibration.T_world_cam;
const zs = [];
for (let v = Math.floor(H * 0.6); v < H; v += 8) for (let u = 40; u < W - 40; u += 8) {
  const z = obs.depth[v * W + u];
  if (!(z > 0)) continue;
  const p = [((u + 0.5 - cx) / fx) * z, ((v + 0.5 - cy) / fy) * z, z];
  zs.push(T[8] * p[0] + T[9] * p[1] + T[10] * p[2] + T[11]);
}
zs.sort((a, b) => a - b);
console.log(`wrote ${outDir}: ${W}x${H}, scene ${sceneHash.slice(0, 12)}; median world z of lower-image pixels = ${zs[zs.length >> 1].toFixed(4)} m`);
