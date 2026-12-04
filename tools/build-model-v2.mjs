// Build scene v2: sim/scene_v2.xml + sim/objects_v2.json -> public/playground/ocelot_tabletop_v2.mjb (physics) and
// public/playground/objects_v2.{json,bin} + textures/*.webp (textured, decimated visual meshes of the scanned objects).
// The Panda's visuals come from the v1 pack (visual.json), whose body names are identical.
import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import loadMujoco from 'mujoco';
import { MeshoptSimplifier } from 'meshoptimizer';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const cache = path.join(root, '.cache');
const pub = path.join(root, 'public/playground');
const panda = path.join(cache, 'mujoco_menagerie/franka_emika_panda');
const MAX_TRIS = Number(process.env.OBJECT_MAX_TRIS ?? 6000);
await MeshoptSimplifier.ready;

/** Textured OBJ -> welded (position, uv) vertices + triangles, decimated with UV seams locked. */
function loadTexturedObj(text) {
  const v = [], vt = [], tris = [];
  for (const line of text.split('\n')) {
    const p = line.trim().split(/\s+/);
    if (p[0] === 'v') v.push(p.slice(1, 4).map(Number));
    else if (p[0] === 'vt') vt.push(p.slice(1, 3).map(Number));
    else if (p[0] === 'f') {
      const c = p.slice(1).map((t) => t.split('/').map((s) => parseInt(s, 10) - 1));
      for (let k = 1; k + 1 < c.length; k++) tris.push(c[0], c[k], c[k + 1]);
    }
  }
  const key = new Map(), pos = [], uv = [], idx = [];
  for (const [vi, ti] of tris) {
    const k = `${vi}/${ti}`;
    if (!key.has(k)) { key.set(k, pos.length / 3); pos.push(...v[vi]); uv.push(...(vt[ti] ?? [0, 0])); }
    idx.push(key.get(k));
  }
  const positions = new Float32Array(pos), uvs = new Float32Array(uv);
  let indices = new Uint32Array(idx);
  const before = indices.length / 3;
  if (before > MAX_TRIS) [indices] = MeshoptSimplifier.simplify(indices, positions, 3, MAX_TRIS * 3, 0.01, ['LockBorder']);
  // Compact to used vertices.
  const remap = new Map(), P = [], U = [], I = [];
  for (const i of indices) {
    if (!remap.has(i)) { remap.set(i, P.length / 3); P.push(positions[3 * i], positions[3 * i + 1], positions[3 * i + 2]); U.push(uvs[2 * i], uvs[2 * i + 1]); }
    I.push(remap.get(i));
  }
  const minZ = Math.min(...P.filter((_, i) => i % 3 === 2));
  return { positions: new Float32Array(P), uvs: new Float32Array(U), indices: new Uint32Array(I), before, minZ };
}

// Variant builds: OBJECTS=sim/objects_v3.json MODEL=ocelot_tabletop_v3 PACK=objects_v3 node tools/build-model-v2.mjs
const OBJECTS = process.env.OBJECTS ?? 'sim/objects_v2.json';
const MODEL = process.env.MODEL ?? 'ocelot_tabletop_v2';
const PACK = process.env.PACK ?? 'objects_v2';
const spec = JSON.parse(fs.readFileSync(path.join(root, OBJECTS), 'utf8'));
const mj = await loadMujoco();
const FS = mj.FS;
FS.mkdirTree('/work/assets');

// Panda, physics only (same as v1's physics model).
let pandaXml = fs.readFileSync(path.join(panda, 'panda.xml'), 'utf8').replace(/<keyframe>[\s\S]*?<\/keyframe>/, '');
const collisionMeshes = new Set([...pandaXml.matchAll(/<geom[^>]*mesh="([^"]+)"[^>]*\/>/g)].filter((m) => !m[0].includes('class="visual"')).map((m) => m[1]));
pandaXml = pandaXml.replace(/<geom[^>]*class="visual"[^>]*\/>/g, '').replace(/<mesh file="([^"]+)\.obj"\/>/g, (t, n) => (collisionMeshes.has(n) ? t : ''));
// Gripper force: Menagerie's actuator8 squeezes with only ~2.5 N (force = 0.0157 ctrl - 100 q - 10 qdot), far below a
// real Franka hand (~70 N); objects slip out under carry accelerations. Scale gain and bias by 10 (same open/closed
// widths, ~25 N squeeze). Physics only: rendering, observations and predictions are unaffected.
// Opt-in (STRONG_GRIPPER=1, used for the offline pipeline export); the browser model keeps Menagerie's default.
if (process.env.STRONG_GRIPPER === '1') {
  pandaXml = pandaXml.replace('gainprm="0.01568627451 0 0" biasprm="0 -100 -10"', 'gainprm="0.1568627451 0 0" biasprm="0 -1000 -100"');
  if (!pandaXml.includes('biasprm="0 -1000 -100"')) throw new Error('gripper actuator not patched');
}
FS.writeFile('/work/panda.xml', pandaXml);
for (const f of fs.readdirSync(path.join(panda, 'assets'))) FS.writeFile(`/work/assets/${f}`, fs.readFileSync(path.join(panda, 'assets', f)));

// Objects: collision parts into the physics model; textured visuals into the pack.
let assetXml = '', bodyXml = '';
const meshes = [], chunks = { pos: [], uv: [], idx: [] };
let vOff = 0, iOff = 0;
const texJobs = [];
fs.mkdirSync(path.join(pub, 'textures'), { recursive: true });
const sceneObjects = {};
for (const o of spec.objects) {
  const dir = path.join(cache, o.dir);
  if (!fs.existsSync(dir)) throw new Error(`missing ${dir}: run tools/fetch-objects.sh`);
  const vis = loadTexturedObj(fs.readFileSync(path.join(dir, o.visual), 'utf8'));
  const parts = fs.readdirSync(dir).filter((f) => f.startsWith(o.collision)).sort();
  FS.mkdirTree(`/work/objects/${o.name}`);
  for (const f of parts) {
    FS.writeFile(`/work/objects/${o.name}/${f}`, fs.readFileSync(path.join(dir, f)));
    assetXml += `    <mesh name="${o.name}_c${parts.indexOf(f)}" file="../objects/${o.name}/${f}"/>\n`;
  }
  const z = -vis.minZ + 0.0005;
  const quat = [Math.cos(o.yaw / 2), 0, 0, Math.sin(o.yaw / 2)];
  sceneObjects[o.name] = { pos: [o.xy[0], o.xy[1], +z.toFixed(4)], quat: quat.map((q) => +q.toFixed(5)) };
  bodyXml += `    <body name="${o.name}" pos="${o.xy[0]} ${o.xy[1]} ${z.toFixed(4)}" quat="${quat.join(' ')}">\n      <freejoint name="${o.name}"/>\n`;
  for (let i = 0; i < parts.length; i++) bodyXml += `      <geom class="scan" mesh="${o.name}_c${i}" mass="${(o.mass / parts.length).toFixed(5)}"/>\n`;
  bodyXml += `    </body>\n`;

  const tex = `textures/${o.name}.webp`;
  texJobs.push(path.join(dir, o.texture), path.join(pub, tex));
  meshes.push({ mesh: o.name, body: o.name, pos: [0, 0, 0], quat: [1, 0, 0, 0], rgba: [1, 1, 1, 1], texture: tex,
    vertexOffset: vOff, vertexCount: vis.positions.length / 3, indexOffset: iOff, indexCount: vis.indices.length });
  chunks.pos.push(vis.positions); chunks.uv.push(vis.uvs); chunks.idx.push(vis.indices);
  vOff += vis.positions.length / 3; iOff += vis.indices.length;
  console.log(`${o.name}: ${parts.length} collision parts, visual ${vis.before} -> ${vis.indices.length / 3} tris, z=${z.toFixed(4)}`);
}

const xml = fs.readFileSync(path.join(root, 'sim/scene_v2.xml'), 'utf8')
  .replace('<!-- OBJECT ASSETS -->', assetXml.trim()).replace('<!-- OBJECTS -->', bodyXml.trim());
FS.writeFile('/work/scene_v2.xml', xml);
const model = mj.MjModel.mj_loadXML('/work/scene_v2.xml');
// Export the physics scene (MJCF + meshes) for offline pipelines that load it with Python MuJoCo.
const exportDir = process.env.SCENE_EXPORT_DIR;
if (exportDir) {
  const dump = (dir) => {
    for (const name of FS.readdir(dir)) {
      if (name === '.' || name === '..') continue;
      const p = `${dir}/${name}`;
      const dst = path.join(exportDir, p.replace(/^\/work\/?/, ''));
      if (FS.isDir(FS.stat(p).mode)) { fs.mkdirSync(dst, { recursive: true }); dump(p); }
      else fs.writeFileSync(dst, FS.readFile(p));
    }
  };
  fs.mkdirSync(exportDir, { recursive: true });
  dump('/work');
  console.log(`exported scene to ${exportDir}`);
}
mj.mj_saveModel(model, '/work/out.mjb', null);
fs.writeFileSync(path.join(pub, `${MODEL}.mjb`), FS.readFile('/work/out.mjb'));
console.log(`v2 physics: nq=${model.nq} nbody=${model.nbody} ngeom=${model.ngeom} nmesh=${model.nmesh}`);
model.delete();

// Pack: positions | uvs | indices.
const posBytes = vOff * 12, uvBytes = vOff * 8;
const bin = Buffer.alloc(posBytes + uvBytes + iOff * 4);
let off = 0;
for (const a of [...chunks.pos, ...chunks.uv, ...chunks.idx]) { Buffer.from(a.buffer, a.byteOffset, a.byteLength).copy(bin, off); off += a.byteLength; }
fs.writeFileSync(path.join(pub, `${PACK}.bin`), bin);
fs.writeFileSync(path.join(pub, `${PACK}.json`), JSON.stringify({
  format: 'ocelot-visual-pack/2', positions: { byteOffset: 0, count: vOff }, uvs: { byteOffset: posBytes, count: vOff },
  indices: { byteOffset: posBytes + uvBytes, count: iOff }, meshes,
}));
console.log(`object pack: ${meshes.length} meshes, ${vOff} verts (${(bin.length / 1e6).toFixed(2)} MB)`);
execFileSync('uvx', ['--quiet', '--with', 'pillow', 'python', '-I', path.join(root, 'tools/convert-textures.py'), ...texJobs], { stdio: 'inherit' });
fs.writeFileSync(path.join(root, OBJECTS.replace(/\.json$/, '.poses.json')), JSON.stringify(sceneObjects, null, 2));
