// Compile sim/scene.xml + the Menagerie Panda into a single MuJoCo binary model
// (public/playground/ocelot_tabletop.mjb), using the same MuJoCo WASM build the browser runs,
// so the binary format always matches.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import loadMujoco from 'mujoco';
import { MeshoptSimplifier } from 'meshoptimizer';

// Visual meshes are decimated for the web; collision meshes (STL) are kept as-is.
const VISUAL_RATIO = Number(process.env.VISUAL_RATIO ?? 0.2);
const VISUAL_ERROR = 0.002; // relative to mesh extent

await MeshoptSimplifier.ready;

function simplifyObj(text) {
  const pos = [];
  const tris = [];
  for (const line of text.split('\n')) {
    if (line.startsWith('v ')) pos.push(line.trim().split(/\s+/).slice(1, 4).map(Number));
    else if (line.startsWith('f ')) {
      const idx = line.trim().split(/\s+/).slice(1).map((t) => parseInt(t.split('/')[0], 10) - 1);
      for (let k = 1; k + 1 < idx.length; k++) tris.push(idx[0], idx[k], idx[k + 1]);
    }
  }
  // Weld duplicated vertices (the OBJs store one vertex per face corner).
  const key = new Map();
  const welded = [];
  const remap = pos.map((p) => {
    const k = p.map((v) => v.toFixed(6)).join(',');
    if (!key.has(k)) { key.set(k, welded.length / 3); welded.push(...p); }
    return key.get(k);
  });
  const positions = new Float32Array(welded);
  const indices = new Uint32Array(tris.map((i) => remap[i]));
  const target = Math.max(36, Math.floor((indices.length * VISUAL_RATIO) / 3) * 3);
  const [simplified] = MeshoptSimplifier.simplify(indices, positions, 3, target, VISUAL_ERROR, ['LockBorder']);
  const used = new Map();
  const outV = [];
  const outF = [];
  for (let i = 0; i < simplified.length; i += 3) {
    const f = [];
    for (let j = 0; j < 3; j++) {
      const v = simplified[i + j];
      if (!used.has(v)) { used.set(v, used.size + 1); outV.push(`v ${positions[3 * v]} ${positions[3 * v + 1]} ${positions[3 * v + 2]}`); }
      f.push(used.get(v));
    }
    outF.push(`f ${f.join(' ')}`);
  }
  return { text: outV.join('\n') + '\n' + outF.join('\n') + '\n', before: indices.length / 3, after: simplified.length / 3 };
}

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const panda = path.join(root, '.cache/mujoco_menagerie/franka_emika_panda');
const out = path.join(root, 'public/playground/ocelot_tabletop.mjb');
if (!fs.existsSync(panda)) throw new Error('Run tools/fetch-menagerie.sh first');

const mj = await loadMujoco();
const FS = mj.FS;
FS.mkdirTree('/work/assets');

// Panda without its keyframe (its qpos size would not match once free objects are added).
const pandaXml = fs.readFileSync(path.join(panda, 'panda.xml'), 'utf8').replace(/<keyframe>[\s\S]*?<\/keyframe>/, '');
FS.writeFile('/work/panda.xml', pandaXml);
// Meshes referenced by any non-visual geom are collision meshes: never decimate or drop them.
const collisionMeshes = new Set(
  [...pandaXml.matchAll(/<geom[^>]*mesh="([^"]+)"[^>]*\/>/g)].filter((m) => !m[0].includes('class="visual"')).map((m) => m[1]),
);
const meshFile = (n) => `${n}.obj`; // Menagerie names OBJ meshes after their file
let facesBefore = 0;
let facesAfter = 0;
for (const f of fs.readdirSync(path.join(panda, 'assets'))) {
  const src = path.join(panda, 'assets', f);
  if (f.endsWith('.obj') && ![...collisionMeshes].some((n) => meshFile(n) === f) && !f.includes('collision')) {
    const r = simplifyObj(fs.readFileSync(src, 'utf8'));
    facesBefore += r.before;
    facesAfter += r.after;
    FS.writeFile(`/work/assets/${f}`, r.text);
  } else {
    FS.writeFile(`/work/assets/${f}`, fs.readFileSync(src));
  }
}
console.log(`visual faces: ${facesBefore} -> ${facesAfter}`);
FS.writeFile('/work/scene.xml', fs.readFileSync(path.join(root, 'sim/scene.xml'), 'utf8'));

// 1) Full model (with Panda visual meshes): extract the visual meshes into a compact pack
//    (visual.json + visual.bin) that the renderer attaches to bodies.
const full = mj.MjModel.mj_loadXML('/work/scene.xml');
const VISUAL_GROUP = 2;
const meshes = [];
const posChunks = [];
const idxChunks = [];
let vOff = 0;
let iOff = 0;
const name = (type, id) => mj.mj_id2name(full, type, id);
for (let g = 0; g < full.ngeom; g++) {
  if (full.geom_group[g] !== VISUAL_GROUP || full.geom_type[g] !== mj.mjtGeom.mjGEOM_MESH.value) continue;
  const m = full.geom_dataid[g];
  const va = full.mesh_vertadr[m], vn = full.mesh_vertnum[m];
  const fa = full.mesh_faceadr[m], fn = full.mesh_facenum[m];
  posChunks.push(Float32Array.from(full.mesh_vert.subarray(3 * va, 3 * (va + vn))));
  idxChunks.push(Uint32Array.from(full.mesh_face.subarray(3 * fa, 3 * (fa + fn))));
  const mat = full.geom_matid[g];
  const rgba = mat >= 0 ? Array.from(full.mat_rgba.subarray(4 * mat, 4 * mat + 4)) : Array.from(full.geom_rgba.subarray(4 * g, 4 * g + 4));
  meshes.push({
    mesh: name(mj.mjtObj.mjOBJ_MESH.value, m),
    body: name(mj.mjtObj.mjOBJ_BODY.value, full.geom_bodyid[g]),
    pos: Array.from(full.geom_pos.subarray(3 * g, 3 * g + 3)),
    quat: Array.from(full.geom_quat.subarray(4 * g, 4 * g + 4)), // MuJoCo order: w x y z
    rgba,
    vertexOffset: vOff, vertexCount: vn, indexOffset: iOff, indexCount: 3 * fn,
  });
  vOff += vn;
  iOff += 3 * fn;
}
full.delete();
const posBytes = vOff * 3 * 4;
const bin = Buffer.alloc(posBytes + iOff * 4);
let o = 0;
for (const c of posChunks) { Buffer.from(c.buffer).copy(bin, o); o += c.byteLength; }
for (const c of idxChunks) { Buffer.from(c.buffer).copy(bin, o); o += c.byteLength; }
const outDir = path.dirname(out);
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, 'visual.bin'), bin);
fs.writeFileSync(path.join(outDir, 'visual.json'), JSON.stringify({
  format: 'ocelot-visual-pack/1', positions: { byteOffset: 0, count: vOff }, indices: { byteOffset: posBytes, count: iOff }, meshes,
}));
console.log(`visual pack: ${meshes.length} meshes, ${vOff} verts, ${iOff / 3} tris (${(bin.length / 1e6).toFixed(2)} MB)`);

// 2) Physics model: same bodies, Panda visual geoms removed (rendered from the pack instead).
FS.writeFile('/work/panda.xml', pandaXml.replace(/<geom[^>]*class="visual"[^>]*\/>/g, '').replace(/<mesh file="([^"]+)\.obj"\/>/g, (tag, n) => (collisionMeshes.has(n) ? tag : '')));
const model = mj.MjModel.mj_loadXML('/work/scene.xml');
mj.mj_saveModel(model, '/work/out.mjb', null);
const mjb = FS.readFile('/work/out.mjb');
fs.writeFileSync(out, mjb);
console.log(`nq=${model.nq} nv=${model.nv} nu=${model.nu} nbody=${model.nbody} ngeom=${model.ngeom} nmesh=${model.nmesh}`);
console.log(`wrote ${path.relative(root, out)} (${(mjb.length / 1e6).toFixed(2)} MB)`);
model.delete();
