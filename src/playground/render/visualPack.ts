import * as THREE from 'three';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';

/** Compact visual meshes produced by tools/build-model.mjs (visual.json + visual.bin). */
export interface VisualPack {
  format: 'ocelot-visual-pack/1' | 'ocelot-visual-pack/2';
  positions: { byteOffset: number; count: number };
  /** v2 only: per-vertex texture coordinates. */
  uvs?: { byteOffset: number; count: number };
  indices: { byteOffset: number; count: number };
  meshes: {
    mesh: string;
    body: string;
    pos: number[];
    quat: number[]; // w x y z
    rgba: number[];
    /** v2 only: texture image relative to public/playground/. */
    texture?: string;
    vertexOffset: number;
    vertexCount: number;
    indexOffset: number;
    indexCount: number;
  }[];
}

export async function loadVisualPack(url: URL): Promise<{ pack: VisualPack; bin: ArrayBuffer }> {
  const pack: VisualPack = await fetch(url).then((r) => r.json());
  const bin = await fetch(new URL(url.pathname.replace(/\.json$/, '.bin'), url)).then((r) => r.arrayBuffer());
  return { pack, bin };
}

/** Build one geometry per pack entry, with crease-aware normals so machined edges stay sharp. */
export function buildPackGeometry(pack: VisualPack, bin: ArrayBuffer, i: number): THREE.BufferGeometry {
  const m = pack.meshes[i];
  const pos = new Float32Array(bin, pack.positions.byteOffset + m.vertexOffset * 12, m.vertexCount * 3);
  const idx = new Uint32Array(bin, pack.indices.byteOffset + m.indexOffset * 4, m.indexCount);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos.slice(), 3));
  g.setIndex(new THREE.BufferAttribute(idx.slice(), 1));
  if (pack.uvs) {
    const uv = new Float32Array(bin, pack.uvs.byteOffset + m.vertexOffset * 8, m.vertexCount * 2);
    g.setAttribute('uv', new THREE.BufferAttribute(uv.slice(), 2));
    g.computeVertexNormals(); // scanned meshes are smooth; keep the index (and UVs) intact
    return g;
  }
  const creased = toCreasedNormals(g, THREE.MathUtils.degToRad(35));
  g.dispose();
  return creased;
}
