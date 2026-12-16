// Test helpers: read a bundle from disk (Node), and build small fixture bundles in memory.
// Fixture data lives only in tests and is named as such.

import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { gunzipSync } from 'node:zlib';
import { checkBundleJson, decodeBundle, decodeScene, type BufferMap } from '../../src/format/parse';
import type { BundleJson, SceneData } from '../../src/format/types';

export const SEED0_DIR = join(__dirname, '../../public/data/seed0');

export function readBundleFromDisk(dir: string): { json: BundleJson; buffers: BufferMap } {
  const json = checkBundleJson(JSON.parse(readFileSync(join(dir, 'bundle.json'), 'utf8')));
  const buffers: BufferMap = new Map();
  for (const b of json.buffers) {
    const raw = gunzipSync(readFileSync(join(dir, b.uri)));
    buffers.set(b.uri, raw.buffer.slice(raw.byteOffset, raw.byteOffset + raw.byteLength) as ArrayBuffer);
  }
  return { json, buffers };
}

export function decodeFromDisk(dir: string) {
  const { json, buffers } = readBundleFromDisk(dir);
  return decodeBundle(json, buffers);
}

export async function sceneFromDisk(url: string): Promise<{ scene: SceneData }> {
  // url is .../data/<id>/bundle.json; map it onto public/.
  const m = /data\/([^/]+)\/bundle\.json$/.exec(url);
  if (!m) throw new Error(`unexpected scene url ${url}`);
  const { json, buffers } = readBundleFromDisk(join(__dirname, '../../public/data', m[1]));
  return { scene: decodeScene(json, buffers) };
}

/** Little-endian byte writer for fixture buffers (4-byte aligned views, like the exporter). */
export class FixtureBuffer {
  private parts: Uint8Array[] = [];
  size = 0;
  constructor(readonly uri: string) {}
  add(arr: Float32Array | Uint16Array | Int16Array | Uint32Array | Uint8Array, type: string, components: number) {
    const bytes = new Uint8Array(arr.buffer, arr.byteOffset, arr.byteLength);
    const pad = (4 - (bytes.length % 4)) % 4;
    const offset = this.size;
    this.parts.push(bytes, new Uint8Array(pad));
    this.size += bytes.length + pad;
    return { buffer: this.uri, offset, count: arr.length / components, type: type as 'f32', components };
  }
  bytes(): ArrayBuffer {
    const out = new Uint8Array(this.size);
    let o = 0;
    for (const p of this.parts) {
      out.set(p, o);
      o += p.length;
    }
    return out.buffer;
  }
}

/**
 * A fixture bundle: one tracked body with a box geom and a single-triangle mesh, 3 frames,
 * one 2-joint channel with limits, two events.
 */
export function fixtureBundle(): { json: BundleJson; buffers: BufferMap } {
  const buf = new FixtureBuffer('fixture.bin');
  // Mesh: one triangle in the z = 0 plane, normals +z.
  const pos = new Uint16Array([0, 0, 0, 65535, 0, 0, 0, 65535, 0]);
  const nrm = new Int16Array([0, 0, 0, 0, 0, 0]); // oct (0, 0) is +z
  const idx = new Uint16Array([0, 1, 2, 0]); // padded to 4 entries? no: count is 3
  const positions = buf.add(pos, 'u16', 3);
  const normals = buf.add(nrm, 'i16', 2);
  const indices = buf.add(idx.subarray(0, 3), 'u16', 1);
  const time = buf.add(new Float32Array([0, 0.5, 1]), 'f32', 1);
  const s = Math.SQRT1_2;
  // Body moves along x and turns 90 degrees about z between frame 0 and 2.
  const poses = buf.add(new Float32Array([0, 0, 0, 1, 0, 0, 0, 0.5, 0, 0, Math.cos(Math.PI / 8), 0, 0, Math.sin(Math.PI / 8), 1, 0, 0, s, 0, 0, s]), 'f32', 7);
  const tool = buf.add(new Float32Array([0, 0, 0, 0.5, 0, 0, 1, 0, 0]), 'f32', 3);
  const ctime = buf.add(new Float32Array([0, 0.25, 0.5, 0.75, 1]), 'f32', 1);
  const cvals = buf.add(new Float32Array([0, 0, 1, -1, 2, -2, 1, -1, 0, 0]), 'f32', 2);
  const json = {
    format: 'amc-viewer-bundle',
    version: 1,
    id: 'fixture',
    title: 'Fixture bundle',
    description: 'test data',
    units: { length: 'm', time: 's', angle: 'rad' },
    up: [0, 0, 1],
    provenance: { exporter: 'test', mujoco: '-', producer: '', model: { file: 'x', sha256: '0' }, log: { file: 'x', sha256: '0', rows: 3, rateHz: 2, duration: 1 }, notes: [] },
    time: { start: 0, end: 1 },
    buffers: [{ uri: 'fixture.bin', byteLength: buf.size, encoding: 'none' }],
    scene: {
      bodies: [
        { name: 'world', label: '', role: 'world', parent: 0, pose: [0, 0, 0, 1, 0, 0, 0], track: -1 },
        { name: 'link', label: 'Link', role: 'robot', parent: 0, pose: [0, 0, 0, 1, 0, 0, 0], track: 0 },
      ],
      joints: [
        { name: 'a', label: 'A', type: 'hinge' },
        { name: 'b', label: 'B', type: 'hinge' },
      ],
      geoms: [
        { name: 'box', type: 'box', body: 1, pos: [0, 0, 0], quat: [1, 0, 0, 0], size: [0.1, 0.1, 0.1], rgba: [0.5, 0.5, 0.5, 1], class: 'both', group: 0, specular: 0.5, shininess: 0.5 },
        { name: 'tri', type: 'mesh', body: 1, pos: [0, 0, 0], quat: [1, 0, 0, 0], size: [0, 0, 0], rgba: [0.2, 0.3, 0.4, 1], class: 'visual', group: 2, specular: 0.5, shininess: 0.5, mesh: 0 },
      ],
      meshes: [
        {
          name: 'tri',
          vertexCount: 3,
          triangleCount: 1,
          positions: { ...positions, min: [0, 0, 0], max: [2, 4, 0], encoding: 'unorm16-bounds' },
          normals: { ...normals, encoding: 'oct-snorm16' },
          indices,
        },
      ],
      ground: { z: -1, geom: 'floor' },
      bounds: { min: [-1, -1, -1], max: [1, 1, 1] },
    },
    frames: { count: 3, nominalRateHz: 2, time, bodies: [1], poses, tool, toolSite: 'tcp', source: 'fixture' },
    channels: [
      { id: 'qd', label: 'Joint velocity', unit: 'rad/s', quantity: 'velocity', source: 'fixture', rateHz: 4, time: ctime, values: cvals, limits: { lower: [-2, -2], upper: [2, 2], source: 'fixture' } },
    ],
    events: [
      { t: 0.8, kind: 'release', label: 'Release' },
      { t: 0.2, kind: 'grasp', label: 'Grasp' },
    ],
    annotations: [],
    targets: [],
    overlays: {},
  };
  const buffers: BufferMap = new Map([['fixture.bin', buf.bytes()]]);
  return { json: checkBundleJson(json), buffers };
}
