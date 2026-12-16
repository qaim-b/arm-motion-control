// Bundle parsing and decoding: JSON checks with precise error messages, typed-array views into
// the (already gunzipped) buffers, and mesh dequantisation. Pure functions, no DOM, no fetch.

import {
  BUNDLE_FORMAT,
  MANIFEST_FORMAT,
  SUPPORTED_MAJOR,
  type AnnotationJson,
  type BundleJson,
  type ChannelMeta,
  type DecodedMesh,
  type EventJson,
  type ManifestJson,
  type MeshJson,
  type Overlays,
  type SceneData,
  type TargetJson,
  type ViewJson,
} from './types';

export class FormatError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'FormatError';
  }
}

type Json = Record<string, unknown>;

function isObj(v: unknown): v is Json {
  return typeof v === 'object' && v !== null && !Array.isArray(v);
}

function need(cond: unknown, where: string, msg: string): asserts cond {
  if (!cond) throw new FormatError(`${where}: ${msg}`);
}

function needArray(o: Json, key: string, where: string): unknown[] {
  const v = o[key];
  need(Array.isArray(v), `${where}.${key}`, 'missing or not a list');
  return v as unknown[];
}

function needNumber(o: Json, key: string, where: string): number {
  const v = o[key];
  need(typeof v === 'number' && Number.isFinite(v), `${where}.${key}`, 'missing or not a number');
  return v as number;
}

function needObj(o: Json, key: string, where: string): Json {
  const v = o[key];
  need(isObj(v), `${where}.${key}`, 'missing or not an object');
  return v as Json;
}

/** Checks the envelope and the parts every bundle has. Optional parts are checked when read. */
export function checkBundleJson(raw: unknown, where = 'bundle.json'): BundleJson {
  need(isObj(raw), where, 'is not a JSON object');
  need(
    raw.format === BUNDLE_FORMAT,
    `${where}.format`,
    `expected "${BUNDLE_FORMAT}", got ${JSON.stringify(raw.format)}`,
  );
  const version = needNumber(raw, 'version', where);
  need(
    Math.floor(version) === SUPPORTED_MAJOR,
    `${where}.version`,
    `version ${version} is not supported by this viewer (it reads ${SUPPORTED_MAJOR}.x)`,
  );
  const time = needObj(raw, 'time', where);
  needNumber(time, 'start', `${where}.time`);
  needNumber(time, 'end', `${where}.time`);
  const scene = needObj(raw, 'scene', where);
  needArray(scene, 'bodies', `${where}.scene`);
  needArray(scene, 'geoms', `${where}.scene`);
  needArray(scene, 'meshes', `${where}.scene`);
  needArray(scene, 'joints', `${where}.scene`);
  needObj(scene, 'bounds', `${where}.scene`);
  const buffers = needArray(raw, 'buffers', where);
  buffers.forEach((b, i) => {
    need(isObj(b) && typeof b.uri === 'string', `${where}.buffers[${i}]`, 'needs a uri');
    const uri = String((b as Json).uri);
    need(
      !uri.includes('..') && !uri.includes('/') && !/^[a-z]+:/i.test(uri),
      `${where}.buffers[${i}].uri`,
      'must be a file name next to bundle.json',
    );
  });
  const frames = needObj(raw, 'frames', where);
  needNumber(frames, 'count', `${where}.frames`);
  needArray(frames, 'bodies', `${where}.frames`);
  for (const key of ['channels', 'events', 'annotations', 'targets']) {
    if (raw[key] === undefined) raw[key] = [];
    needArray(raw, key, where);
  }
  if (raw.overlays === undefined) raw.overlays = {};
  needObj(raw, 'overlays', where);
  return raw as unknown as BundleJson;
}

export function checkManifestJson(raw: unknown, where = 'manifest.json'): ManifestJson {
  need(isObj(raw), where, 'is not a JSON object');
  need(raw.format === MANIFEST_FORMAT, `${where}.format`, `expected "${MANIFEST_FORMAT}"`);
  const version = needNumber(raw, 'version', where);
  need(
    Math.floor(version) === SUPPORTED_MAJOR,
    `${where}.version`,
    `version ${version} is not supported`,
  );
  const list = needArray(raw, 'scenarios', where);
  list.forEach((s, i) => {
    need(
      isObj(s) && typeof s.id === 'string' && typeof s.bundle === 'string',
      `${where}.scenarios[${i}]`,
      'needs id and bundle',
    );
  });
  return raw as unknown as ManifestJson;
}

// ---------------------------------------------------------------------------------------------
// Views
// ---------------------------------------------------------------------------------------------

const CTORS = {
  f32: Float32Array,
  f64: Float64Array,
  u16: Uint16Array,
  i16: Int16Array,
  u32: Uint32Array,
  i8: Int8Array,
  u8: Uint8Array,
} as const;

type Ctors = typeof CTORS;

export type BufferMap = Map<string, ArrayBuffer>;

/** Typed array over a view's bytes. Copies only if the offset is misaligned for the type. */
export function readView<K extends keyof Ctors>(
  buffers: BufferMap,
  view: ViewJson,
  expect: K,
  where: string,
): InstanceType<Ctors[K]> {
  need(isObj(view), where, 'missing view');
  need(view.type === expect, where, `expected type ${expect}, got ${String(view.type)}`);
  const buf = buffers.get(view.buffer);
  need(buf, where, `buffer "${view.buffer}" was not loaded`);
  const Ctor = CTORS[expect];
  const n = view.count * view.components;
  need(Number.isInteger(n) && n >= 0, where, 'bad count or components');
  const bytes = n * Ctor.BYTES_PER_ELEMENT;
  need(
    view.offset >= 0 && view.offset + bytes <= buf.byteLength,
    where,
    `bytes ${view.offset}..${view.offset + bytes} are outside buffer "${view.buffer}" (${buf.byteLength} bytes)`,
  );
  if (view.offset % Ctor.BYTES_PER_ELEMENT === 0) {
    return new Ctor(buf, view.offset, n) as InstanceType<Ctors[K]>;
  }
  return new Ctor(buf.slice(view.offset, view.offset + bytes)) as InstanceType<Ctors[K]>;
}

function readIndexView(buffers: BufferMap, view: ViewJson, where: string): Uint16Array | Uint32Array {
  if (view.type === 'u16') return readView(buffers, view, 'u16', where);
  return readView(buffers, view, 'u32', where);
}

// ---------------------------------------------------------------------------------------------
// Meshes
// ---------------------------------------------------------------------------------------------

/** unorm16 positions over the mesh's bounds -> metres. */
export function dequantisePositions(q: Uint16Array, min: number[], max: number[]): Float32Array {
  const out = new Float32Array(q.length);
  const s0 = (max[0] - min[0]) / 65535;
  const s1 = (max[1] - min[1]) / 65535;
  const s2 = (max[2] - min[2]) / 65535;
  for (let i = 0; i < q.length; i += 3) {
    out[i] = min[0] + q[i] * s0;
    out[i + 1] = min[1] + q[i + 1] * s1;
    out[i + 2] = min[2] + q[i + 2] * s2;
  }
  return out;
}

/** Octahedral snorm16 (x, y) -> unit normals. */
export function octDecode(e: Int16Array): Float32Array {
  const n = e.length / 2;
  const out = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) {
    let x = e[2 * i] / 32767;
    let y = e[2 * i + 1] / 32767;
    const z = 1 - Math.abs(x) - Math.abs(y);
    const t = Math.max(-z, 0);
    x += x >= 0 ? -t : t;
    y += y >= 0 ? -t : t;
    const len = Math.hypot(x, y, z) || 1;
    out[3 * i] = x / len;
    out[3 * i + 1] = y / len;
    out[3 * i + 2] = z / len;
  }
  return out;
}

export function decodeMesh(m: MeshJson, buffers: BufferMap, where: string): DecodedMesh {
  need(m.positions?.encoding === 'unorm16-bounds', `${where}.positions`, 'unknown encoding');
  need(m.normals?.encoding === 'oct-snorm16', `${where}.normals`, 'unknown encoding');
  const q = readView(buffers, m.positions, 'u16', `${where}.positions`);
  const e = readView(buffers, m.normals, 'i16', `${where}.normals`);
  const indices = readIndexView(buffers, m.indices, `${where}.indices`);
  need(
    q.length === m.vertexCount * 3 && e.length === m.vertexCount * 2,
    where,
    'vertexCount does not match the position and normal views',
  );
  need(indices.length === m.triangleCount * 3, where, 'triangleCount does not match the index view');
  let maxIndex = 0;
  for (let i = 0; i < indices.length; i++) if (indices[i] > maxIndex) maxIndex = indices[i];
  need(indices.length === 0 || maxIndex < m.vertexCount, where, `index ${maxIndex} is out of range`);
  return {
    name: m.name,
    positions: dequantisePositions(q, m.positions.min, m.positions.max),
    normals: octDecode(e),
    indices,
  };
}

// ---------------------------------------------------------------------------------------------
// Whole bundle
// ---------------------------------------------------------------------------------------------

export interface DecodedChannel {
  meta: ChannelMeta;
  time: Float32Array;
  /** count x joints, time-major. */
  values: Float32Array;
  joints: number;
}

export interface DecodedRun {
  json: BundleJson;
  scene: SceneData;
  frames: { time: Float32Array; poses: Float32Array; tool: Float32Array | null; bodies: number };
  channels: DecodedChannel[];
  events: EventJson[];
  annotations: AnnotationJson[];
  targets: TargetJson[];
  overlays: Overlays;
}

export function decodeScene(json: BundleJson, buffers: BufferMap): SceneData {
  const sc = json.scene;
  const nb = sc.bodies.length;
  sc.geoms.forEach((g, i) => {
    need(Number.isInteger(g.body) && g.body >= 0 && g.body < nb, `scene.geoms[${i}].body`, 'out of range');
    if (g.type === 'mesh') {
      need(
        g.mesh !== undefined && g.mesh >= 0 && g.mesh < sc.meshes.length,
        `scene.geoms[${i}].mesh`,
        'out of range',
      );
    }
  });
  const tracked = json.frames.bodies;
  tracked.forEach((b, i) =>
    need(
      b >= 0 && b < nb && sc.bodies[b].track === i,
      `frames.bodies[${i}]`,
      'does not match scene.bodies[].track',
    ),
  );
  return {
    bodies: sc.bodies,
    joints: sc.joints,
    geoms: sc.geoms,
    meshes: sc.meshes.map((m, i) => decodeMesh(m, buffers, `scene.meshes[${i}]`)),
    ground: sc.ground,
    bounds: sc.bounds,
    tracked,
    toolSite: json.frames.toolSite ?? null,
  };
}

export function decodeBundle(json: BundleJson, buffers: BufferMap): DecodedRun {
  const scene = decodeScene(json, buffers);
  const fr = json.frames;
  const time = readView(buffers, fr.time, 'f32', 'frames.time');
  need(time.length === fr.count, 'frames.time', `has ${time.length} values, frames.count is ${fr.count}`);
  for (let i = 1; i < time.length; i++) {
    need(time[i] > time[i - 1], 'frames.time', `not increasing at frame ${i}`);
  }
  const poses = readView(buffers, fr.poses, 'f32', 'frames.poses');
  need(poses.length === fr.count * fr.bodies.length * 7, 'frames.poses', 'size is not count x bodies x 7');
  let tool: Float32Array | null = null;
  if (fr.tool) {
    tool = readView(buffers, fr.tool, 'f32', 'frames.tool');
    need(tool.length === fr.count * 3, 'frames.tool', 'size is not count x 3');
  }
  const nj = scene.joints.length;
  const channels = json.channels.map((c, i): DecodedChannel => {
    const where = `channels[${i}] (${c.id})`;
    const t = readView(buffers, c.time, 'f32', `${where}.time`);
    const v = readView(buffers, c.values, 'f32', `${where}.values`);
    need(c.values.components === nj, where, `has ${c.values.components} joints, the scene has ${nj}`);
    need(v.length === t.length * nj, where, 'values do not match time');
    if (c.limits) {
      need(
        c.limits.lower?.length === nj && c.limits.upper?.length === nj,
        `${where}.limits`,
        `needs ${nj} lower and ${nj} upper values`,
      );
    }
    return {
      meta: {
        id: c.id,
        label: c.label,
        unit: c.unit,
        quantity: c.quantity,
        source: c.source,
        limits: c.limits,
        peaks: c.peaks,
      },
      time: t,
      values: v,
      joints: nj,
    };
  });
  const overlays: Overlays = {};
  if (json.overlays.tree) {
    const tr = json.overlays.tree;
    const seg = readView(buffers, tr.segments, 'f32', 'overlays.tree.segments');
    const ids = readView(buffers, tr.tree, 'u8', 'overlays.tree.tree');
    need(seg.length === ids.length * 6, 'overlays.tree', 'segments and tree ids differ in length');
    overlays.tree = { segments: seg, tree: ids, edgeCount: tr.edgeCount, source: tr.source };
  }
  if (json.overlays.path) {
    const pa = json.overlays.path;
    overlays.path = {
      points: readView(buffers, pa.points, 'f32', 'overlays.path.points'),
      waypoints: readView(buffers, pa.waypoints, 'f32', 'overlays.path.waypoints'),
      source: pa.source,
    };
  }
  const events = [...json.events].sort((a, b) => a.t - b.t);
  return {
    json,
    scene,
    frames: { time, poses, tool, bodies: fr.bodies.length },
    channels,
    events,
    annotations: json.annotations,
    targets: json.targets,
    overlays,
  };
}
