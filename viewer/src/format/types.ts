// Types of the bundle format (viewer/FORMAT.md, version 1) as written by scripts/export_viewer.py,
// and of the live stream. JSON shapes first, then the decoded in-memory forms.

export const BUNDLE_FORMAT = 'amc-viewer-bundle';
export const MANIFEST_FORMAT = 'amc-viewer-manifest';
export const LIVE_PROTOCOL = 'amc-live';
export const SUPPORTED_MAJOR = 1;

export type Vec3 = [number, number, number];
/** Position (x, y, z) then unit quaternion (w, x, y, z), MuJoCo's order. */
export type Pose7 = [number, number, number, number, number, number, number];

export type ViewType = 'f32' | 'f64' | 'u16' | 'i16' | 'u32' | 'i8' | 'u8';

export interface ViewJson {
  buffer: string;
  offset: number;
  count: number;
  type: ViewType;
  components: number;
}

export interface BufferJson {
  uri: string;
  byteLength: number;
  encoding: 'gzip' | 'none';
  gzipLength?: number;
  sha256?: string;
}

export type BodyRole = 'world' | 'robot' | 'item' | 'fixture';

export interface BodyJson {
  name: string;
  label: string;
  role: BodyRole;
  parent: number;
  pose: Pose7;
  /** Index in frames.bodies, or -1 when the body never moves. */
  track: number;
  item?: { mass_kg?: number; mass_source?: string; size_m?: Vec3 };
}

export type GeomType = 'sphere' | 'capsule' | 'ellipsoid' | 'cylinder' | 'box' | 'mesh';
export type GeomClass = 'visual' | 'collision' | 'both';

export interface GeomJson {
  name: string;
  type: GeomType;
  body: number;
  pos: Vec3;
  quat: [number, number, number, number];
  size: Vec3;
  rgba: [number, number, number, number];
  class: GeomClass;
  group: number;
  specular: number;
  shininess: number;
  mesh?: number;
}

export interface MeshJson {
  name: string;
  vertexCount: number;
  triangleCount: number;
  positions: ViewJson & { min: Vec3; max: Vec3; encoding: 'unorm16-bounds' };
  normals: ViewJson & { encoding: 'oct-snorm16' };
  indices: ViewJson;
}

export interface LimitsJson {
  lower: number[];
  upper: number[];
  source: string;
}

export interface ChannelJson {
  id: string;
  label: string;
  unit: string;
  quantity: string;
  source: string;
  rateHz: number;
  time: ViewJson;
  values: ViewJson;
  limits: LimitsJson | null;
  peaks?: { absMax: number[]; tAbsMax: number[] };
}

export type EventKind = 'grasp' | 'release' | 'stop' | 'contact' | 'fault' | 'note' | 'phase';

export interface EventJson {
  t: number;
  kind: EventKind;
  label: string;
  item?: string;
  t_end?: number;
}

export interface AnnotationJson {
  label: string;
  value: number;
  unit: string;
  reference?: { label: string; value: number };
  t?: number;
}

export interface TargetJson {
  kind: 'pick' | 'place' | 'via';
  label: string;
  pose: Pose7;
}

export interface BundleJson {
  format: string;
  version: number;
  id: string;
  title: string;
  description: string;
  units: { length: string; time: string; angle: string };
  up: Vec3;
  provenance: {
    exporter: string;
    mujoco: string;
    producer: string;
    model: { file: string; sha256: string };
    log: { file: string; sha256: string; rows: number; rateHz: number; duration: number };
    notes: string[];
  };
  time: { start: number; end: number };
  buffers: BufferJson[];
  scene: {
    bodies: BodyJson[];
    joints: { name: string; label: string; type: string }[];
    geoms: GeomJson[];
    meshes: MeshJson[];
    ground: { z: number; geom: string } | null;
    bounds: { min: Vec3; max: Vec3 };
  };
  frames: {
    count: number;
    nominalRateHz: number;
    time: ViewJson;
    bodies: number[];
    poses: ViewJson;
    tool?: ViewJson;
    toolSite?: string;
    source: string;
  };
  channels: ChannelJson[];
  events: EventJson[];
  annotations: AnnotationJson[];
  targets: TargetJson[];
  overlays: {
    tree?: { segments: ViewJson; tree: ViewJson; edgeCount: number; source: string };
    path?: { points: ViewJson; waypoints: ViewJson; source: string };
  };
}

export interface ManifestEntry {
  id: string;
  title: string;
  description: string;
  bundle: string;
  duration: number;
  gzipBytes: number;
}

export interface ManifestJson {
  format: string;
  version: number;
  scenarios: ManifestEntry[];
}

// ---------------------------------------------------------------------------------------------
// Decoded forms
// ---------------------------------------------------------------------------------------------

export interface DecodedMesh {
  name: string;
  positions: Float32Array; // xyz per vertex, metres, mesh frame
  normals: Float32Array; // unit xyz per vertex
  indices: Uint16Array | Uint32Array;
}

export interface SceneData {
  bodies: BodyJson[];
  joints: { name: string; label: string; type: string }[];
  geoms: GeomJson[];
  meshes: DecodedMesh[];
  ground: { z: number } | null;
  bounds: { min: Vec3; max: Vec3 };
  /** Body indices whose pose comes from the stream, in pose order. */
  tracked: number[];
  toolSite: string | null;
}

export interface ChannelMeta {
  id: string;
  label: string;
  unit: string;
  quantity: string;
  source: string;
  limits: LimitsJson | null;
  peaks?: { absMax: number[]; tAbsMax: number[] };
}

export interface Overlays {
  /** Line segments, 2 points of xyz each (flat). */
  tree?: { segments: Float32Array; tree: Uint8Array; edgeCount: number; source: string };
  path?: { points: Float32Array; waypoints: Float32Array; source: string };
}

// ---------------------------------------------------------------------------------------------
// Live stream (FORMAT.md, "Live stream")
// ---------------------------------------------------------------------------------------------

export type LiveState =
  | 'idle'
  | 'planning'
  | 'moving'
  | 'stopping'
  | 'fault'
  | 'estop'
  | 'recovering'
  | (string & {});

export interface LiveHello {
  type: 'hello';
  protocol: string;
  version: number;
  source: string;
  server?: string;
  scene: { bundle: string };
  bodies: string[];
  tool?: boolean;
  channels: { id: string; label?: string; unit?: string; limits?: LimitsJson | null; source?: string }[];
  items?: string[];
  commands?: string[];
}

export interface LiveStateMsg {
  type: 'state';
  t: number;
  poses: number[];
  tool?: number[];
  ch?: Record<string, number[]>;
}

export interface LiveStatus {
  type: 'status';
  t: number;
  state: LiveState;
  loop?: { rate_hz: number; jitter_p50_us: number; jitter_max_us: number; period_us?: number };
  job?: { id: string; item: string; phase: string; progress: number } | null;
  fault?: string | null;
}

export interface LiveEvent extends EventJson {
  type: 'event';
}

export interface LiveAck {
  type: 'ack';
  id: string;
  cmd: string;
  job?: string;
}

export interface LiveError {
  type: 'error';
  id: string | null;
  cmd: string | null;
  code: string;
  message: string;
}

export type LiveServerMessage = LiveHello | LiveStateMsg | LiveStatus | LiveEvent | LiveAck | LiveError;

export type LiveCommand =
  | { cmd: 'send_job'; args: { item: string } }
  | { cmd: 'stop' }
  | { cmd: 'estop' }
  | { cmd: 'reset' };
