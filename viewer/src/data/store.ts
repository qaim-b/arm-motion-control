// One store for both data sources. A recorded run fills it once; a live stream appends to it.
// Everything the viewer draws is read from here at the playback time.

import type { DecodedRun } from '../format/parse';
import type { AnnotationJson, ChannelMeta, EventJson, Overlays, SceneData, TargetJson } from '../format/types';

/** Time-major samples of fixed width with a growable buffer. Times are increasing. */
export class Series {
  times: Float64Array;
  values: Float32Array;
  count = 0;

  constructor(
    readonly width: number,
    capacity = 256,
  ) {
    this.times = new Float64Array(capacity);
    this.values = new Float32Array(capacity * width);
  }

  static from(times: ArrayLike<number>, values: Float32Array, width: number): Series {
    const s = new Series(width, Math.max(1, times.length));
    for (let i = 0; i < times.length; i++) s.times[i] = times[i];
    s.values.set(values.subarray(0, times.length * width));
    s.count = times.length;
    return s;
  }

  get start(): number {
    return this.count ? this.times[0] : 0;
  }

  get end(): number {
    return this.count ? this.times[this.count - 1] : 0;
  }

  push(t: number, v: ArrayLike<number>): void {
    if (this.count && t <= this.times[this.count - 1]) return; // out of order or repeated: drop
    if (this.count === this.times.length) {
      const cap = this.times.length * 2;
      const nt = new Float64Array(cap);
      nt.set(this.times);
      const nv = new Float32Array(cap * this.width);
      nv.set(this.values);
      this.times = nt;
      this.values = nv;
    }
    this.times[this.count] = t;
    const o = this.count * this.width;
    for (let k = 0; k < this.width; k++) this.values[o + k] = v[k] ?? NaN;
    this.count++;
  }

  /** Drops samples older than `t`, keeping one before it so interpolation still works. */
  trimBefore(t: number): void {
    const i = this.indexAtOrBefore(t);
    if (i <= 0) return;
    this.times.copyWithin(0, i, this.count);
    this.values.copyWithin(0, i * this.width, this.count * this.width);
    this.count -= i;
  }

  /** Largest i with times[i] <= t, or -1 if t is before the first sample. */
  indexAtOrBefore(t: number): number {
    let lo = 0;
    let hi = this.count - 1;
    if (hi < 0 || t < this.times[0]) return -1;
    if (t >= this.times[hi]) return hi;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (this.times[mid] <= t) lo = mid;
      else hi = mid;
    }
    return lo;
  }

  /** Bracketing samples and blend factor for time t (clamped to the ends). */
  bracket(t: number): { i: number; j: number; a: number } {
    if (this.count === 0) return { i: -1, j: -1, a: 0 };
    const i = this.indexAtOrBefore(t);
    if (i < 0) return { i: 0, j: 0, a: 0 };
    if (i >= this.count - 1) return { i: this.count - 1, j: this.count - 1, a: 0 };
    const t0 = this.times[i];
    const t1 = this.times[i + 1];
    return { i, j: i + 1, a: t1 > t0 ? (t - t0) / (t1 - t0) : 0 };
  }

  /** Linear interpolation of all columns at t into out. */
  sample(t: number, out: Float32Array | number[]): boolean {
    const { i, j, a } = this.bracket(t);
    if (i < 0) return false;
    const oi = i * this.width;
    const oj = j * this.width;
    for (let k = 0; k < this.width; k++) out[k] = this.values[oi + k] * (1 - a) + this.values[oj + k] * a;
    return true;
  }

  /** Value of column k at sample i. */
  at(i: number, k: number): number {
    return this.values[i * this.width + k];
  }
}

export interface StoreChannel {
  meta: ChannelMeta;
  series: Series;
}

export class RunStore {
  readonly frames: Series;
  readonly tool: Series | null;
  readonly channels = new Map<string, StoreChannel>();
  events: EventJson[] = [];
  annotations: AnnotationJson[] = [];
  targets: TargetJson[] = [];
  overlays: Overlays = {};
  /** Bumped on every change; views compare it to know when to redraw. */
  revision = 0;

  constructor(
    readonly scene: SceneData,
    hasTool: boolean,
  ) {
    this.frames = new Series(scene.tracked.length * 7, 1024);
    this.tool = hasTool ? new Series(3, 1024) : null;
  }

  static fromRun(run: DecodedRun): RunStore {
    const store = new RunStore(run.scene, run.frames.tool !== null);
    const B = run.frames.bodies;
    (store as { frames: Series }).frames = Series.from(run.frames.time, run.frames.poses, B * 7);
    if (run.frames.tool) (store as { tool: Series | null }).tool = Series.from(run.frames.time, run.frames.tool, 3);
    for (const c of run.channels) {
      store.channels.set(c.meta.id, { meta: c.meta, series: Series.from(c.time, c.values, c.joints) });
    }
    store.events = run.events;
    store.annotations = run.annotations;
    store.targets = run.targets;
    store.overlays = run.overlays;
    store.revision++;
    return store;
  }

  get start(): number {
    return this.frames.start;
  }

  get end(): number {
    return this.frames.end;
  }

  get jointCount(): number {
    return this.scene.joints.length;
  }

  addChannel(meta: ChannelMeta): StoreChannel {
    const existing = this.channels.get(meta.id);
    if (existing) return existing;
    const ch = { meta, series: new Series(this.jointCount, 1024) };
    this.channels.set(meta.id, ch);
    return ch;
  }

  addEvent(e: EventJson): void {
    this.events.push(e);
    this.events.sort((a, b) => a.t - b.t);
    this.revision++;
  }

  /** Interpolated pose of every tracked body at t: position lerp, quaternion nlerp. */
  posesAt(t: number, out: Float32Array): boolean {
    const f = this.frames;
    const { i, j, a } = f.bracket(t);
    if (i < 0) return false;
    const B = this.scene.tracked.length;
    for (let b = 0; b < B; b++) {
      const oi = i * f.width + b * 7;
      const oj = j * f.width + b * 7;
      const o = b * 7;
      for (let k = 0; k < 3; k++) out[o + k] = f.values[oi + k] * (1 - a) + f.values[oj + k] * a;
      // Shortest-arc nlerp (frames are 1/60 s apart, so the arc is tiny and nlerp equals slerp).
      let dot = 0;
      for (let k = 3; k < 7; k++) dot += f.values[oi + k] * f.values[oj + k];
      const s = dot < 0 ? -1 : 1;
      let n = 0;
      for (let k = 3; k < 7; k++) {
        const v = f.values[oi + k] * (1 - a) + s * f.values[oj + k] * a;
        out[o + k] = v;
        n += v * v;
      }
      n = Math.sqrt(n) || 1;
      for (let k = 3; k < 7; k++) out[o + k] /= n;
    }
    return true;
  }

  /** Drops data older than keepSeconds before the newest frame (live buffer). */
  trim(keepSeconds: number): void {
    const cutoff = this.end - keepSeconds;
    if (cutoff <= this.start) return;
    this.frames.trimBefore(cutoff);
    this.tool?.trimBefore(cutoff);
    for (const c of this.channels.values()) c.series.trimBefore(cutoff);
    this.events = this.events.filter((e) => (e.t_end ?? e.t) >= cutoff);
  }
}
