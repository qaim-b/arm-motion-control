// The one clock. The scene, the plots, the readouts and the timeline all read `t` from here.

export const SPEEDS = [0.25, 0.5, 1, 2, 4] as const;
export const MIN_SPEED = SPEEDS[0];
export const MAX_SPEED = SPEEDS[SPEEDS.length - 1];

export class Playback {
  t = 0;
  playing = false;
  speed = 1;
  /** Recorded runs loop by default so a demo keeps moving. */
  loop = true;
  /** Live mode: stick to the newest sample. */
  follow = false;
  live = false;
  start = 0;
  end = 0;
  private listeners = new Set<() => void>();

  onChange(fn: () => void): () => void {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  }

  private emit(): void {
    for (const fn of this.listeners) fn();
  }

  get duration(): number {
    return Math.max(0, this.end - this.start);
  }

  get atEnd(): boolean {
    return this.t >= this.end - 1e-9;
  }

  setRange(start: number, end: number): void {
    this.start = start;
    this.end = Math.max(start, end);
    if (this.follow) this.t = this.end;
    else this.t = clamp(this.t, this.start, this.end);
    this.emit();
  }

  seek(t: number): void {
    this.t = clamp(t, this.start, this.end);
    if (this.live) this.follow = this.atEnd && this.playing;
    this.emit();
  }

  play(): void {
    if (!this.live && this.atEnd) this.t = this.start;
    this.playing = true;
    this.emit();
  }

  pause(): void {
    this.playing = false;
    this.follow = false;
    this.emit();
  }

  toggle(): void {
    if (this.playing) this.pause();
    else this.play();
  }

  /** Live mode: jump to the newest sample and stay there. */
  goLive(): void {
    this.follow = true;
    this.playing = true;
    this.t = this.end;
    this.emit();
  }

  setSpeed(s: number): void {
    this.speed = clamp(s, MIN_SPEED, MAX_SPEED);
    this.emit();
  }

  /** Next or previous speed in SPEEDS. */
  stepSpeed(dir: 1 | -1): void {
    const i = SPEEDS.findIndex((s) => s >= this.speed - 1e-9);
    const next = SPEEDS[clamp((i < 0 ? SPEEDS.length - 1 : i) + dir, 0, SPEEDS.length - 1)];
    this.setSpeed(next);
  }

  /**
   * Pauses and moves to the next (dir = 1) or previous (dir = -1) frame time. `times` is
   * increasing; `count` limits it (growable live buffers).
   */
  stepFrame(times: ArrayLike<number>, count: number, dir: 1 | -1): void {
    this.playing = false;
    this.follow = false;
    if (count === 0) return;
    const eps = 1e-7;
    let i: number;
    if (dir > 0) {
      i = upperBound(times, count, this.t + eps);
      i = Math.min(i, count - 1);
    } else {
      // The frame before the first one after t - eps is the last one strictly before t.
      i = Math.max(upperBound(times, count, this.t - eps) - 1, 0);
    }
    this.t = clamp(times[i], this.start, this.end);
    this.emit();
  }

  /** Advances by a wall-clock step. Returns true if t changed. */
  tick(dtWall: number): boolean {
    if (!this.playing) return false;
    if (this.follow) {
      if (this.t !== this.end) {
        this.t = this.end;
        return true;
      }
      return false;
    }
    const before = this.t;
    let t = this.t + dtWall * this.speed;
    if (t >= this.end) {
      if (this.live) {
        t = this.end;
        this.follow = true;
      } else if (this.loop && this.duration > 0) {
        t = this.start + ((t - this.start) % this.duration);
      } else {
        t = this.end;
        this.playing = false;
        this.emit();
      }
    }
    this.t = t;
    return this.t !== before;
  }
}

export function clamp(x: number, lo: number, hi: number): number {
  return x < lo ? lo : x > hi ? hi : x;
}

/** First index in [0, count) with times[i] > t (count if none). */
export function upperBound(times: ArrayLike<number>, count: number, t: number): number {
  let lo = 0;
  let hi = count;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (times[mid] > t) hi = mid;
    else lo = mid + 1;
  }
  return lo;
}

/** "3.217 s" style readout with fixed decimals. */
export function formatTime(t: number, decimals = 3): string {
  return `${t.toFixed(decimals)} s`;
}
