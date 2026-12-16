// Channel strips: one row per joint, one column per channel (velocity, torque, ...), like a
// logic analyser. Every trace is drawn in one ink; a limit is a hatched keep-out zone, and the
// parts of a trace within 2 % of its limit are drawn in the limit colour, so a time-optimal
// trajectory riding its limits is visible at a glance. The table cells hold the readouts at
// the cursor time (or the hover time), so the numbers are also readable as a table.

import type { RunStore, StoreChannel } from '../data/store';
import type { StopInfo } from '../core/stops';
import { el } from './dom';

const PREFERRED = ['qd', 'tau', 'q', 'tau_ff', 'qdd', 'e'];

/**
 * Smallest half-range a strip zooms to, per quantity, so a joint that barely moves draws a flat
 * line instead of magnifying differentiation noise to full height.
 */
const MIN_HALF_RANGE: Record<string, number> = {
  position: 0.05,
  velocity: 0.1,
  acceleration: 0.5,
  torque: 1,
  error: 0.001,
};
const RIDE = 0.98;

export interface StripsOptions {
  onSeek: (t: number) => void;
  onScrubStart?: () => void;
  onScrubEnd?: () => void;
}

interface Cell {
  canvas: HTMLCanvasElement;
  value: HTMLElement;
  ch: StoreChannel;
  joint: number;
  cache: HTMLCanvasElement;
  range: [number, number];
}

interface Colours {
  surface: string;
  ink: string;
  rule: string;
  limit: string;
  limitHatch: string;
  cursor: string;
  hover: string;
  stop: string;
  stopFill: string;
  event: string;
}

function readColours(root: HTMLElement): Colours {
  const cs = getComputedStyle(root);
  const v = (name: string, fallback: string) => cs.getPropertyValue(name).trim() || fallback;
  return {
    surface: v('--plot', '#f7f8f5'),
    ink: v('--ink', '#1e262b'),
    rule: v('--rule-soft', '#d9ddd6'),
    limit: v('--limit', '#b4441e'),
    limitHatch: v('--limit-hatch', 'rgba(180, 68, 30, 0.28)'),
    cursor: v('--signal', '#1d5fd1'),
    hover: v('--ink-2', '#4f5b63'),
    stop: v('--stop', '#c8102e'),
    stopFill: v('--stop-fill', 'rgba(200, 16, 46, 0.10)'),
    event: v('--ink-3', '#7d878d'),
  };
}

function decimals(unit: string, span: number): number {
  if (span >= 100) return 1;
  if (span >= 10) return 2;
  if (unit === 'rad' || span < 1) return 3;
  return 2;
}

export class Strips {
  readonly root: HTMLElement;
  private table: HTMLTableElement;
  private caption: HTMLElement;
  private chooser: HTMLElement;
  private axes: HTMLCanvasElement[] = [];
  private cells: Cell[] = [];
  private store: RunStore | null = null;
  private visible: string[] = [];
  private ordered: string[] = [];
  private window: [number, number] = [0, 1];
  private follow = 0; // live: seconds shown, 0 = whole run
  private hoverT: number | null = null;
  private cursorT = 0;
  private cachedRevision = -1;
  private cachedWindow = '';
  private stops: StopInfo[] = [];
  private colours: Colours;
  private dragging = false;
  private decimalsCache = new Map<string, number>();

  constructor(private opts: StripsOptions) {
    this.caption = el('caption', { class: 'visually-hidden' });
    this.table = el('table', { class: 'strips' }, [this.caption]);
    this.chooser = el('div', { class: 'strips-chooser', role: 'group', 'aria-label': 'Channels shown' });
    this.root = el('section', { class: 'rail-section strips-section', 'aria-labelledby': 'strips-title' }, [
      el('div', { class: 'section-head' }, [el('h2', { id: 'strips-title' }, ['Joints']), this.chooser]),
      this.table,
    ]);
    this.colours = readColours(document.documentElement);
    this.table.addEventListener('pointermove', (e) => this.onPointer(e));
    this.table.addEventListener('pointerdown', (e) => this.onPointer(e));
    this.table.addEventListener('pointerup', (e) => this.endDrag(e));
    this.table.addEventListener('pointercancel', (e) => this.endDrag(e));
    this.table.addEventListener('pointerleave', () => {
      if (!this.dragging) this.setHover(null);
    });
    new ResizeObserver(() => this.invalidate()).observe(this.table);
  }

  setStore(store: RunStore, liveWindowSeconds = 0): void {
    this.store = store;
    this.follow = liveWindowSeconds;
    const ids = [...store.channels.keys()];
    const ordered = [...PREFERRED.filter((id) => ids.includes(id)), ...ids.filter((id) => !PREFERRED.includes(id))];
    this.ordered = ordered;
    this.visible = ordered.slice(0, 2);
    this.chooser.replaceChildren(
      ...ordered.map((id) => {
        const ch = store.channels.get(id)!;
        const b = el('button', { type: 'button', class: 'chip', 'data-id': id, 'aria-pressed': String(this.visible.includes(id)), title: `${ch.meta.label}, ${ch.meta.unit}. Source: ${ch.meta.source}` }, [shortLabel(ch.meta.label)]);
        b.addEventListener('click', () => this.toggleChannel(id, b));
        return b;
      }),
    );
    this.chooser.hidden = ordered.length < 2;
    this.root.hidden = ordered.length === 0;
    this.build();
  }

  private toggleChannel(id: string, button: HTMLElement): void {
    const on = this.visible.includes(id);
    if (on && this.visible.length === 1) return; // keep at least one
    const maxCols = window.matchMedia('(max-width: 760px)').matches ? 2 : 3;
    if (!on && this.visible.length >= maxCols) {
      const dropped = this.visible.shift()!;
      this.chooser.querySelector(`[data-id="${dropped}"]`)?.setAttribute('aria-pressed', 'false');
    }
    this.visible = on ? this.visible.filter((v) => v !== id) : [...this.visible, id];
    this.visible.sort((a, b) => this.ordered.indexOf(a) - this.ordered.indexOf(b));
    button.setAttribute('aria-pressed', String(!on));
    this.build();
  }

  private build(): void {
    const store = this.store;
    if (!store) return;
    this.chooser.querySelectorAll('button').forEach((b) => {
      b.setAttribute('aria-pressed', String(this.visible.includes(b.dataset.id ?? '')));
    });
    const chans = this.visible.map((id) => store.channels.get(id)!).filter(Boolean);
    const head = el('tr', {}, [
      el('th', { scope: 'col', class: 'joint-col' }, [el('span', { class: 'visually-hidden' }, ['Joint'])]),
      ...chans.map((c) =>
        el('th', { scope: 'col', title: c.meta.limits ? `Limits: ${c.meta.limits.source}` : 'No limits in the data' }, [
          shortLabel(c.meta.label),
          ' ',
          el('span', { class: 'unit' }, [c.meta.unit]),
        ]),
      ),
    ]);
    this.cells = [];
    const rows = store.scene.joints.map((j, ji) =>
      el('tr', {}, [
        el('th', { scope: 'row' }, [el('span', { class: 'joint-index' }, [String(ji + 1)]), ' ', j.label]),
        ...chans.map((ch) => {
          const canvas = el('canvas', { 'aria-hidden': 'true' });
          const value = el('span', { class: 'readout' }, ['–']);
          this.cells.push({ canvas, value, ch, joint: ji, cache: document.createElement('canvas'), range: [0, 1] });
          return el('td', {}, [canvas, value]);
        }),
      ]),
    );
    this.axes = chans.map(() => el('canvas', { 'aria-hidden': 'true' }));
    const foot = el('tr', {}, [el('th', { scope: 'row' }, [el('span', { class: 'visually-hidden' }, ['Time, seconds'])]), ...this.axes.map((c) => el('td', {}, [c]))]);
    this.table.replaceChildren(this.caption, el('thead', {}, [head]), el('tbody', {}, rows), el('tfoot', {}, [foot]));
    this.invalidate();
  }

  setStops(stops: StopInfo[]): void {
    this.stops = stops;
    this.invalidate();
  }

  invalidate(): void {
    this.cachedRevision = -1;
  }

  // -------------------------------------------------------------------------------------------

  private computeWindow(): [number, number] {
    const s = this.store!;
    if (this.follow > 0) {
      const end = s.end;
      return [Math.max(s.start, end - this.follow), Math.max(end, s.start + 1e-3)];
    }
    return [s.start, Math.max(s.end, s.start + 1e-3)];
  }

  private xOf(t: number, w: number): number {
    const [a, b] = this.window;
    return ((t - a) / (b - a)) * w;
  }

  private tOf(x: number, w: number): number {
    const [a, b] = this.window;
    return a + (x / w) * (b - a);
  }

  private redrawCache(): void {
    this.decimalsCache.clear();
    const store = this.store!;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const C = this.colours;
    // Ranges: symmetric about zero with the limits inside, positions padded around their data.
    const ranges = new Map<string, [number, number][]>();
    for (const id of this.visible) {
      const ch = store.channels.get(id);
      if (!ch) continue;
      const s = ch.series;
      const r: [number, number][] = [];
      for (let j = 0; j < s.width; j++) {
        let lo = Infinity;
        let hi = -Infinity;
        for (let i = 0; i < s.count; i++) {
          const v = s.at(i, j);
          if (v < lo) lo = v;
          if (v > hi) hi = v;
        }
        if (!Number.isFinite(lo)) {
          lo = -1;
          hi = 1;
        }
        const lim = ch.meta.limits;
        const minHalf = MIN_HALF_RANGE[ch.meta.quantity] ?? 1e-3;
        if (ch.meta.quantity === 'position') {
          const mid = (lo + hi) / 2;
          const half = Math.max((hi - lo) * 0.58, minHalf);
          r.push([mid - half, mid + half]);
        } else {
          let m = Math.max(Math.abs(lo) * 1.15, Math.abs(hi) * 1.15, minHalf);
          if (lim) m = Math.max(m, Math.max(Math.abs(lim.lower[j]), Math.abs(lim.upper[j])) * 1.14);
          r.push([-m, m]);
        }
      }
      ranges.set(id, r);
    }
    for (const cell of this.cells) {
      const w = cell.canvas.clientWidth;
      const h = cell.canvas.clientHeight;
      if (w === 0 || h === 0) continue;
      const W = Math.round(w * dpr);
      const H = Math.round(h * dpr);
      if (cell.canvas.width !== W || cell.canvas.height !== H) {
        cell.canvas.width = W;
        cell.canvas.height = H;
      }
      cell.cache.width = W;
      cell.cache.height = H;
      const ctx = cell.cache.getContext('2d')!;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      const range = ranges.get(cell.ch.meta.id)?.[cell.joint] ?? [-1, 1];
      cell.range = range;
      const y = (v: number) => h - 2 - ((v - range[0]) / (range[1] - range[0])) * (h - 4);
      ctx.fillStyle = C.surface;
      ctx.fillRect(0, 0, w, h);
      // Stops: shaded from the command to standstill.
      for (const s of this.stops) {
        const x0 = this.xOf(s.t0, w);
        const x1 = this.xOf(s.tEnd ?? store.end, w);
        ctx.fillStyle = C.stopFill;
        ctx.fillRect(x0, 0, Math.max(1, x1 - x0), h);
      }
      // Zero line.
      if (range[0] < 0 && range[1] > 0) {
        ctx.strokeStyle = C.rule;
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(0, Math.round(y(0)) + 0.5);
        ctx.lineTo(w, Math.round(y(0)) + 0.5);
        ctx.stroke();
      }
      // Limits: hatched keep-out zones beyond each limit.
      const lim = cell.ch.meta.limits;
      if (lim) {
        for (const [edge, v] of [
          ['upper', lim.upper[cell.joint]],
          ['lower', lim.lower[cell.joint]],
        ] as const) {
          const yl = y(v);
          if (yl < -1 || yl > h + 1) continue;
          const top = edge === 'upper' ? 0 : yl;
          const bottom = edge === 'upper' ? yl : h;
          ctx.save();
          ctx.beginPath();
          ctx.rect(0, top, w, bottom - top);
          ctx.clip();
          ctx.strokeStyle = C.limitHatch;
          ctx.lineWidth = 1;
          ctx.beginPath();
          for (let x = -h; x < w + h; x += 5) {
            ctx.moveTo(x, h);
            ctx.lineTo(x + h, 0);
          }
          ctx.stroke();
          ctx.restore();
          ctx.strokeStyle = C.limit;
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(0, Math.round(yl) + 0.5);
          ctx.lineTo(w, Math.round(yl) + 0.5);
          ctx.stroke();
        }
      }
      // Events (not stops): thin ticks.
      ctx.strokeStyle = C.event;
      ctx.setLineDash([2, 3]);
      for (const e of store.events) {
        if (e.kind === 'stop') continue;
        const x = Math.round(this.xOf(e.t, w)) + 0.5;
        ctx.beginPath();
        ctx.moveTo(x, 0);
        ctx.lineTo(x, h);
        ctx.stroke();
      }
      ctx.setLineDash([]);
      for (const s of this.stops) {
        const x = Math.round(this.xOf(s.t0, w)) + 0.5;
        ctx.strokeStyle = C.stop;
        ctx.beginPath();
        ctx.moveTo(x, 0);
        ctx.lineTo(x, h);
        ctx.stroke();
      }
      this.drawTrace(ctx, cell, w, y);
    }
    this.drawAxis(dpr);
  }

  /** Min/max per pixel column, so no peak is lost however long the run. */
  private drawTrace(ctx: CanvasRenderingContext2D, cell: Cell, w: number, y: (v: number) => number): void {
    const C = this.colours;
    const s = cell.ch.series;
    const j = cell.joint;
    const lim = cell.ch.meta.limits;
    const [a, b] = this.window;
    const i0 = Math.max(0, s.indexAtOrBefore(a));
    const cols = Math.ceil(w);
    const mins = new Float32Array(cols).fill(Infinity);
    const maxs = new Float32Array(cols).fill(-Infinity);
    const ride = new Uint8Array(cols);
    let first = -1;
    let firstV = 0;
    for (let i = i0; i < s.count; i++) {
      const t = s.times[i];
      if (t > b) break;
      const v = s.at(i, j);
      if (!Number.isFinite(v)) continue;
      const c = Math.min(cols - 1, Math.max(0, Math.floor(((t - a) / (b - a)) * w)));
      if (first < 0) {
        first = c;
        firstV = v;
      }
      if (v < mins[c]) mins[c] = v;
      if (v > maxs[c]) maxs[c] = v;
      if (lim && (v >= RIDE * lim.upper[j] || v <= RIDE * lim.lower[j])) ride[c] = 1;
    }
    if (first < 0) return;
    ctx.lineWidth = 1.35;
    ctx.lineJoin = 'round';
    ctx.strokeStyle = C.ink;
    ctx.beginPath();
    let started = false;
    let prev = firstV;
    for (let c = first; c < cols; c++) {
      if (mins[c] === Infinity) continue;
      const x = c + 0.5;
      // Connect from the previous column's last value, then cover this column's span.
      if (!started) {
        ctx.moveTo(x, y(prev));
        started = true;
      }
      const lo = mins[c];
      const hi = maxs[c];
      if (Math.abs(lo - prev) < Math.abs(hi - prev)) {
        ctx.lineTo(x, y(lo));
        ctx.lineTo(x, y(hi));
        prev = hi;
      } else {
        ctx.lineTo(x, y(hi));
        ctx.lineTo(x, y(lo));
        prev = lo;
      }
    }
    ctx.stroke();
    if (lim) {
      ctx.strokeStyle = C.limit;
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      for (let c = 0; c < cols; c++) {
        if (!ride[c]) continue;
        ctx.moveTo(c + 0.5, y(mins[c]));
        ctx.lineTo(c + 0.5, y(maxs[c]) - 0.01);
      }
      ctx.stroke();
    }
  }

  private drawAxis(dpr: number): void {
    for (const cv of this.axes) this.drawAxisIn(cv, dpr);
  }

  private drawAxisIn(cv: HTMLCanvasElement, dpr: number): void {
    const w = cv.clientWidth;
    const h = cv.clientHeight;
    if (!w || !h) return;
    cv.width = Math.round(w * dpr);
    cv.height = Math.round(h * dpr);
    const ctx = cv.getContext('2d')!;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    const [a, b] = this.window;
    const span = b - a;
    const step = niceStep(span / Math.max(2, Math.floor(w / 26)));
    const cs = getComputedStyle(document.documentElement);
    ctx.fillStyle = cs.getPropertyValue('--ink-2').trim() || '#4f5b63';
    ctx.strokeStyle = cs.getPropertyValue('--rule').trim() || '#c5cac3';
    ctx.font = `500 11px ${cs.getPropertyValue('--font-narrow').trim() || 'sans-serif'}`;
    ctx.textBaseline = 'top';
    ctx.textAlign = 'center';
    ctx.fontKerning = 'normal';
    for (let t = Math.ceil(a / step) * step; t <= b + 1e-9; t += step) {
      const x = ((t - a) / span) * w;
      ctx.beginPath();
      ctx.moveTo(Math.round(x) + 0.5, 0);
      ctx.lineTo(Math.round(x) + 0.5, 4);
      ctx.stroke();
      const label = `${t.toFixed(step < 1 ? 1 : 0)}`;
      ctx.textAlign = x < 12 ? 'left' : x > w - 12 ? 'right' : 'center';
      ctx.fillText(label, x, 6);
    }
  }

  // -------------------------------------------------------------------------------------------

  /** Draws cursor and hover; refreshes the cached traces when the data or window changed. */
  update(t: number): void {
    const store = this.store;
    if (!store || this.root.hidden) return;
    this.cursorT = t;
    const win = this.computeWindow();
    const key = `${win[0].toFixed(4)}:${win[1].toFixed(4)}`;
    if (this.cachedRevision !== store.revision || this.cachedWindow !== key) {
      this.window = win;
      this.redrawCache();
      this.cachedRevision = store.revision;
      this.cachedWindow = key;
    }
    const C = this.colours;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const readT = this.hoverT ?? t;
    const tmp = new Float32Array(store.jointCount);
    for (const cell of this.cells) {
      const ctx = cell.canvas.getContext('2d');
      if (!ctx || !cell.cache.width) continue;
      const w = cell.canvas.clientWidth;
      const h = cell.canvas.clientHeight;
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.drawImage(cell.cache, 0, 0);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      const x = Math.round(this.xOf(t, w)) + 0.5;
      ctx.strokeStyle = C.cursor;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
      if (this.hoverT !== null) {
        const xh = Math.round(this.xOf(this.hoverT, w)) + 0.5;
        ctx.strokeStyle = C.hover;
        ctx.lineWidth = 1;
        ctx.setLineDash([3, 2]);
        ctx.beginPath();
        ctx.moveTo(xh, 0);
        ctx.lineTo(xh, h);
        ctx.stroke();
        ctx.setLineDash([]);
      }
      // Readout at the cursor (or hover) time.
      const id = cell.ch.meta.id;
      const ok = cell.ch.series.sample(readT, tmp);
      const v = ok ? tmp[cell.joint] : NaN;
      // One precision per column, from its widest row, so the decimal points line up.
      let d = this.decimalsCache.get(id);
      if (d === undefined) {
        let span = 0;
        for (const c of this.cells) if (c.ch.meta.id === id) span = Math.max(span, c.range[1] - c.range[0]);
        d = decimals(cell.ch.meta.unit, span);
        this.decimalsCache.set(id, d);
      }
      const text = Number.isFinite(v) ? formatSigned(v, d) : '–';
      if (cell.value.textContent !== text) cell.value.textContent = text;
      const lim = cell.ch.meta.limits;
      const riding = lim && Number.isFinite(v) && (v >= RIDE * lim.upper[cell.joint] || v <= RIDE * lim.lower[cell.joint]);
      cell.value.classList.toggle('at-limit', !!riding);
    }
    const label = this.hoverT !== null ? `at ${this.hoverT.toFixed(3)} s (pointer)` : `at ${t.toFixed(3)} s`;
    if (this.caption.textContent !== `Joint values ${label}`) this.caption.textContent = `Joint values ${label}`;
    this.root.classList.toggle('is-hovering', this.hoverT !== null);
  }

  private setHover(t: number | null): void {
    this.hoverT = t;
    this.update(this.cursorT);
  }

  private timeAtPointer(e: PointerEvent): number | null {
    const target = (e.target as HTMLElement).closest('td');
    const canvas = target?.querySelector('canvas');
    if (!canvas) return null;
    const r = canvas.getBoundingClientRect();
    const x = Math.min(Math.max(e.clientX - r.left, 0), r.width);
    return this.tOf(x, r.width);
  }

  private onPointer(e: PointerEvent): void {
    const t = this.timeAtPointer(e);
    if (e.type === 'pointerdown' && t !== null && e.button === 0) {
      this.dragging = true;
      this.table.setPointerCapture(e.pointerId);
      this.opts.onScrubStart?.();
      this.opts.onSeek(t);
      return;
    }
    if (this.dragging) {
      // Pointer is captured: map x against the strip column nearest to it.
      const box = this.nearestColumn(e.clientX);
      if (box) this.opts.onSeek(this.tOf(Math.min(Math.max(e.clientX - box.left, 0), box.width), box.width));
      return;
    }
    if (e.pointerType === 'mouse') this.setHover(t);
  }

  private nearestColumn(x: number): DOMRect | null {
    let best: DOMRect | null = null;
    let bestD = Infinity;
    for (const cell of this.cells) {
      if (cell.joint !== 0) continue;
      const b = cell.canvas.getBoundingClientRect();
      const d = x < b.left ? b.left - x : x > b.right ? x - b.right : 0;
      if (d < bestD) {
        bestD = d;
        best = b;
      }
    }
    return best;
  }

  private endDrag(e: PointerEvent): void {
    if (!this.dragging) return;
    this.dragging = false;
    if (this.table.hasPointerCapture(e.pointerId)) this.table.releasePointerCapture(e.pointerId);
    this.opts.onScrubEnd?.();
  }
}

function shortLabel(label: string): string {
  return label.replace(/^Joint /, '').replace(/^./, (c) => c.toUpperCase());
}

function formatSigned(v: number, d: number): string {
  const s = Math.abs(v).toFixed(d);
  if (Number(s) === 0) return (0).toFixed(d);
  return (v < 0 ? '−' : '') + s;
}

export function niceStep(raw: number): number {
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const m = raw / p;
  return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 5 ? 5 : 10) * p;
}
