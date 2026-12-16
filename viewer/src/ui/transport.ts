// Transport bar: play/pause, frame step, speed, loop, the time readout and the timeline.
// The timeline is an ARIA slider; events sit on it as ticks and stops as red bands.

import { Playback, SPEEDS } from '../core/playback';
import type { StopInfo } from '../core/stops';
import type { RunStore } from '../data/store';
import { el, icon, ICONS } from './dom';

export interface TransportOptions {
  playback: Playback;
  onStep: (dir: 1 | -1) => void;
}

const EVENT_NAMES: Record<string, string> = {
  grasp: 'Grasp',
  release: 'Release',
  stop: 'Stop',
  contact: 'Contact',
  fault: 'Fault',
  note: 'Note',
  phase: 'Phase',
};

export class Transport {
  readonly root: HTMLElement;
  private playBtn: HTMLButtonElement;
  private speedSel: HTMLSelectElement;
  private loopBtn: HTMLButtonElement;
  private liveBtn: HTMLButtonElement;
  private timeNow: HTMLElement;
  private timeEnd: HTMLElement;
  private track: HTMLElement;
  private fill: HTMLElement;
  private thumb: HTMLElement;
  private marks: HTMLElement;
  private slider: HTMLElement;
  private store: RunStore | null = null;
  private dragging = false;
  private wasPlaying = false;
  private marksKey = '';

  constructor(private opts: TransportOptions) {
    const pb = opts.playback;
    this.playBtn = el('button', { type: 'button', class: 'tbtn tbtn-play', 'aria-label': 'Play' });
    this.playBtn.addEventListener('click', () => pb.toggle());
    const back = el('button', { type: 'button', class: 'tbtn', 'aria-label': 'Previous frame', title: 'Previous frame (←)' }, [icon([...ICONS.stepBack])]);
    back.addEventListener('click', () => opts.onStep(-1));
    const fwd = el('button', { type: 'button', class: 'tbtn', 'aria-label': 'Next frame', title: 'Next frame (→)' }, [icon([...ICONS.stepFwd])]);
    fwd.addEventListener('click', () => opts.onStep(1));
    this.speedSel = el(
      'select',
      { class: 'speed', 'aria-label': 'Playback speed', title: 'Playback speed ([ and ])' },
      SPEEDS.map((s) => el('option', { value: String(s) }, [`${s}×`])),
    );
    this.speedSel.value = '1';
    this.speedSel.addEventListener('change', () => pb.setSpeed(Number(this.speedSel.value)));
    this.loopBtn = el('button', { type: 'button', class: 'tbtn', 'aria-label': 'Loop', 'aria-pressed': 'true', title: 'Loop' }, [icon([...ICONS.loop])]);
    this.loopBtn.addEventListener('click', () => {
      pb.loop = !pb.loop;
      this.loopBtn.setAttribute('aria-pressed', String(pb.loop));
    });
    this.liveBtn = el('button', { type: 'button', class: 'live-btn', title: 'Follow the newest data' }, [el('span', { class: 'live-dot', 'aria-hidden': 'true' }), 'Live']);
    this.liveBtn.addEventListener('click', () => pb.goLive());
    this.liveBtn.hidden = true;

    this.timeNow = el('span', { class: 'time-now' }, ['0.000']);
    this.timeEnd = el('span', { class: 'time-end' }, ['0.000 s']);
    this.fill = el('div', { class: 'tl-fill' });
    this.thumb = el('div', { class: 'tl-thumb' });
    this.marks = el('div', { class: 'tl-marks' });
    this.track = el('div', { class: 'tl-track' }, [this.fill]);
    this.slider = el(
      'div',
      {
        class: 'timeline',
        role: 'slider',
        tabindex: '0',
        'aria-label': 'Playback time',
        'aria-valuemin': '0',
        'aria-valuemax': '0',
        'aria-valuenow': '0',
      },
      [this.marks, this.track, this.thumb],
    );
    this.slider.addEventListener('pointerdown', (e) => this.onDown(e));
    this.slider.addEventListener('pointermove', (e) => this.onMove(e));
    this.slider.addEventListener('pointerup', (e) => this.onUp(e));
    this.slider.addEventListener('pointercancel', (e) => this.onUp(e));
    this.slider.addEventListener('keydown', (e) => this.onKey(e));

    this.root = el('div', { class: 'transport', role: 'group', 'aria-label': 'Playback' }, [
      el('div', { class: 'transport-buttons' }, [this.playBtn, back, fwd, this.speedSel, this.loopBtn, this.liveBtn]),
      el('div', { class: 'time-readout', 'aria-live': 'off' }, [this.timeNow, el('span', { class: 'time-sep' }, [' / ']), this.timeEnd]),
      this.slider,
    ]);
    pb.onChange(() => this.syncControls());
    this.syncControls();
  }

  setStore(store: RunStore, live: boolean): void {
    this.store = store;
    this.loopBtn.hidden = live;
    this.liveBtn.hidden = !live;
    this.marksKey = '';
  }

  setStops(stops: StopInfo[]): void {
    this.stops = stops;
    this.marksKey = '';
  }

  private stops: StopInfo[] = [];

  private syncControls(): void {
    const pb = this.opts.playback;
    const playing = pb.playing;
    this.playBtn.replaceChildren(icon(playing ? [...ICONS.pause] : [...ICONS.play], { filled: true }));
    this.playBtn.setAttribute('aria-label', playing ? 'Pause' : 'Play');
    this.playBtn.title = playing ? 'Pause (Space)' : 'Play (Space)';
    if (this.speedSel.value !== String(pb.speed)) this.speedSel.value = String(pb.speed);
    this.liveBtn.classList.toggle('is-following', pb.follow);
    this.liveBtn.setAttribute('aria-pressed', String(pb.follow));
  }

  private frac(t: number): number {
    const pb = this.opts.playback;
    return pb.duration > 0 ? (t - pb.start) / pb.duration : 0;
  }

  private renderMarks(): void {
    const store = this.store;
    const pb = this.opts.playback;
    if (!store) return;
    const key = `${pb.start.toFixed(2)}:${pb.end.toFixed(2)}:${store.events.length}:${this.stops.map((s) => s.tEnd).join(',')}`;
    if (key === this.marksKey) return;
    this.marksKey = key;
    const nodes: HTMLElement[] = [];
    for (const s of this.stops) {
      const a = Math.max(0, this.frac(s.t0));
      const b = Math.min(1, this.frac(s.tEnd ?? pb.end));
      if (b < 0 || a > 1) continue;
      nodes.push(
        el('span', {
          class: 'tl-stop',
          style: `left: ${(a * 100).toFixed(3)}%; width: ${Math.max(0.3, (b - a) * 100).toFixed(3)}%`,
          title: stopTitle(s),
        }),
      );
    }
    for (const e of store.events) {
      if (e.kind === 'stop') continue;
      const f = this.frac(e.t);
      if (f < 0 || f > 1) continue;
      const name = EVENT_NAMES[e.kind] ?? e.kind;
      nodes.push(
        el('span', {
          class: `tl-mark tl-${e.kind}`,
          style: `left: ${(f * 100).toFixed(3)}%`,
          title: `${e.label || name}${e.item ? `, ${e.item}` : ''} at ${e.t.toFixed(3)} s`,
        }),
      );
    }
    this.marks.replaceChildren(...nodes);
  }

  update(): void {
    const pb = this.opts.playback;
    const f = Math.min(1, Math.max(0, this.frac(pb.t)));
    const pct = `${(f * 100).toFixed(3)}%`;
    this.fill.style.width = pct;
    this.thumb.style.left = pct;
    const now = (pb.t - (pb.live ? 0 : 0)).toFixed(3);
    if (this.timeNow.textContent !== now) this.timeNow.textContent = now;
    const end = `${pb.end.toFixed(3)} s`;
    if (this.timeEnd.textContent !== end) this.timeEnd.textContent = end;
    this.slider.setAttribute('aria-valuemin', pb.start.toFixed(3));
    this.slider.setAttribute('aria-valuemax', pb.end.toFixed(3));
    this.slider.setAttribute('aria-valuenow', pb.t.toFixed(3));
    this.slider.setAttribute('aria-valuetext', `${pb.t.toFixed(2)} seconds of ${pb.end.toFixed(2)}`);
    this.renderMarks();
  }

  private timeAt(clientX: number): number {
    const r = this.track.getBoundingClientRect();
    const f = Math.min(1, Math.max(0, (clientX - r.left) / r.width));
    const pb = this.opts.playback;
    return pb.start + f * pb.duration;
  }

  private onDown(e: PointerEvent): void {
    if (e.button !== 0) return;
    const pb = this.opts.playback;
    this.dragging = true;
    this.wasPlaying = pb.playing;
    pb.playing = false;
    pb.follow = false;
    this.slider.setPointerCapture(e.pointerId);
    this.slider.focus({ preventScroll: true });
    pb.seek(this.timeAt(e.clientX));
  }

  private onMove(e: PointerEvent): void {
    if (!this.dragging) return;
    this.opts.playback.seek(this.timeAt(e.clientX));
  }

  private onUp(e: PointerEvent): void {
    if (!this.dragging) return;
    this.dragging = false;
    if (this.slider.hasPointerCapture(e.pointerId)) this.slider.releasePointerCapture(e.pointerId);
    if (this.wasPlaying) this.opts.playback.play();
  }

  private onKey(e: KeyboardEvent): void {
    const pb = this.opts.playback;
    let handled = true;
    switch (e.key) {
      case 'ArrowLeft':
      case 'ArrowDown':
        if (e.shiftKey) pb.seek(pb.t - 1);
        else this.opts.onStep(-1);
        break;
      case 'ArrowRight':
      case 'ArrowUp':
        if (e.shiftKey) pb.seek(pb.t + 1);
        else this.opts.onStep(1);
        break;
      case 'PageDown':
        pb.seek(pb.t - 1);
        break;
      case 'PageUp':
        pb.seek(pb.t + 1);
        break;
      case 'Home':
        pb.seek(pb.start);
        break;
      case 'End':
        pb.seek(pb.end);
        break;
      default:
        handled = false;
    }
    if (handled) {
      e.preventDefault();
      e.stopPropagation();
    }
  }
}

export function stopTitle(s: StopInfo): string {
  const label = s.event.label || 'Stop';
  if (s.tEnd === null) return `${label} at ${s.t0.toFixed(3)} s, still moving`;
  const dist = s.distance === null ? '' : `, ${(s.distance * 1000).toFixed(1)} mm`;
  return `${label} at ${s.t0.toFixed(3)} s: stopped in ${(s.duration! * 1000).toFixed(0)} ms${dist}`;
}
