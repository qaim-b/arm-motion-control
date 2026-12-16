// Rail sections below the strips: the run in numbers, measured stops, annotations from the
// producer, and where every number comes from (provenance). Nothing is shown that the data
// does not contain.

import type { StopInfo } from '../core/stops';
import type { RunStore } from '../data/store';
import type { BundleJson } from '../format/types';
import { el } from './dom';

function row(label: string, value: Node | string, title?: string): HTMLElement {
  return el('div', { class: 'kv', title }, [el('dt', {}, [label]), el('dd', {}, [value])]);
}

function shortHash(h: string): string {
  return h.slice(0, 12);
}

export class InfoPanel {
  readonly root: HTMLElement;
  private stopsSection: HTMLElement;
  private stopsList: HTMLElement;
  private stopsKey = '';

  constructor() {
    this.stopsList = el('dl', { class: 'kv-list' });
    this.stopsSection = el('section', { class: 'rail-section', 'aria-labelledby': 'stops-title', hidden: true }, [
      el('div', { class: 'section-head' }, [el('h2', { id: 'stops-title' }, ['Stops'])]),
      this.stopsList,
    ]);
    this.root = el('div', { class: 'info' });
  }

  /** Recorded run: summary, annotations and provenance from the bundle. */
  setRecorded(store: RunStore, json: BundleJson): void {
    const items = store.scene.bodies.filter((b) => b.role === 'item');
    const pv = json.provenance;
    const summary = el('section', { class: 'rail-section', 'aria-labelledby': 'run-title' }, [
      el('div', { class: 'section-head' }, [el('h2', { id: 'run-title' }, ['Run'])]),
      json.description ? el('p', { class: 'run-desc' }, [json.description]) : null,
      el('dl', { class: 'kv-list' }, [
        row('Duration', `${(json.time.end - json.time.start).toFixed(2)} s`),
        row('Simulation log', `${pv.log.rows.toLocaleString('en')} samples at ${Math.round(pv.log.rateHz)} Hz`),
        row('Frames', `${json.frames.count} at ${json.frames.nominalRateHz} Hz`, json.frames.source),
        items.length ? row('Items', String(items.length)) : null,
      ].filter(Boolean) as HTMLElement[]),
    ]);
    const parts: HTMLElement[] = [summary];
    if (store.annotations.length) {
      parts.push(
        el('section', { class: 'rail-section', 'aria-labelledby': 'notes-title' }, [
          el('div', { class: 'section-head' }, [el('h2', { id: 'notes-title' }, ['Measured'])]),
          el(
            'dl',
            { class: 'kv-list' },
            store.annotations.map((a) => {
              const v = `${formatNumber(a.value)} ${a.unit}`.trim();
              const ref = a.reference ? ` (${a.reference.label} ${formatNumber(a.reference.value)} ${a.unit})`.replace(/\s+\)/, ')') : '';
              return row(a.label, v + ref);
            }),
          ),
        ]),
      );
    }
    parts.push(this.stopsSection);
    parts.push(this.provenance(store, json));
    this.root.replaceChildren(...parts);
  }

  /** Live: only the stop list (status lives in the live panel). */
  setLive(): void {
    this.root.replaceChildren(this.stopsSection);
  }

  setStops(stops: StopInfo[]): void {
    const key = stops.map((s) => `${s.t0}:${s.tEnd}:${s.distance}`).join('|');
    if (key === this.stopsKey) return;
    this.stopsKey = key;
    this.stopsSection.hidden = stops.length === 0;
    this.stopsList.replaceChildren(
      ...stops.slice(-6).map((s) => {
        const label = `${s.event.label || 'Stop'} at ${s.t0.toFixed(2)} s`;
        if (s.tEnd === null) return row(label, 'still moving', s.rule);
        const time = `${(s.duration! * 1000).toFixed(0)} ms`;
        const dist = s.distance === null ? '' : `, ${(s.distance * 1000).toFixed(1)} mm`;
        return row(label, `${time}${dist}`, `Stopping time and tool travel. End of stop: ${s.rule}.`);
      }),
    );
  }

  private provenance(store: RunStore, json: BundleJson): HTMLElement {
    const pv = json.provenance;
    const chans = [...store.channels.values()];
    const list = el('dl', { class: 'kv-list kv-list-wrap' }, [
      pv.producer ? row('Produced by', el('code', {}, [pv.producer])) : null,
      row('Model', el('span', {}, [pv.model.file, ' ', el('span', { class: 'hash', title: pv.model.sha256 }, [shortHash(pv.model.sha256)])])),
      row('Log', el('span', {}, [pv.log.file, ' ', el('span', { class: 'hash', title: pv.log.sha256 }, [shortHash(pv.log.sha256)])])),
      row('Poses', json.frames.source),
      ...chans.map((c) => row(c.meta.label, c.meta.source + (c.meta.limits ? `. Limits: ${c.meta.limits.source}` : '. No limits in the data'))),
      row('Exported with', `${pv.exporter}, MuJoCo ${pv.mujoco}`),
      ...pv.notes.map((n) => row('Note', n)),
    ].filter(Boolean) as HTMLElement[]);
    return el('section', { class: 'rail-section' }, [
      el('details', { class: 'provenance' }, [el('summary', {}, [el('h2', {}, ['Where the numbers come from'])]), list]),
    ]);
  }
}

function formatNumber(v: number): string {
  const a = Math.abs(v);
  return a >= 100 ? v.toFixed(1) : a >= 1 ? v.toFixed(3) : v.toPrecision(3);
}
