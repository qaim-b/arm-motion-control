// Stopping time and distance for a stop event, measured from the data in the store.
//
// Start: the event time (the stop command). End: the event's t_end if the producer gave one;
// otherwise the first sample after the command at which every joint speed is at most
// STANDSTILL_QD (from the qd channel), or, without qd, at which the tool point moves slower than
// STANDSTILL_TOOL. Distance: the tool point's path length between the two times.

import type { RunStore } from '../data/store';
import type { EventJson } from '../format/types';

export const STANDSTILL_QD = 0.01; // rad/s
export const STANDSTILL_TOOL = 0.001; // m/s

export interface StopInfo {
  event: EventJson;
  t0: number;
  /** null while the arm is still moving (live) or when nothing tells us. */
  tEnd: number | null;
  duration: number | null;
  /** Tool point path length in metres, or null without a tool point. */
  distance: number | null;
  rule: string;
}

function standstillFromQd(store: RunStore, t0: number): number | null {
  const ch = store.channels.get('qd');
  if (!ch) return null;
  const s = ch.series;
  let i = Math.max(0, s.indexAtOrBefore(t0));
  for (; i < s.count; i++) {
    if (s.times[i] < t0) continue;
    let moving = false;
    for (let k = 0; k < s.width; k++) {
      if (Math.abs(s.at(i, k)) > STANDSTILL_QD) {
        moving = true;
        break;
      }
    }
    if (!moving) return s.times[i];
  }
  return null;
}

function standstillFromTool(store: RunStore, t0: number): number | null {
  const s = store.tool;
  if (!s || s.count < 2) return null;
  let i = Math.max(1, s.indexAtOrBefore(t0) + 1);
  for (; i < s.count; i++) {
    const dt = s.times[i] - s.times[i - 1];
    if (dt <= 0) continue;
    const d = Math.hypot(s.at(i, 0) - s.at(i - 1, 0), s.at(i, 1) - s.at(i - 1, 1), s.at(i, 2) - s.at(i - 1, 2));
    if (d / dt <= STANDSTILL_TOOL) return s.times[i - 1];
  }
  return null;
}

/** Path length of the tool point between t0 and t1 (interpolated at both ends). */
export function toolPathLength(store: RunStore, t0: number, t1: number): number | null {
  const s = store.tool;
  if (!s || s.count === 0 || t1 < t0) return null;
  const a = [0, 0, 0];
  const b = [0, 0, 0];
  s.sample(t0, a);
  let len = 0;
  let prev = a;
  const i0 = s.indexAtOrBefore(t0) + 1;
  for (let i = Math.max(0, i0); i < s.count && s.times[i] < t1; i++) {
    const p = [s.at(i, 0), s.at(i, 1), s.at(i, 2)];
    len += Math.hypot(p[0] - prev[0], p[1] - prev[1], p[2] - prev[2]);
    prev = p;
  }
  s.sample(t1, b);
  len += Math.hypot(b[0] - prev[0], b[1] - prev[1], b[2] - prev[2]);
  return len;
}

export function analyseStop(store: RunStore, event: EventJson): StopInfo {
  const t0 = event.t;
  let tEnd: number | null = null;
  let rule: string;
  if (event.t_end !== undefined) {
    tEnd = event.t_end;
    rule = 'end time from the producer';
  } else if (store.channels.has('qd')) {
    tEnd = standstillFromQd(store, t0);
    rule = `standstill: every joint at or below ${STANDSTILL_QD} rad/s`;
  } else {
    tEnd = standstillFromTool(store, t0);
    rule = `standstill: tool point slower than ${STANDSTILL_TOOL * 1000} mm/s`;
  }
  const duration = tEnd === null ? null : tEnd - t0;
  const distance = tEnd === null ? null : toolPathLength(store, t0, tEnd);
  return { event, t0, tEnd, duration, distance, rule };
}

export function analyseStops(store: RunStore): StopInfo[] {
  return store.events.filter((e) => e.kind === 'stop').map((e) => analyseStop(store, e));
}
