// The phone screen's logic, with no DOM and no socket, so it can be unit-tested.
//
// The phone talks amc-live (FORMAT.md section 3) to rcs_bridge, like the 3D viewer. From the
// stream it needs three things: the controller's state, where each item is (the bridge streams
// item poses after the arm's seven bodies), and the arm's joint speeds. Everything it says is
// derived from those, in plain words.

import type { LiveState } from '../format/types';

export interface PhoneItem {
  name: string; // the name the bridge and the server use ("rice")
  label: string; // what the phone shows ("Rice")
  typical_s: number | null; // measured job time, rounded up; null if never measured
}

export interface PhoneKitchen {
  name: string;
  source: string;
  times_source: string;
  items: PhoneItem[];
}

/** The robot's state in the three words the phone uses, plus the cases it must name. */
export type Mode = 'offline' | 'idle' | 'moving' | 'stopped' | 'problem';

export function modeOf(state: LiveState | null, connected: boolean): Mode {
  if (!connected || state === null || state === 'offline') return 'offline';
  switch (state) {
    case 'idle':
      return 'idle';
    case 'planning':
    case 'moving':
    case 'stopping':
    case 'recovering':
      return 'moving';
    case 'estop':
      return 'stopped';
    default:
      return 'problem'; // fault, or a state this page does not know
  }
}

export const MODE_WORD: Record<Mode, string> = {
  offline: 'Not connected',
  idle: 'Ready',
  moving: 'Moving',
  stopped: 'Stopped',
  problem: 'Needs help',
};

/** Where an item is, from its streamed pose (x, y, z) and the tool point. The shelf unit's front
 *  edge is at world x = -0.52 and the counter starts at x = -0.15 (models/cell.xml), so an item
 *  is on the counter when x > -0.3, it is low (the counter top is z = 0 and a lying item's
 *  centre is under 0.05 m above it) and the suction cup is not on it. An item on the cup over
 *  the counter, after a STOP for example, is 'carried', not on the counter. */
export type Place = 'shelf' | 'counter' | 'carried' | 'unknown';
export const COUNTER_MIN_X = -0.3;
export const COUNTER_MAX_Z = 0.1;
export const ON_CUP_DISTANCE = 0.12;

export function placeOf(p: readonly number[] | undefined, tool?: readonly number[]): Place {
  if (!p || p.length < 3 || !p.slice(0, 3).every(Number.isFinite)) return 'unknown';
  if (p[0] <= COUNTER_MIN_X) return 'shelf';
  if (tool && tool.length >= 3) {
    const d = Math.hypot(tool[0] - p[0], tool[1] - p[1], tool[2] - p[2]);
    if (d < ON_CUP_DISTANCE) return 'carried';
  }
  return p[2] < COUNTER_MAX_Z ? 'counter' : 'carried';
}

/** At rest: every joint slower than 0.01 rad/s (the bridge's own reset rule). */
export const REST_SPEED = 0.01;
export function atRest(qd: readonly number[] | undefined): boolean {
  return !!qd && qd.length > 0 && qd.every((v) => Math.abs(v) < REST_SPEED);
}

export function lower(label: string): string {
  return label.length > 0 ? label[0].toLowerCase() + label.slice(1) : label;
}

export function aboutSeconds(s: number | null): string {
  if (s === null) return '';
  const n = Math.max(1, Math.ceil(s));
  return ` About ${n} second${n === 1 ? '' : 's'}.`;
}

/** What the last request is doing, for the status line. */
export interface Request {
  item: PhoneItem;
  phase: 'sent' | 'running' | 'done' | 'failed' | 'stopped' | 'refused';
  message?: string; // for 'refused': the bridge's reason
}

export function statusLine(mode: Mode, request: Request | null): string {
  if (mode === 'offline') return 'The phone cannot reach the robot. Use the red button on the robot to stop it.';
  if (mode === 'stopped') {
    const what = request && request.phase !== 'done' ? ` while getting the ${lower(request.item.label)}` : '';
    return `Stopped${what}. Press Start again when it is safe.`;
  }
  if (mode === 'problem') return 'The robot has a problem and has stopped. Please ask for help.';
  if (request) {
    const it = lower(request.item.label);
    switch (request.phase) {
      case 'sent':
      case 'running':
        return `Getting the ${it}.${aboutSeconds(request.item.typical_s)}`;
      case 'done':
        return `The ${it} is on the counter.`;
      case 'failed':
        return `Sorry, I could not get the ${it}.`;
      case 'stopped':
        return `Stopped before the ${it} was ready.`;
      case 'refused':
        return request.message ?? `I cannot get the ${it} right now.`;
    }
  }
  if (mode === 'moving') return 'The robot is busy.';
  return 'What would you like?';
}

/** Plain words for a refused command (bridge error codes, FORMAT.md 3.2). */
export function refusalText(code: string, label: string): string {
  const it = lower(label);
  switch (code) {
    case 'busy':
      return 'The robot is busy. Please wait.';
    case 'rejected':
      return `I cannot get the ${it} now. Press Start again first.`;
    case 'unavailable':
      return 'The robot did not answer. Please try again.';
    case 'invalid_argument':
      return `This kitchen has no ${it}.`;
    default:
      return `Something went wrong asking for the ${it}.`;
  }
}

/** Pose index of each item in a state's poses: the bridge sends `hello.bodies`, the items after
 *  the arm. -1 where an item is not streamed. */
export function itemPoseIndex(bodies: readonly string[], items: readonly PhoneItem[]): number[] {
  return items.map((it) => bodies.indexOf(it.name));
}
