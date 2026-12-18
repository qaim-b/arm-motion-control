// The robot's front screen: a phone mounted on the robot, showing a page served on the local
// network. Big buttons to ask for an item, a STOP button that is always on screen, the robot's
// state in one word and a short line in plain English.
//
// It speaks amc-live (FORMAT.md section 3) to rcs_bridge over a WebSocket, like the 3D viewer:
//   ?live=ws://host:8765   the bridge (default: ws://<this page's host>:8765)
// STOP sends `estop` on the first touch (pointerdown), never waits for anything else, and the
// bridge sends it ahead of every other command on its own connection to the controller.
//
// For tests, every press, command, answer and state change is appended to window.__phoneLog
// with performance.now() (ms), so a test can measure from the press to what the stream shows.

import type { LiveAck, LiveError, LiveHello, LiveServerMessage, LiveStatus } from '../format/types';
import kitchenJson from './kitchen.json';
import {
  MODE_WORD,
  atRest,
  itemPoseIndex,
  modeOf,
  placeOf,
  refusalText,
  statusLine,
  type Mode,
  type PhoneItem,
  type PhoneKitchen,
  type Request,
} from './logic';
import './phone.css';

const kitchen = kitchenJson as PhoneKitchen;

interface LogEntry {
  k: string;
  w: number;
  [key: string]: unknown;
}
const log: LogEntry[] = [];
(window as unknown as { __phoneLog: LogEntry[] }).__phoneLog = log;
const note = (k: string, extra: Record<string, unknown> = {}): void => {
  log.push({ k, w: performance.now(), ...extra });
};

// ---------------------------------------------------------------------------------------------
// DOM

const $ = <T extends HTMLElement>(tag: string, cls?: string, text?: string): T => {
  const el = document.createElement(tag) as T;
  if (cls) el.className = cls;
  if (text !== undefined) el.textContent = text;
  return el;
};

const app = document.getElementById('phone')!;
const head = $<HTMLElement>('header', 'state');
const dot = $<HTMLSpanElement>('span', 'dot');
const word = $<HTMLSpanElement>('span', 'word', MODE_WORD.offline);
head.append(dot, word);
const line = $<HTMLParagraphElement>('p', 'line');
line.setAttribute('role', 'status');
line.setAttribute('aria-live', 'polite');
const grid = $<HTMLDivElement>('div', 'items');
grid.setAttribute('role', 'group');
grid.setAttribute('aria-label', 'Ask for an item');
const again = $<HTMLButtonElement>('button', 'again', 'Start again');
again.type = 'button';
again.hidden = true;
const stop = $<HTMLButtonElement>('button', 'stop', 'STOP');
stop.type = 'button';
stop.setAttribute('aria-label', 'Stop the robot now');
const bar = $<HTMLDivElement>('div', 'stopbar');
bar.append(stop);
app.append(head, line, again, grid, bar);

const tiles = new Map<string, { button: HTMLButtonElement; where: HTMLSpanElement }>();
for (const it of kitchen.items) {
  const button = $<HTMLButtonElement>('button', 'item');
  button.type = 'button';
  button.dataset.item = it.name;
  const name = $<HTMLSpanElement>('span', 'name', it.label);
  const where = $<HTMLSpanElement>('span', 'where', '');
  button.append(name, where);
  button.addEventListener('click', () => ask(it));
  grid.append(button);
  tiles.set(it.name, { button, where });
}

// ---------------------------------------------------------------------------------------------
// State

let ws: WebSocket | null = null;
let connected = false;
let hello: LiveHello | null = null;
let status: LiveStatus | null = null;
let request: Request | null = null;
let poseIndex: number[] = [];
let places: string[] = kitchen.items.map(() => 'unknown');
let seq = 0;
const pending = new Map<string, { cmd: string; item?: PhoneItem }>();
let lastMode: Mode | null = null;
let lastRest: boolean | null = null;

const url = new URLSearchParams(location.search).get('live') ?? `ws://${location.hostname || 'localhost'}:8765`;

function send(cmd: string, args?: Record<string, unknown>, item?: PhoneItem): string | null {
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    note('send_failed', { cmd });
    return null;
  }
  const id = `p${++seq}`;
  pending.set(id, { cmd, item });
  ws.send(JSON.stringify(args ? { type: 'command', id, cmd, args } : { type: 'command', id, cmd }));
  note('sent', { id, cmd, args });
  return id;
}

function ask(it: PhoneItem): void {
  note('press_item', { item: it.name });
  if (modeOf(status?.state ?? null, connected) !== 'idle') return;
  request = { item: it, phase: 'sent' };
  if (send('send_job', { item: it.name }, it) === null) request = { item: it, phase: 'refused', message: 'The phone cannot reach the robot.' };
  render();
}

let stopPending = false; // a STOP was pressed and the stream has not shown the arm at rest yet

function pressStop(how: string): void {
  // First thing: the command. The log entry and the screen update come after it.
  const id = send('estop');
  stopPending = true;
  note('press_stop', { how, id, connected });
  stop.classList.add('pressed');
  setTimeout(() => stop.classList.remove('pressed'), 250);
  if (id === null) {
    line.textContent = 'The phone cannot reach the robot. Use the red button on the robot to stop it.';
  }
}
stop.addEventListener('pointerdown', (e) => {
  e.preventDefault();
  pressStop('pointer');
});
// Keyboard and assistive technology activate with a click that has no pointer press before it.
stop.addEventListener('click', (e) => {
  if ((e as PointerEvent).pointerType === '' || e.detail === 0) pressStop('keyboard');
});
again.addEventListener('click', () => {
  note('press_again');
  send('reset');
});

function onMessage(m: LiveServerMessage): void {
  switch (m.type) {
    case 'hello':
      hello = m;
      poseIndex = itemPoseIndex(m.bodies, kitchen.items);
      note('hello', { server: m.server, items: m.items });
      break;
    case 'status': {
      const before = modeOf(status?.state ?? null, connected);
      status = m;
      const now = modeOf(m.state, connected);
      if (now !== before) note('mode', { mode: now, state: m.state, t: m.t });
      if (request && (request.phase === 'sent' || request.phase === 'running')) {
        if (m.job && m.job.item === request.item.name) request.phase = 'running';
        // The job has ended: back in idle with no job, after it ran.
        if (now === 'idle' && !m.job && request.phase === 'running') {
          const i = kitchen.items.indexOf(request.item);
          request.phase = places[i] === 'counter' ? 'done' : 'failed';
          note('job_end', { item: request.item.name, result: request.phase, t: m.t });
        }
        if (now === 'stopped') request.phase = 'stopped';
      }
      break;
    }
    case 'state': {
      for (let i = 0; i < poseIndex.length; i++) {
        const k = poseIndex[i];
        places[i] = k >= 0 ? placeOf(m.poses.slice(7 * k, 7 * k + 3), m.tool) : 'unknown';
      }
      const rest = atRest(m.ch?.qd);
      const qdMax = m.ch?.qd ? Math.max(...m.ch.qd.map(Math.abs)) : null;
      (window as unknown as { __qdMax: number | null }).__qdMax = qdMax;
      if (rest !== lastRest) {
        note('rest', { rest, t: m.t, qd_max: qdMax });
        lastRest = rest;
      }
      if (rest && stopPending) {
        note('rest_after_stop', { t: m.t });
        stopPending = false;
      }
      break;
    }
    case 'ack':
    case 'error':
      answer(m);
      break;
    case 'event':
      note('event', { kind: m.kind, label: m.label, t: m.t });
      break;
  }
  render();
}

function answer(m: LiveAck | LiveError): void {
  const p = m.id !== null ? pending.get(m.id) : undefined;
  if (m.id !== null) pending.delete(m.id);
  note(m.type, { id: m.id, cmd: m.cmd, code: m.type === 'error' ? m.code : undefined });
  if (m.type === 'error' && p?.item && request && request.item === p.item) {
    request = { item: p.item, phase: 'refused', message: refusalText(m.code, p.item.label) };
  }
}

function connect(): void {
  note('connecting', { url });
  const s = new WebSocket(url);
  ws = s;
  s.onopen = () => {
    connected = true;
    note('open');
    render();
  };
  s.onmessage = (ev) => {
    let m: LiveServerMessage;
    try {
      m = JSON.parse(String(ev.data)) as LiveServerMessage;
    } catch {
      return;
    }
    onMessage(m);
  };
  s.onclose = () => {
    if (ws !== s) return;
    connected = false;
    hello = null;
    note('closed');
    render();
    setTimeout(connect, 1000);
  };
}

// ---------------------------------------------------------------------------------------------
// Render

function render(): void {
  const mode = modeOf(status?.state ?? null, connected && hello !== null);
  if (mode !== lastMode) {
    document.body.dataset.mode = mode;
    lastMode = mode;
  }
  word.textContent = MODE_WORD[mode];
  const text = statusLine(mode, request);
  if (line.textContent !== text) line.textContent = text;
  again.hidden = !(mode === 'stopped' || mode === 'problem');
  const streamed = new Set(hello?.items ?? []);
  kitchen.items.forEach((it, i) => {
    const t = tiles.get(it.name)!;
    const onCounter = places[i] === 'counter';
    const busy = request?.item === it && (request.phase === 'sent' || request.phase === 'running');
    t.where.textContent = busy ? 'Getting it' : onCounter ? 'On the counter' : '';
    t.button.disabled = mode !== 'idle' || onCounter || !streamed.has(it.name);
    t.button.classList.toggle('busy', busy);
  });
}

render();
connect();
