#!/usr/bin/env node
// Mock live server: a test tool for the viewer's live mode. It is NOT the robot controller.
//
// It replays the frames of a recorded bundle as if a controller were executing a job, runs the
// controller's state machine (the states of robot-control-server: idle, planning, moving,
// stopping, fault, estop, recovering) and answers the commands of viewer/FORMAT.md ("Live
// stream"). Its hello says source "mock", and the viewer labels it "Mock server".
//
//   node dev/mock-live-server.mjs [--port 8765] [--bundle public/data/seed0]
//                                 [--scene data/seed0/bundle.json]
//
// What it simulates, and how:
//   * Motion: a playhead s moves through the recorded run at rate r (1 while moving). Every
//     state message carries the recorded poses at s, q at s, and qd at s times r.
//   * send_job {item}: planning for 0.3 s, then moving to the end of the recording. Every item
//     gets the same recorded motion. After a stop, the next job continues from where the arm
//     stopped (no jump); from the end of the run it starts again at the beginning.
//   * stop: controlled stop, r falls linearly to 0 over 0.35 s, then idle.
//   * estop: brake, r falls linearly to 0 over 0.12 s, then waits in estop for reset. A stop
//     event is sent at the command time; the viewer measures the stopping time and distance.
//   * reset: from estop or fault, once the arm is still: recovering for 0.1 s, then idle.
//   * Control loop: a 1 ms setInterval stands in for the loop; the reported rate and jitter
//     are measured on that timer, so they show Node's timer behaviour, not a real-time loop.

import { readFileSync } from 'node:fs';
import { join, resolve, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gunzipSync } from 'node:zlib';
import { WebSocketServer } from 'ws';

const HERE = dirname(fileURLToPath(import.meta.url));

const DTYPES = { f32: Float32Array, u16: Uint16Array, i16: Int16Array, u32: Uint32Array, u8: Uint8Array, i8: Int8Array };

export function loadRecording(bundleDir) {
  const json = JSON.parse(readFileSync(join(bundleDir, 'bundle.json'), 'utf8'));
  const bufs = new Map();
  for (const b of json.buffers) {
    const raw = readFileSync(join(bundleDir, b.uri));
    const bytes = raw[0] === 0x1f && raw[1] === 0x8b ? gunzipSync(raw) : raw;
    bufs.set(b.uri, bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength));
  }
  const view = (v) => {
    const C = DTYPES[v.type];
    return new C(bufs.get(v.buffer).slice(v.offset, v.offset + v.count * v.components * C.BYTES_PER_ELEMENT));
  };
  const fr = json.frames;
  const bodies = fr.bodies.map((b) => json.scene.bodies[b].name);
  const channels = json.channels
    .filter((c) => c.id === 'q' || c.id === 'qd')
    .map((c) => ({ id: c.id, label: c.label, unit: c.unit, limits: c.limits, time: view(c.time), values: view(c.values), width: c.values.components }));
  return {
    json,
    id: json.id,
    time: view(fr.time),
    poses: view(fr.poses),
    width: fr.bodies.length * 7,
    tool: fr.tool ? view(fr.tool) : null,
    bodies,
    channels,
    items: json.scene.bodies.filter((b) => b.role === 'item').map((b) => b.name),
    start: json.time.start,
    end: json.time.end,
  };
}

function bracket(times, t) {
  const n = times.length;
  if (t <= times[0]) return [0, 0, 0];
  if (t >= times[n - 1]) return [n - 1, n - 1, 0];
  let lo = 0;
  let hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid;
  }
  return [lo, hi, (t - times[lo]) / (times[hi] - times[lo])];
}

function lerpRow(values, width, i, j, a) {
  const out = new Array(width);
  for (let k = 0; k < width; k++) out[k] = values[i * width + k] * (1 - a) + values[j * width + k] * a;
  return out;
}

function posesAt(rec, s) {
  const [i, j, a] = bracket(rec.time, s);
  const out = lerpRow(rec.poses, rec.width, i, j, a);
  for (let b = 0; b < rec.width / 7; b++) {
    const o = b * 7 + 3;
    const n = Math.hypot(out[o], out[o + 1], out[o + 2], out[o + 3]) || 1;
    for (let k = 0; k < 4; k++) out[o + k] = +(out[o + k] / n).toFixed(7);
    for (let k = 0; k < 3; k++) out[b * 7 + k] = +out[b * 7 + k].toFixed(6);
  }
  return out;
}

function percentile(sorted, p) {
  if (!sorted.length) return 0;
  return sorted[Math.min(sorted.length - 1, Math.floor(p * sorted.length))];
}

export async function startMockServer(options = {}) {
  const o = {
    port: 8765,
    host: '127.0.0.1',
    bundleDir: resolve(HERE, '../public/data/seed0'),
    sceneUrl: 'data/seed0/bundle.json',
    streamHz: 60,
    statusHz: 10,
    planningS: 0.3,
    stopS: 0.35,
    brakeS: 0.12,
    recoverS: 0.1,
    ...options,
  };
  const rec = loadRecording(o.bundleDir);
  const t0 = performance.now();
  const now = () => (performance.now() - t0) / 1000;

  const sim = {
    state: 'idle',
    s: rec.start,
    r: 0,
    decel: null, // { r0, t0, dur, then }
    timer: null, // { at, then }
    job: null,
    jobCount: 0,
  };
  const periods = [];
  let lastTick = performance.now();
  const clients = new Set();

  const broadcast = (msg) => {
    const text = JSON.stringify(msg);
    for (const ws of clients) if (ws.readyState === 1) ws.send(text);
  };

  const loopStats = () => {
    const sorted = periods.map((p) => Math.abs(p - 1) * 1000).sort((a, b) => a - b);
    const total = periods.reduce((a, b) => a + b, 0);
    return {
      rate_hz: total > 0 ? (periods.length * 1000) / total : 0,
      jitter_p50_us: percentile(sorted, 0.5),
      jitter_max_us: sorted.length ? sorted[sorted.length - 1] : 0,
      period_us: 1000,
    };
  };

  const status = () => ({
    type: 'status',
    t: now(),
    state: sim.state,
    loop: loopStats(),
    job: sim.job ? { id: sim.job.id, item: sim.job.item, phase: sim.job.phase, progress: Math.min(1, Math.max(0, (sim.s - rec.start) / (rec.end - rec.start))) } : null,
    fault: null,
  });

  const setState = (state) => {
    if (sim.state === state) return;
    sim.state = state;
    broadcast(status());
  };

  const startDecel = (dur, then) => {
    sim.decel = { r0: sim.r, t0: now(), dur, then };
  };

  // The stand-in control loop: advance the playhead, run timers and decelerations.
  const tick = () => {
    const nowMs = performance.now();
    const period = nowMs - lastTick;
    lastTick = nowMs;
    periods.push(period);
    let sum = periods.reduce((a, b) => a + b, 0);
    while (sum > 1000 && periods.length > 1) sum -= periods.shift();
    const dt = period / 1000;
    const t = now();
    if (sim.decel) {
      const d = sim.decel;
      const a = Math.min(1, (t - d.t0) / d.dur);
      // Average of the rates at the start and end of this step (linear ramp).
      const rNew = d.r0 * (1 - a);
      sim.s += ((sim.r + rNew) / 2) * dt;
      sim.r = rNew;
      if (a >= 1) {
        sim.decel = null;
        sim.r = 0;
        d.then();
      }
    } else {
      sim.s += sim.r * dt;
    }
    if (sim.s >= rec.end) {
      sim.s = rec.end;
      if (sim.state === 'moving') {
        sim.r = 0;
        sim.job = null;
        setState('idle');
      }
    }
    if (sim.timer && t >= sim.timer.at) {
      const fn = sim.timer.then;
      sim.timer = null;
      fn();
    }
  };
  const loop = setInterval(tick, 1);

  const stream = setInterval(() => {
    const s = sim.s;
    const ch = {};
    for (const c of rec.channels) {
      const [i, j, a] = bracket(c.time, s);
      const v = lerpRow(c.values, c.width, i, j, a);
      ch[c.id] = v.map((x) => +(c.id === 'qd' ? x * sim.r : x).toFixed(6));
    }
    let tool;
    if (rec.tool) {
      const [i, j, a] = bracket(rec.time, s);
      tool = lerpRow(rec.tool, 3, i, j, a).map((x) => +x.toFixed(6));
    }
    broadcast({ type: 'state', t: +now().toFixed(4), poses: posesAt(rec, s), tool, ch });
  }, 1000 / o.streamHz);
  const statusTimer = setInterval(() => broadcast(status()), 1000 / o.statusHz);

  const reply = (ws, msg) => ws.readyState === 1 && ws.send(JSON.stringify(msg));
  const error = (ws, id, cmd, code, message) => reply(ws, { type: 'error', id, cmd, code, message });

  const handle = (ws, text) => {
    let m;
    try {
      m = JSON.parse(text);
    } catch {
      return error(ws, null, null, 'malformed', 'message is not JSON');
    }
    if (!m || m.type !== 'command' || typeof m.id !== 'string' || typeof m.cmd !== 'string') {
      return error(ws, typeof m?.id === 'string' ? m.id : null, null, 'malformed', 'expected {type: "command", id, cmd}');
    }
    const { id, cmd } = m;
    switch (cmd) {
      case 'send_job': {
        const item = m.args?.item;
        if (typeof item !== 'string' || !rec.items.includes(item)) {
          return error(ws, id, cmd, 'invalid_argument', `args.item must be one of the scene's items, got ${JSON.stringify(item)}`);
        }
        if (sim.state === 'planning' || sim.state === 'moving' || sim.state === 'stopping') {
          return error(ws, id, cmd, 'busy', `a job is running (state ${sim.state})`);
        }
        if (sim.state !== 'idle') return error(ws, id, cmd, 'rejected', `state is ${sim.state}; send reset first`);
        sim.jobCount += 1;
        sim.job = { id: `J${sim.jobCount}`, item, phase: 'Planning' };
        if (sim.s >= rec.end - 1e-6) sim.s = rec.start;
        setState('planning');
        sim.timer = {
          at: now() + o.planningS,
          then: () => {
            sim.job.phase = 'Moving';
            sim.r = 1;
            setState('moving');
          },
        };
        return reply(ws, { type: 'ack', id, cmd, job: sim.job.id });
      }
      case 'stop': {
        if (sim.state !== 'planning' && sim.state !== 'moving') return error(ws, id, cmd, 'rejected', `nothing to stop (state ${sim.state})`);
        sim.timer = null;
        broadcast({ type: 'event', t: +now().toFixed(4), kind: 'stop', label: 'Stop' });
        if (sim.job) sim.job.phase = 'Stopping';
        setState('stopping');
        startDecel(o.stopS, () => {
          sim.job = null;
          setState('idle');
        });
        return reply(ws, { type: 'ack', id, cmd });
      }
      case 'estop': {
        reply(ws, { type: 'ack', id, cmd });
        if (sim.state === 'estop') return undefined;
        sim.timer = null;
        broadcast({ type: 'event', t: +now().toFixed(4), kind: 'stop', label: 'Emergency stop' });
        if (sim.job) sim.job.phase = 'Braking';
        setState('estop');
        startDecel(o.brakeS, () => {
          sim.job = null;
          broadcast(status());
        });
        return undefined;
      }
      case 'reset': {
        if (sim.state === 'idle') return reply(ws, { type: 'ack', id, cmd });
        if (sim.state !== 'estop' && sim.state !== 'fault') return error(ws, id, cmd, 'rejected', `reset is for estop or fault (state ${sim.state})`);
        if (sim.r > 0 || sim.decel) return error(ws, id, cmd, 'rejected', 'the arm is still moving');
        setState('recovering');
        sim.timer = { at: now() + o.recoverS, then: () => setState('idle') };
        return reply(ws, { type: 'ack', id, cmd });
      }
      default:
        return error(ws, id, cmd, 'unknown_command', `unknown command "${cmd}"`);
    }
  };

  const wss = new WebSocketServer({ port: o.port, host: o.host });
  await new Promise((res, rej) => {
    wss.once('listening', res);
    wss.once('error', rej);
  });
  wss.on('connection', (ws) => {
    clients.add(ws);
    ws.on('close', () => clients.delete(ws));
    ws.on('message', (data) => handle(ws, String(data)));
    reply(ws, {
      type: 'hello',
      protocol: 'amc-live',
      version: 1,
      source: 'mock',
      server: 'viewer/dev/mock-live-server.mjs',
      scene: { bundle: o.sceneUrl },
      bodies: rec.bodies,
      tool: rec.tool !== null,
      channels: rec.channels.map((c) => ({
        id: c.id,
        label: c.label,
        unit: c.unit,
        limits: c.limits,
        source: `mock: replay of recorded run ${rec.id}`,
      })),
      items: rec.items,
      commands: ['send_job', 'stop', 'estop', 'reset'],
    });
    reply(ws, status());
  });

  const port = wss.address().port;
  return {
    port,
    url: `ws://${o.host}:${port}`,
    sim,
    async close() {
      clearInterval(loop);
      clearInterval(stream);
      clearInterval(statusTimer);
      for (const ws of clients) ws.terminate();
      await new Promise((res) => wss.close(() => res()));
    },
  };
}

// CLI
if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const args = process.argv.slice(2);
  const opt = (name, def) => {
    const i = args.indexOf(`--${name}`);
    return i >= 0 ? args[i + 1] : def;
  };
  const server = await startMockServer({
    port: Number(opt('port', '8765')),
    bundleDir: resolve(opt('bundle', resolve(HERE, '../public/data/seed0'))),
    sceneUrl: opt('scene', 'data/seed0/bundle.json'),
  });
  console.log(`mock live server on ${server.url} (replaying ${opt('bundle', 'public/data/seed0')})`);
  console.log(`open the viewer with ?live=${server.url}`);
}
