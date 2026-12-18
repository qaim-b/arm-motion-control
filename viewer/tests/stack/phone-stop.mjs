// STOP from the phone screen, against the real stack (robot-control-server's kitchen demo:
// rcs_plant + rcs_server + rcs_bridge in Docker), measured from logs.
//
// Needs: the kitchen stack (docker compose -f docker/compose.yml --env-file docker/kitchen.env
// --profile demo up -d, in robot-control-server) and this viewer's dev server (npm run dev).
//
// Each trial: a fresh kitchen (plant and server restarted), the phone page at 390 x 844 with
// touch, a tap on an item, a tap on STOP a set time after the arm starts moving, then:
//   phone log (window.__phoneLog, performance.now() in ms, one clock):
//     press -> ack of the estop        the command's round trip through bridge, API, server
//     press -> first streamed state at rest (every |qd| < 0.01 rad/s): what the phone sees;
//                                      includes the stream's way back (60 Hz frames)
//   server binary log (rcs_server --log-file, one record per 1 ms cycle, read with
//   bench/kitchen/estop_times.py): EStop event in the loop -> stop_done (arm at rest)
//   controller time on the stream: the bridge's stop event -> first state at rest
// Then Start again (reset) on the phone and a check that it is Ready.
//
//   node tests/stack/phone-stop.mjs [--trials 6] [--item rice] [--out FILE]
import { chromium } from '@playwright/test';
import { execFileSync } from 'node:child_process';
import { writeFileSync } from 'node:fs';
import { resolve } from 'node:path';

const args = process.argv.slice(2);
const opt = (n, d) => (args.includes(`--${n}`) ? args[args.indexOf(`--${n}`) + 1] : d);
const TRIALS = Number(opt('trials', 6));
const ITEM = opt('item', 'rice');
const OUT = opt('out', '../docs/results/kitchen_helper/phone_stop.json');
const RCS = resolve(opt('rcs', '../../robot-control-server'));
const PAGE = opt('page', 'http://localhost:5173/phone.html?live=ws://localhost:8765');
const DELAYS = [1.0, 1.6, 2.2, 2.8, 3.4, 4.0]; // s after the arm starts moving
const COMPOSE = ['compose', '-f', 'docker/compose.yml', '--env-file', 'docker/kitchen.env', '--profile', 'demo'];
const LOG = '/ws/build/robot-control-server/logs/kitchen.rcslog';
const env = { ...process.env, MSYS_NO_PATHCONV: '1' };

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const docker = (a) => execFileSync('docker', a, { cwd: RCS, env, encoding: 'utf8' });

async function freshKitchen() {
  try { docker([...COMPOSE, 'stop', 'server', 'plant']); } catch {}
  for (let i = 0; ; i++) {
    try { docker([...COMPOSE, 'up', '-d']); break; } catch (e) { if (i > 4) throw e; await sleep(3000); }
  }
  for (let end = Date.now() + 180000; Date.now() < end; await sleep(1000)) {
    if (docker(['inspect', '-f', '{{.State.Health.Status}}', 'rcs-server-1']).trim() === 'healthy') return;
  }
  throw new Error('server not healthy');
}

const browser = await chromium.launch();
const ctx = await browser.newContext({ viewport: { width: 390, height: 844 }, deviceScaleFactor: 2, hasTouch: true, isMobile: true });
const results = [];
let unclean_restarts = 0;
for (let n = 0; n < TRIALS; n++) {
  const delay = DELAYS[n % DELAYS.length];
  // A restart on Docker Desktop sometimes comes up faulted (the server starts before the plant's
  // image is live, or an overrun storm): count it and restart again.
  let page;
  for (let attempt = 1; ; attempt++) {
    await freshKitchen();
    page = await ctx.newPage();
    await page.goto(PAGE);
    const ok = await page.waitForFunction(() => document.body.dataset.mode === 'idle' && !document.querySelector(`button[data-item="rice"]`).disabled, null, { timeout: 30000 }).then(() => true, () => false);
    if (ok) break;
    unclean_restarts++;
    console.log(`trial ${n}: restart ${attempt} not ready (mode ${await page.evaluate(() => document.body.dataset.mode)})`);
    await page.close();
    if (attempt >= 4) throw new Error('kitchen never came up ready');
  }
  const log = () => page.evaluate(() => window.__phoneLog);
  await sleep(1000);
  await page.tap(`button[data-item="${ITEM}"]`);
  await page.waitForFunction(() => window.__phoneLog.some((e) => e.k === 'rest' && e.rest === false), null, { timeout: 15000 });
  const tMove = (await log()).find((e) => e.k === 'rest' && e.rest === false).w;
  await page.waitForFunction((t) => performance.now() >= t, tMove + delay * 1000, { timeout: 15000, polling: 1 });
  // Press while the arm is moving: the first frame after the delay with a joint faster than
  // 0.2 rad/s (the plan has short holds at rest around the grasp and the release).
  await page.waitForFunction(() => window.__qdMax > 0.2, null, { timeout: 15000, polling: 1 });
  const qdAtPress = await page.evaluate(() => window.__qdMax);
  await page.tap('button.stop');
  try {
    await page.waitForFunction(() => {
      const L = window.__phoneLog;
      const p = L.findLastIndex((e) => e.k === 'press_stop');
      return p >= 0 && L.slice(p).some((e) => e.k === 'rest_after_stop') && document.body.dataset.mode === 'stopped';
    }, null, { timeout: 10000 });
  } catch (e) {
    const L = await log();
    const r = { trial: n, item: ITEM, stop_after_motion_s: delay, failed: 'no stop seen within 10 s', mode: await page.evaluate(() => document.body.dataset.mode), log_tail: L.slice(-25) };
    console.log(JSON.stringify(r));
    results.push(r);
    await page.close();
    continue;
  }
  await sleep(1500); // the logger thread writes the ring to disk
  const L = await log();
  const pi = L.findLastIndex((e) => e.k === 'press_stop');
  const press = L[pi];
  const after = L.slice(pi);
  const ack = after.find((e) => e.k === 'ack' && e.id === press.id);
  const restSeen = after.find((e) => e.k === 'rest_after_stop');
  const ev = after.find((e) => e.k === 'event');
  const line = await page.textContent('.line');
  let server = null;
  try {
    const rows = docker(['exec', '-w', '/ws/robot-control-server', 'rcs-server-1', 'python3', 'bench/kitchen/estop_times.py', LOG]).trim().split('\n').map((l) => JSON.parse(l));
    server = rows[rows.length - 1];
  } catch (e) { server = { error: String(e).slice(0, 200) }; }
  if (n === 0) await page.screenshot({ path: resolve(OUT, '..', 'phone_stopped.png') }).catch(() => {});
  // Start again, and back to Ready.
  await page.tap('button.again');
  await page.waitForFunction(() => document.body.dataset.mode === 'idle', null, { timeout: 10000 }).catch(() => {});
  const r = {
    trial: n,
    item: ITEM,
    stop_after_motion_s: delay,
    phone_qd_max_at_press: qdAtPress,
    press_to_ack_ms: ack ? ack.w - press.w : null,
    press_to_rest_seen_ms: restSeen ? restSeen.w - press.w : null,
    stream_event_to_rest_s: ev && restSeen ? restSeen.t - ev.t : null,
    server_log: server,
    phone_line_when_stopped: line,
    ready_after_start_again: (await page.evaluate(() => document.body.dataset.mode)) === 'idle',
  };
  console.log(JSON.stringify(r));
  results.push(r);
  await page.close();
}
await browser.close();
const med = (v) => { const s = v.filter((x) => typeof x === 'number').sort((a, b) => a - b); return s.length ? s[Math.floor((s.length - 1) / 2)] : null; };
const max = (v) => Math.max(...v.filter((x) => typeof x === 'number'));
const summary = {
  when: new Date().toISOString(),
  page: PAGE,
  trials: results.length,
  unclean_restarts,
  stopped_every_time: results.every((r) => r.press_to_rest_seen_ms !== null && r.server_log && r.server_log.brake_s !== undefined),
  press_to_ack_ms: { median: med(results.map((r) => r.press_to_ack_ms)), max: max(results.map((r) => r.press_to_ack_ms)) },
  server_estop_to_rest_ms: { median: med(results.map((r) => r.server_log?.brake_s * 1000)), max: max(results.map((r) => r.server_log?.brake_s * 1000)) },
  press_to_rest_seen_on_phone_ms: { median: med(results.map((r) => r.press_to_rest_seen_ms)), max: max(results.map((r) => r.press_to_rest_seen_ms)) },
  max_joint_speed_at_estop_rad_s: max(results.map((r) => r.server_log?.max_qd_at_estop)),
  hold_after_rest: { checked_s: Math.min(...results.map((r) => r.server_log?.hold_s ?? 0)), max_drift_rad: max(results.map((r) => r.server_log?.hold_drift_rad)), max_qd_rad_s: max(results.map((r) => r.server_log?.hold_max_qd)) },
};
writeFileSync(OUT, JSON.stringify({ summary, results }, null, 1) + '\n');
console.log(JSON.stringify(summary, null, 1));
