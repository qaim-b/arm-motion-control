// LiveSource against the mock server in dev/ (a test tool that replays the seed 0 recording).

import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { startMockServer, type MockServer } from '../../dev/mock-live-server.mjs';
import { analyseStop } from '../../src/core/stops';
import { CommandError, LiveSource } from '../../src/data/source';
import type { LiveStatus } from '../../src/format/types';
import { SEED0_DIR, sceneFromDisk } from './helpers';

let server: MockServer;
let live: LiveSource;
const statuses: LiveStatus[] = [];

function until(cond: () => boolean, timeoutMs = 4000, what = 'condition'): Promise<void> {
  return new Promise((resolve, reject) => {
    const start = Date.now();
    const id = setInterval(() => {
      if (cond()) {
        clearInterval(id);
        resolve();
      } else if (Date.now() - start > timeoutMs) {
        clearInterval(id);
        reject(new Error(`timed out waiting for ${what}`));
      }
    }, 10);
  });
}

beforeAll(async () => {
  server = await startMockServer({ port: 0, bundleDir: SEED0_DIR, sceneUrl: 'data/seed0/bundle.json' });
  live = new LiveSource(server.url, { baseUrl: 'http://viewer.test/', sceneLoader: sceneFromDisk, reconnectMs: 0 });
  live.subscribe((e) => e.type === 'status' && statuses.push(e.status));
});

afterAll(async () => {
  live?.close();
  await server?.close();
});

describe('LiveSource with the mock server', () => {
  it('connects, reads hello, and builds a store from the scene bundle', async () => {
    const store = await live.start();
    expect(live.hello?.protocol).toBe('amc-live');
    expect(live.hello?.source).toBe('mock');
    expect(store.scene.tracked.length).toBe(15); // 7 arm bodies and 8 grocery items
    expect([...store.channels.keys()]).toEqual(['q', 'qd']);
    await until(() => store.frames.count > 5, 3000, 'state messages');
    expect(store.tool!.count).toBeGreaterThan(5);
    expect(statuses.at(-1)?.state).toBe('idle');
    expect(statuses.at(-1)?.loop?.rate_hz).toBeGreaterThan(0);
  });

  it('refuses a job for an unknown item, with the server error code', async () => {
    await expect(live.send({ cmd: 'send_job', args: { item: 'nothing' } })).rejects.toMatchObject({ code: 'invalid_argument' });
  });

  it('runs a job, brakes on emergency stop, and measures the stop', async () => {
    const ack = await live.send({ cmd: 'send_job', args: { item: 'rice_bag_03' } });
    expect(ack.job).toMatch(/^J\d+$/);
    await until(() => statuses.at(-1)?.state === 'moving', 3000, 'moving');
    await expect(live.send({ cmd: 'send_job', args: { item: 'rice_bag_03' } })).rejects.toMatchObject({ code: 'busy' });
    await new Promise((r) => setTimeout(r, 900)); // let the arm get up to speed
    await live.send({ cmd: 'estop' });
    const store = live.store!;
    await until(() => store.events.some((e) => e.kind === 'stop'), 2000, 'stop event');
    await until(() => statuses.at(-1)?.state === 'estop' && server.sim.r === 0, 3000, 'standstill');
    await new Promise((r) => setTimeout(r, 300)); // data after standstill
    const stop = analyseStop(store, store.events.find((e) => e.kind === 'stop')!);
    expect(stop.tEnd).not.toBeNull();
    // The mock brakes over 0.12 s; allow for timer granularity and the 60 Hz stream.
    expect(stop.duration!).toBeGreaterThan(0.05);
    expect(stop.duration!).toBeLessThan(0.4);
    expect(stop.distance!).toBeGreaterThan(0);
  });

  it('rejects a job while stopped, then resets to idle', async () => {
    await expect(live.send({ cmd: 'send_job', args: { item: 'rice_bag_03' } })).rejects.toBeInstanceOf(CommandError);
    await live.send({ cmd: 'reset' });
    await until(() => statuses.at(-1)?.state === 'idle', 3000, 'idle after reset');
  });

  it('reports a malformed command as an error', async () => {
    await expect(live.send({ cmd: 'dance' } as never)).rejects.toMatchObject({ code: 'unknown_command' });
  });
});
