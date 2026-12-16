import { describe, expect, it } from 'vitest';
import { analyseStop, toolPathLength } from '../../src/core/stops';
import { decodeBundle } from '../../src/format/parse';
import { RunStore, Series } from '../../src/data/store';
import { fixtureBundle } from './helpers';

describe('Series', () => {
  it('grows, brackets, samples and trims', () => {
    const s = new Series(2, 2);
    for (let i = 0; i < 10; i++) s.push(i, [i, -i]);
    s.push(5, [99, 99]); // out of order: dropped
    expect(s.count).toBe(10);
    expect(s.bracket(2.25)).toEqual({ i: 2, j: 3, a: 0.25 });
    const out = [0, 0];
    s.sample(2.25, out);
    expect(out).toEqual([2.25, -2.25]);
    s.sample(-3, out);
    expect(out).toEqual([0, -0]);
    s.trimBefore(4.5);
    expect(s.start).toBe(4);
    expect(s.end).toBe(9);
  });
});

describe('RunStore', () => {
  it('interpolates poses: position lerp, quaternion along the short arc', () => {
    const { json, buffers } = fixtureBundle();
    const store = RunStore.fromRun(decodeBundle(json, buffers));
    const out = new Float32Array(7);
    store.posesAt(0.25, out);
    expect(out[0]).toBeCloseTo(0.25, 6);
    // Halfway between 0 and 45 degrees about z: 22.5 degrees.
    const angle = 2 * Math.atan2(out[6], out[3]);
    expect((angle * 180) / Math.PI).toBeCloseTo(22.5, 1);
    expect(Math.hypot(out[3], out[4], out[5], out[6])).toBeCloseTo(1, 6);
  });

  it('measures tool path length between two times', () => {
    const { json, buffers } = fixtureBundle();
    const store = RunStore.fromRun(decodeBundle(json, buffers));
    expect(toolPathLength(store, 0.25, 0.75)).toBeCloseTo(0.5, 6);
  });
});

describe('stop analysis', () => {
  function storeWithStop(): RunStore {
    const { json, buffers } = fixtureBundle();
    const store = RunStore.fromRun(decodeBundle(json, buffers));
    // Replace qd with a ramp to zero at t = 0.75 (fixture data).
    const qd = store.channels.get('qd')!.series;
    qd.count = 0;
    for (let i = 0; i <= 100; i++) {
      const t = i / 100;
      const v = t < 0.5 ? 1 : Math.max(0, 1 - (t - 0.5) / 0.25);
      qd.push(t, [v, -v]);
    }
    store.events = [{ t: 0.5, kind: 'stop', label: 'Emergency stop' }];
    return store;
  }

  it('finds standstill from joint speeds and measures the tool travel', () => {
    const s = analyseStop(storeWithStop(), { t: 0.5, kind: 'stop', label: 'Emergency stop' });
    expect(s.tEnd).toBeCloseTo(0.75, 2);
    expect(s.duration).toBeCloseTo(0.25, 2);
    expect(s.distance).toBeCloseTo(0.25, 2); // tool moves 1 m/s along x in the fixture
  });

  it('uses the producer end time when given', () => {
    const s = analyseStop(storeWithStop(), { t: 0.5, kind: 'stop', label: 'x', t_end: 0.6 });
    expect(s.tEnd).toBe(0.6);
    expect(s.rule).toContain('producer');
  });

  it('reports a stop still in progress as open', () => {
    const store = storeWithStop();
    const qd = store.channels.get('qd')!.series;
    qd.count = 60; // data ends at 0.59 s, before standstill
    const s = analyseStop(store, { t: 0.5, kind: 'stop', label: 'x' });
    expect(s.tEnd).toBeNull();
    expect(s.distance).toBeNull();
  });
});
