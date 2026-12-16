import { describe, expect, it } from 'vitest';
import { checkBundleJson, checkManifestJson, decodeBundle, FormatError, octDecode, readView } from '../../src/format/parse';
import { isGzip } from '../../src/format/load';
import { decodeFromDisk, fixtureBundle, readBundleFromDisk, SEED0_DIR } from './helpers';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';

describe('bundle envelope', () => {
  it('accepts the fixture bundle', () => {
    expect(() => fixtureBundle()).not.toThrow();
  });

  it.each([
    [{ format: 'other', version: 1 }, 'format'],
    [{ format: 'amc-viewer-bundle', version: 2 }, 'version 2 is not supported'],
    [{ format: 'amc-viewer-bundle', version: 1 }, 'time'],
  ])('rejects %j with a message naming the field', (raw, msg) => {
    expect(() => checkBundleJson(raw)).toThrow(FormatError);
    expect(() => checkBundleJson(raw)).toThrow(msg);
  });

  it('rejects buffer uris that leave the bundle folder', () => {
    const { json } = fixtureBundle();
    const bad = structuredClone(json);
    bad.buffers[0].uri = '../secret.bin';
    expect(() => checkBundleJson(bad)).toThrow('must be a file name next to bundle.json');
  });

  it('accepts a minor version bump and fills absent optional lists', () => {
    const { json } = fixtureBundle();
    const next = structuredClone(json) as unknown as Record<string, unknown>;
    next.version = 1.3;
    delete next.events;
    delete next.overlays;
    const ok = checkBundleJson(next);
    expect(ok.events).toEqual([]);
    expect(ok.overlays).toEqual({});
  });

  it('checks the manifest', () => {
    expect(() => checkManifestJson({ format: 'amc-viewer-manifest', version: 1, scenarios: [{ id: 'a', bundle: 'a/bundle.json' }] })).not.toThrow();
    expect(() => checkManifestJson({ format: 'amc-viewer-manifest', version: 1, scenarios: [{ id: 'a' }] })).toThrow('needs id and bundle');
  });
});

describe('views and decoding', () => {
  it('rejects a view outside its buffer', () => {
    const { buffers } = fixtureBundle();
    expect(() => readView(buffers, { buffer: 'fixture.bin', offset: 0, count: 1e6, type: 'f32', components: 1 }, 'f32', 'x')).toThrow('outside buffer');
    expect(() => readView(buffers, { buffer: 'nope', offset: 0, count: 1, type: 'f32', components: 1 }, 'f32', 'x')).toThrow('was not loaded');
    expect(() => readView(buffers, { buffer: 'fixture.bin', offset: 0, count: 1, type: 'u16', components: 1 }, 'f32', 'x')).toThrow('expected type f32');
  });

  it('decodes the fixture: mesh, frames, channels, sorted events', () => {
    const { json, buffers } = fixtureBundle();
    const run = decodeBundle(json, buffers);
    const mesh = run.scene.meshes[0];
    expect(Array.from(mesh.positions)).toEqual([0, 0, 0, 2, 0, 0, 0, 4, 0]);
    expect(Array.from(mesh.normals)).toEqual([0, 0, 1, 0, 0, 1, 0, 0, 1]);
    expect(run.frames.time.length).toBe(3);
    expect(run.channels[0].values.length).toBe(10);
    expect(run.events.map((e) => e.kind)).toEqual(['grasp', 'release']);
  });

  it('rejects mesh indices past the vertex count', () => {
    const { json, buffers } = fixtureBundle();
    const view = new Uint16Array(buffers.get('fixture.bin')!, json.scene.meshes[0].indices.offset, 3);
    view[2] = 7;
    expect(() => decodeBundle(json, buffers)).toThrow('index 7 is out of range');
  });

  it('octahedral decoding gives unit normals in every octant', () => {
    const e = new Int16Array([0, 0, 32767, 0, 0, 32767, -32767, 0, 0, -32767, 16384, 16383, -20000, -12767, 32767, 32767]);
    const n = octDecode(e);
    for (let i = 0; i < n.length; i += 3) expect(Math.hypot(n[i], n[i + 1], n[i + 2])).toBeCloseTo(1, 6);
    expect(Array.from(n.subarray(0, 3))).toEqual([0, 0, 1]);
    expect(n[3]).toBeCloseTo(1, 6);
    // (1, 1) is the -z pole's neighbourhood: z must be negative.
    expect(n[n.length - 1]).toBeLessThan(0);
  });
});

describe('the exported seed 0 bundle (real run)', () => {
  it('is gzip on disk, and its buffers match bundle.json', () => {
    const { json } = readBundleFromDisk(SEED0_DIR);
    for (const b of json.buffers) expect(isGzip(readFileSync(join(SEED0_DIR, b.uri)))).toBe(true);
  });

  it('decodes: 15 tracked bodies, unit quaternions, meshes inside their bounds', () => {
    const run = decodeFromDisk(SEED0_DIR);
    expect(run.frames.bodies).toBe(15); // 7 arm bodies and 8 grocery items
    const p = run.frames.poses;
    let worstQuat = 0;
    for (let i = 0; i < p.length; i += 7) {
      worstQuat = Math.max(worstQuat, Math.abs(Math.hypot(p[i + 3], p[i + 4], p[i + 5], p[i + 6]) - 1));
    }
    expect(worstQuat).toBeLessThan(1e-5);
    let tris = 0;
    let outside = 0;
    run.json.scene.meshes.forEach((m, k) => {
      const pos = run.scene.meshes[k].positions;
      for (let i = 0; i < pos.length; i++) {
        const c = i % 3;
        if (pos[i] < m.positions.min[c] - 1e-6 || pos[i] > m.positions.max[c] + 1e-6) outside++;
      }
      tris += m.triangleCount;
    });
    expect(outside).toBe(0);
    expect(tris).toBe(121783);
    expect(run.channels.map((c) => c.meta.id)).toEqual(['q', 'qd', 'tau', 'e']);
    // Torque and tracking error come from the producer's signals file, and say so.
    expect(run.channels.find((c) => c.meta.id === 'tau')?.meta.source).toContain('computed_torque_seed0.csv');
    expect(run.json.events.filter((e) => e.kind === 'grasp')).toHaveLength(8);
    expect(run.json.events.filter((e) => e.kind === 'release')).toHaveLength(8);
    expect(Object.keys(run.json.overlays).sort()).toEqual(['path', 'tree']);
  });
});
