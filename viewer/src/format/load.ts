// Fetching a bundle: manifest, bundle.json, then its gzip buffers (decompressed in the browser
// with DecompressionStream, so the size on the wire is the gzip size on any static host).

import { checkBundleJson, checkManifestJson, decodeBundle, decodeScene, FormatError, type BufferMap, type DecodedRun } from './parse';
import type { BundleJson, ManifestJson, SceneData } from './types';

export class LoadError extends Error {
  constructor(
    message: string,
    readonly url: string,
  ) {
    super(message);
    this.name = 'LoadError';
  }
}

export type Progress = (loaded: number, total: number) => void;

async function fetchOk(url: string, signal?: AbortSignal): Promise<Response> {
  let res: Response;
  try {
    res = await fetch(url, { signal });
  } catch (e) {
    if ((e as Error).name === 'AbortError') throw e;
    throw new LoadError(`could not reach ${url} (${(e as Error).message})`, url);
  }
  if (!res.ok) throw new LoadError(`${url} returned HTTP ${res.status}`, url);
  return res;
}

export async function fetchJson(url: string, signal?: AbortSignal): Promise<unknown> {
  const res = await fetchOk(url, signal);
  const text = await res.text();
  try {
    return JSON.parse(text);
  } catch (e) {
    throw new LoadError(`${url} is not valid JSON (${(e as Error).message})`, url);
  }
}

export function isGzip(bytes: Uint8Array): boolean {
  return bytes.length >= 2 && bytes[0] === 0x1f && bytes[1] === 0x8b;
}

export async function gunzip(bytes: Uint8Array): Promise<ArrayBuffer> {
  const stream = new Blob([bytes as BlobPart]).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Response(stream).arrayBuffer();
}

async function fetchBytes(url: string, onBytes: (n: number) => void, signal?: AbortSignal): Promise<Uint8Array> {
  const res = await fetchOk(url, signal);
  if (!res.body) {
    const b = new Uint8Array(await res.arrayBuffer());
    onBytes(b.length);
    return b;
  }
  const reader = res.body.getReader();
  const parts: Uint8Array[] = [];
  let size = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    parts.push(value);
    size += value.length;
    onBytes(value.length);
  }
  const out = new Uint8Array(size);
  let o = 0;
  for (const p of parts) {
    out.set(p, o);
    o += p.length;
  }
  return out;
}

export async function loadManifest(url: string, signal?: AbortSignal): Promise<ManifestJson> {
  const raw = await fetchJson(url, signal);
  try {
    return checkManifestJson(raw, url);
  } catch (e) {
    if (e instanceof FormatError) throw new LoadError(e.message, url);
    throw e;
  }
}

async function loadBuffers(base: string, json: BundleJson, progress?: Progress, signal?: AbortSignal): Promise<BufferMap> {
  const total = json.buffers.reduce((s, b) => s + (b.gzipLength ?? b.byteLength), 0);
  let loaded = 0;
  progress?.(0, total);
  const entries = await Promise.all(
    json.buffers.map(async (b) => {
      const url = new URL(b.uri, base).href;
      const bytes = await fetchBytes(
        url,
        (n) => {
          loaded += n;
          progress?.(Math.min(loaded, total), total);
        },
        signal,
      );
      // A host may already have removed the gzip layer (Content-Encoding); check the magic bytes.
      let raw: ArrayBuffer;
      try {
        raw = isGzip(bytes) ? await gunzip(bytes) : (bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer);
      } catch (e) {
        throw new LoadError(`${url} could not be decompressed (${(e as Error).message})`, url);
      }
      if (raw.byteLength !== b.byteLength) {
        throw new LoadError(`${url} has ${raw.byteLength} bytes after decompression, bundle.json says ${b.byteLength}`, url);
      }
      return [b.uri, raw] as const;
    }),
  );
  return new Map(entries);
}

export interface LoadedRun {
  url: string;
  run: DecodedRun;
}

/** bundle.json and all its buffers, decoded. Errors name the file and what was wrong. */
export async function loadBundle(url: string, progress?: Progress, signal?: AbortSignal): Promise<LoadedRun> {
  const raw = await fetchJson(url, signal);
  try {
    const json = checkBundleJson(raw, url);
    const buffers = await loadBuffers(url, json, progress, signal);
    return { url, run: decodeBundle(json, buffers) };
  } catch (e) {
    if (e instanceof FormatError) throw new LoadError(e.message, url);
    throw e;
  }
}

/** Only the scene of a bundle (live mode): skips frames and channels if they share no buffer. */
export async function loadScene(url: string, progress?: Progress, signal?: AbortSignal): Promise<{ json: BundleJson; scene: SceneData }> {
  const raw = await fetchJson(url, signal);
  try {
    const json = checkBundleJson(raw, url);
    const needed = new Set(json.scene.meshes.flatMap((m) => [m.positions.buffer, m.normals.buffer, m.indices.buffer]));
    const subset: BundleJson = { ...json, buffers: json.buffers.filter((b) => needed.has(b.uri)) };
    const buffers = await loadBuffers(url, subset, progress, signal);
    return { json, scene: decodeScene(json, buffers) };
  } catch (e) {
    if (e instanceof FormatError) throw new LoadError(e.message, url);
    throw e;
  }
}
