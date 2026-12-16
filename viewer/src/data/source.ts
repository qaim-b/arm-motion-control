// Where the data comes from. RecordedSource reads a static bundle once; LiveSource follows a
// WebSocket stream (FORMAT.md, "Live stream") and sends commands upstream on the same socket.

import { loadBundle, loadScene, type Progress } from '../format/load';
import {
  LIVE_PROTOCOL,
  SUPPORTED_MAJOR,
  type BundleJson,
  type ChannelMeta,
  type LiveAck,
  type LiveCommand,
  type LiveError,
  type LiveHello,
  type LiveServerMessage,
  type LiveStatus,
  type SceneData,
} from '../format/types';
import { RunStore } from './store';

export type ConnectionState = 'connecting' | 'open' | 'closed' | 'error';

export type SourceEvent =
  | { type: 'update' }
  | { type: 'status'; status: LiveStatus }
  | { type: 'connection'; state: ConnectionState; detail: string }
  | { type: 'hello'; hello: LiveHello };

export interface DataSource {
  readonly kind: 'recorded' | 'live';
  /** Resolves with the store once the scene (and, when recorded, all data) is loaded. */
  start(progress?: Progress): Promise<RunStore>;
  subscribe(fn: (e: SourceEvent) => void): () => void;
  close(): void;
}

class Emitter {
  private fns = new Set<(e: SourceEvent) => void>();
  subscribe(fn: (e: SourceEvent) => void): () => void {
    this.fns.add(fn);
    return () => this.fns.delete(fn);
  }
  emit(e: SourceEvent): void {
    for (const fn of this.fns) fn(e);
  }
}

export class RecordedSource implements DataSource {
  readonly kind = 'recorded';
  private emitter = new Emitter();
  private abort = new AbortController();
  title = '';
  json: BundleJson | null = null;

  constructor(readonly bundleUrl: string) {}

  async start(progress?: Progress): Promise<RunStore> {
    const { run } = await loadBundle(this.bundleUrl, progress, this.abort.signal);
    this.title = run.json.title;
    this.json = run.json;
    return RunStore.fromRun(run);
  }

  subscribe(fn: (e: SourceEvent) => void): () => void {
    return this.emitter.subscribe(fn);
  }

  close(): void {
    this.abort.abort();
  }
}

// ---------------------------------------------------------------------------------------------
// Live
// ---------------------------------------------------------------------------------------------

export class CommandError extends Error {
  constructor(
    readonly code: string,
    message: string,
  ) {
    super(message);
    this.name = 'CommandError';
  }
}

export interface LiveOptions {
  /** URL that hello.scene.bundle is resolved against (the viewer's base URL). */
  baseUrl: string;
  /** Seconds of history kept for scrubbing and plots. */
  keepSeconds?: number;
  helloTimeoutMs?: number;
  commandTimeoutMs?: number;
  /** Retry delay after the socket closes; 0 disables reconnecting. */
  reconnectMs?: number;
  /** Injected in tests. */
  sceneLoader?: (url: string, progress?: Progress) => Promise<{ scene: SceneData }>;
  WebSocketImpl?: typeof WebSocket;
}

export class LiveSource implements DataSource {
  readonly kind = 'live';
  hello: LiveHello | null = null;
  status: LiveStatus | null = null;
  connection: ConnectionState = 'connecting';
  store: RunStore | null = null;
  private emitter = new Emitter();
  private ws: WebSocket | null = null;
  private pending = new Map<string, { resolve: (a: LiveAck) => void; reject: (e: Error) => void; timer: ReturnType<typeof setTimeout> }>();
  private nextId = 1;
  private closed = false;
  private bodyCount = 0;
  private lastTrim = 0;
  private opts: Required<Omit<LiveOptions, 'sceneLoader' | 'WebSocketImpl'>> & Pick<LiveOptions, 'sceneLoader' | 'WebSocketImpl'>;

  constructor(
    readonly url: string,
    options: LiveOptions,
  ) {
    this.opts = {
      keepSeconds: 120,
      helloTimeoutMs: 5000,
      commandTimeoutMs: 3000,
      reconnectMs: 2000,
      ...options,
    };
  }

  subscribe(fn: (e: SourceEvent) => void): () => void {
    return this.emitter.subscribe(fn);
  }

  private setConnection(state: ConnectionState, detail: string): void {
    this.connection = state;
    this.emitter.emit({ type: 'connection', state, detail });
  }

  start(progress?: Progress): Promise<RunStore> {
    return new Promise<RunStore>((resolve, reject) => {
      let settled = false;
      const fail = (msg: string) => {
        if (settled) return;
        settled = true;
        reject(new Error(msg));
      };
      const timer = setTimeout(() => {
        fail(`no hello from ${this.url} within ${this.opts.helloTimeoutMs / 1000} s`);
        this.close();
      }, this.opts.helloTimeoutMs);
      this.connect(async (hello) => {
        if (settled) return;
        try {
          const store = await this.buildStore(hello, progress);
          clearTimeout(timer);
          settled = true;
          resolve(store);
        } catch (e) {
          clearTimeout(timer);
          fail((e as Error).message);
        }
      }, (msg) => {
        clearTimeout(timer);
        fail(msg);
      });
    });
  }

  private connect(onHello: (h: LiveHello) => void, onFirstError: (msg: string) => void): void {
    const Impl = this.opts.WebSocketImpl ?? WebSocket;
    this.setConnection('connecting', this.url);
    let ws: WebSocket;
    try {
      ws = new Impl(this.url);
    } catch (e) {
      this.setConnection('error', (e as Error).message);
      onFirstError(`cannot open ${this.url}: ${(e as Error).message}`);
      return;
    }
    this.ws = ws;
    let opened = false;
    ws.onopen = () => {
      opened = true;
      this.setConnection('open', this.url);
    };
    ws.onerror = () => {
      if (!opened) onFirstError(`could not connect to ${this.url}; is the live server running?`);
    };
    ws.onclose = (ev) => {
      for (const [, p] of this.pending) {
        clearTimeout(p.timer);
        p.reject(new CommandError('disconnected', 'connection closed before the server answered'));
      }
      this.pending.clear();
      if (this.closed) {
        this.setConnection('closed', 'closed by the viewer');
        return;
      }
      this.setConnection('closed', ev.reason || `connection lost (code ${ev.code})`);
      if (opened && this.opts.reconnectMs > 0) {
        setTimeout(() => {
          if (!this.closed) this.connect(() => undefined, () => undefined);
        }, this.opts.reconnectMs);
      }
    };
    ws.onmessage = (ev) => {
      let msg: LiveServerMessage;
      try {
        msg = JSON.parse(String(ev.data)) as LiveServerMessage;
      } catch {
        return; // not JSON: ignore
      }
      this.handle(msg, onHello);
    };
  }

  private async buildStore(hello: LiveHello, progress?: Progress): Promise<RunStore> {
    if (hello.protocol !== LIVE_PROTOCOL || Math.floor(hello.version) !== SUPPORTED_MAJOR) {
      throw new Error(`server speaks ${hello.protocol} ${hello.version}; this viewer reads ${LIVE_PROTOCOL} ${SUPPORTED_MAJOR}.x`);
    }
    const sceneUrl = new URL(hello.scene.bundle, this.opts.baseUrl).href;
    const loader = this.opts.sceneLoader ?? ((u: string, p?: Progress) => loadScene(u, p));
    const { scene } = await loader(sceneUrl, progress);
    // Pose order follows hello.bodies; bodies the server does not stream stay where the bundle puts them.
    const index = new Map(scene.bodies.map((b, i) => [b.name, i]));
    const tracked: number[] = [];
    for (const name of hello.bodies) {
      const i = index.get(name);
      if (i === undefined) throw new Error(`server streams body "${name}", which is not in the scene ${sceneUrl}`);
      tracked.push(i);
    }
    const bodies = scene.bodies.map((b, i) => ({ ...b, track: tracked.indexOf(i) }));
    const liveScene: SceneData = { ...scene, bodies, tracked };
    const store = new RunStore(liveScene, hello.tool === true);
    for (const c of hello.channels) {
      const known = KNOWN[c.id];
      const meta: ChannelMeta = {
        id: c.id,
        label: c.label ?? known?.label ?? c.id,
        unit: c.unit ?? known?.unit ?? '',
        quantity: known?.quantity ?? c.id,
        source: c.source ?? `live stream (${hello.source})`,
        limits: c.limits ?? null,
      };
      store.addChannel(meta);
    }
    this.bodyCount = tracked.length;
    this.store = store;
    return store;
  }

  private handle(msg: LiveServerMessage, onHello: (h: LiveHello) => void): void {
    switch (msg.type) {
      case 'hello':
        this.hello = msg;
        this.emitter.emit({ type: 'hello', hello: msg });
        onHello(msg);
        return;
      case 'state': {
        const s = this.store;
        if (!s || !Array.isArray(msg.poses) || msg.poses.length !== this.bodyCount * 7) return;
        if (s.frames.count && msg.t < s.end) this.resetHistory(s); // server restarted its clock
        s.frames.push(msg.t, msg.poses);
        if (s.tool && msg.tool) s.tool.push(msg.t, msg.tool);
        if (msg.ch) {
          for (const [id, v] of Object.entries(msg.ch)) {
            const c = s.channels.get(id);
            if (c && Array.isArray(v) && v.length === c.series.width) c.series.push(msg.t, v);
          }
        }
        if (msg.t - this.lastTrim > 5) {
          s.trim(this.opts.keepSeconds);
          this.lastTrim = msg.t;
        }
        s.revision++;
        this.emitter.emit({ type: 'update' });
        return;
      }
      case 'status':
        this.status = msg;
        this.emitter.emit({ type: 'status', status: msg });
        return;
      case 'event': {
        if (!this.store) return;
        const { type: _type, ...ev } = msg;
        this.store.addEvent(ev);
        this.emitter.emit({ type: 'update' });
        return;
      }
      case 'ack': {
        const p = this.pending.get(msg.id);
        if (!p) return;
        clearTimeout(p.timer);
        this.pending.delete(msg.id);
        p.resolve(msg);
        return;
      }
      case 'error': {
        const p = msg.id ? this.pending.get(msg.id) : undefined;
        if (!p || !msg.id) return;
        clearTimeout(p.timer);
        this.pending.delete(msg.id);
        p.reject(new CommandError(msg.code, msg.message));
        return;
      }
    }
  }

  private resetHistory(s: RunStore): void {
    s.frames.count = 0;
    if (s.tool) s.tool.count = 0;
    for (const c of s.channels.values()) c.series.count = 0;
    s.events = [];
  }

  /** Sends a command; resolves on its ack, rejects with CommandError on an error reply. */
  send(command: LiveCommand): Promise<LiveAck> {
    const ws = this.ws;
    if (!ws || ws.readyState !== 1) {
      return Promise.reject(new CommandError('disconnected', 'not connected to the live server'));
    }
    const id = `c${this.nextId++}`;
    return new Promise<LiveAck>((resolve, reject) => {
      const timer = setTimeout(() => {
        this.pending.delete(id);
        reject(new CommandError('timeout', `no answer to ${command.cmd} within ${this.opts.commandTimeoutMs / 1000} s`));
      }, this.opts.commandTimeoutMs);
      this.pending.set(id, { resolve, reject, timer });
      ws.send(JSON.stringify({ type: 'command', id, ...command }));
    });
  }

  close(): void {
    this.closed = true;
    this.ws?.close();
  }
}

const KNOWN: Record<string, { label: string; unit: string; quantity: string }> = {
  q: { label: 'Joint position', unit: 'rad', quantity: 'position' },
  qd: { label: 'Joint velocity', unit: 'rad/s', quantity: 'velocity' },
  qdd: { label: 'Joint acceleration', unit: 'rad/s²', quantity: 'acceleration' },
  tau: { label: 'Joint torque', unit: 'N·m', quantity: 'torque' },
  tau_ff: { label: 'Feed-forward torque', unit: 'N·m', quantity: 'torque' },
  e: { label: 'Tracking error', unit: 'rad', quantity: 'error' },
};

export type { LiveError };
