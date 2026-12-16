// Types for the mock live server (used by tests/unit/live.test.ts).
export interface MockServerOptions {
  port?: number;
  host?: string;
  bundleDir?: string;
  sceneUrl?: string;
  streamHz?: number;
  statusHz?: number;
  planningS?: number;
  stopS?: number;
  brakeS?: number;
  recoverS?: number;
}
export interface MockServer {
  port: number;
  url: string;
  sim: { state: string; s: number; r: number };
  close(): Promise<void>;
}
export function startMockServer(options?: MockServerOptions): Promise<MockServer>;
