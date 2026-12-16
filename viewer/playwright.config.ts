import { defineConfig } from '@playwright/test';

// Smoke tests against the production build, served under the GitHub Pages base path, plus the
// mock live server for live mode.
const BASE = process.env.VIEWER_BASE ?? '/arm-motion-control/'; // must match vite.config.ts
export const MOCK_PORT = 8799;

export default defineConfig({
  testDir: 'tests/e2e',
  timeout: 60_000,
  retries: 0,
  reporter: [['list']],
  use: {
    baseURL: `http://localhost:4173${BASE}`,
    viewport: { width: 1280, height: 720 },
    launchOptions: { args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] },
  },
  projects: [{ name: 'chromium', use: { browserName: 'chromium' } }],
  webServer: [
    {
      command: 'npm run build && npx vite preview --port 4173 --strictPort',
      url: `http://localhost:4173${BASE}`,
      reuseExistingServer: false,
      timeout: 180_000,
    },
    {
      command: `node dev/mock-live-server.mjs --port ${MOCK_PORT}`,
      port: MOCK_PORT,
      reuseExistingServer: false,
    },
  ],
});
