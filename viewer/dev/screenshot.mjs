// Screenshots of the viewer for design review (headless Chromium via Playwright).
//
//   node dev/screenshot.mjs [--url http://localhost:5173/] [--out DIR] [--t 2.0]
//                           [--live [--act job|estop]] [--only desktop-1280] [--tag NAME]
//
// --live: the page is in live mode (?live=...) against dev/mock-live-server.mjs. --act job sends
// a job first; --act estop also presses Emergency stop part-way through it.
// Writes desktop (1280x720 and 1440x900) and mobile (390x844) PNGs. The page is paused at
// time --t so the shots are repeatable.

import { chromium } from '@playwright/test';
import { mkdirSync } from 'node:fs';
import { join } from 'node:path';

const args = process.argv.slice(2);
const opt = (name, def) => {
  const i = args.indexOf(`--${name}`);
  return i >= 0 ? args[i + 1] : def;
};
const url = opt('url', 'http://localhost:5173/');
const out = opt('out', 'screenshots');
const t = Number(opt('t', '2.0'));
const tag = opt('tag', 'shot');
const live = args.includes('--live');
const only = opt('only', '');
mkdirSync(out, { recursive: true });

const shots = [
  { name: 'desktop-1280', viewport: { width: 1280, height: 720 }, scale: 1 },
  { name: 'desktop-1440', viewport: { width: 1440, height: 900 }, scale: 1 },
  { name: 'mobile-390', viewport: { width: 390, height: 844 }, scale: 2, mobile: true },
].filter((s) => !only || s.name === only);

async function act(page, what) {
  if (!what) return;
  // The mock keeps its state between shots: reset an earlier emergency stop first.
  const reset = page.getByRole('button', { name: 'Reset' });
  if (await reset.isEnabled()) {
    await reset.click();
    await page.getByText('Idle', { exact: true }).waitFor({ timeout: 5000 });
  }
  await page.getByRole('button', { name: 'Send job' }).click();
  await page.waitForTimeout(what === 'estop' ? 3500 : 3000);
  if (what === 'estop') {
    await page.getByRole('button', { name: 'Emergency stop' }).click();
    await page.waitForTimeout(1500);
  }
}

const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const errors = [];
for (const s of shots) {
  const ctx = await browser.newContext({ viewport: s.viewport, deviceScaleFactor: s.scale, isMobile: !!s.mobile, hasTouch: !!s.mobile });
  const page = await ctx.newPage();
  page.on('console', (m) => m.type() === 'error' && errors.push(`${s.name}: ${m.text()}`));
  page.on('pageerror', (e) => errors.push(`${s.name}: ${e.message}`));
  await page.goto(url);
  await page.waitForFunction(() => window.__viewer?.store && document.querySelector('.stage-overlay')?.hidden, null, { timeout: 30000 });
  if (!live) {
    await page.evaluate((tt) => {
      const v = window.__viewer;
      v.playback.pause();
      v.playback.seek(tt);
    }, t);
  } else {
    await page.waitForTimeout(Number(opt('wait', '1500')));
    await act(page, opt('act', ''));
  }
  await page.waitForTimeout(600);
  const file = join(out, `${tag}-${s.name}.png`);
  await page.screenshot({ path: file, fullPage: !!s.mobile });
  console.log(file);
  await ctx.close();
}
await browser.close();
if (errors.length) {
  console.log('console errors:\n' + errors.join('\n'));
  process.exitCode = 1;
}
