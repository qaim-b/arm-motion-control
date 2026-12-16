import { expect, test, type Page } from '@playwright/test';

const MOCK_URL = 'ws://127.0.0.1:8799';

interface ViewerHandle {
  playback: { t: number; playing: boolean; start: number; end: number; pause(): void; seek(t: number): void };
  store: { frames: { count: number }; events: { kind: string }[] } | null;
  viewport: { layers: { trail: boolean; geometry: string } };
  frameRendered: number;
}

function watchErrors(page: Page): string[] {
  const errors: string[] = [];
  page.on('console', (m) => m.type() === 'error' && errors.push(m.text()));
  page.on('pageerror', (e) => errors.push(e.message));
  return errors;
}

async function ready(page: Page): Promise<void> {
  await page.waitForFunction(() => {
    const v = (window as unknown as { __viewer?: ViewerHandle }).__viewer;
    return v?.store != null && v.frameRendered > 0; // first frame drawn (shaders compiled)
  });
  await expect(page.locator('.stage-overlay')).toBeHidden();
}

const viewer = (page: Page) => page.evaluate(() => {
  const v = (window as unknown as { __viewer: ViewerHandle }).__viewer;
  return { t: v.playback.t, playing: v.playback.playing, start: v.playback.start, end: v.playback.end, trail: v.viewport.layers.trail, geometry: v.viewport.layers.geometry, frames: v.frameRendered };
});

test('recorded run: loads, plays, scrubs, toggles a layer, no console errors', async ({ page }) => {
  const errors = watchErrors(page);
  await page.emulateMedia({ reducedMotion: 'reduce' }); // starts paused: deterministic
  await page.goto('./');
  await ready(page);
  await expect(page.locator('.run-title')).toHaveText(
    'Groceries onto the shelves, seed 0 (TOPP-RA, computed torque)',
  );
  await expect(page.locator('table.strips tbody tr')).toHaveCount(6);
  const start = await viewer(page);
  expect(start.playing).toBe(false);
  expect(start.end).toBeGreaterThan(8);

  // Play with the keyboard, then pause.
  await page.locator('body').press('Space');
  await page.waitForFunction(
    (t0) => (window as unknown as { __viewer: ViewerHandle }).__viewer.playback.t > t0 + 0.2,
    start.t,
  );
  await page.locator('body').press('Space');
  const played = await viewer(page);
  expect(played.playing).toBe(false);
  expect(played.t).toBeGreaterThan(start.t + 0.2);

  // Space on the focused play button presses it once (no double toggle with the shortcut).
  await page.getByRole('button', { name: 'Play' }).press('Space');
  expect((await viewer(page)).playing).toBe(true);
  await page.getByRole('button', { name: 'Pause' }).press('Space');
  expect((await viewer(page)).playing).toBe(false);

  // Scrub: drag the timeline to about three quarters.
  const box = (await page.locator('.timeline .tl-track').boundingBox())!;
  await page.mouse.move(box.x + box.width * 0.2, box.y + box.height / 2);
  await page.mouse.down();
  await page.mouse.move(box.x + box.width * 0.75, box.y + box.height / 2, { steps: 5 });
  await page.mouse.up();
  const scrubbed = await viewer(page);
  expect(scrubbed.t).toBeGreaterThan(scrubbed.start + 0.7 * (scrubbed.end - scrubbed.start));
  expect(scrubbed.t).toBeLessThan(scrubbed.start + 0.8 * (scrubbed.end - scrubbed.start));
  await expect(page.locator('.time-now')).toHaveText(scrubbed.t.toFixed(3));

  // Frame step and Home with the keyboard on the timeline.
  await page.locator('.timeline').press('ArrowRight');
  expect((await viewer(page)).t).toBeGreaterThan(scrubbed.t);
  await page.locator('.timeline').press('Home');
  expect((await viewer(page)).t).toBe(scrubbed.start);

  // Layers: hide the tool trail, show collision shapes.
  await page.getByRole('button', { name: 'Layers' }).click();
  await page.getByLabel('Tool trail').uncheck();
  await page.getByLabel('Collision shapes').check();
  const layered = await viewer(page);
  expect(layered.trail).toBe(false);
  expect(layered.geometry).toBe('collision');
  await page.keyboard.press('Escape');
  await expect(page.locator('#layers-panel')).toBeHidden();

  // The scene keeps rendering.
  const before = (await viewer(page)).frames;
  await page.getByRole('button', { name: 'Front' }).click();
  await page.waitForTimeout(300);
  expect((await viewer(page)).frames).toBeGreaterThan(before);

  expect(errors).toEqual([]);
});

test('a missing data file gives an error that names it', async ({ page }) => {
  await page.route('**/frames.bin.gz', (r) => r.fulfill({ status: 404, body: 'not found' }));
  await page.goto('./');
  const card = page.locator('.stage-overlay[data-kind="error"]');
  await expect(card).toBeVisible();
  await expect(card).toContainText('frames.bin.gz returned HTTP 404');
  await expect(card.getByRole('button', { name: 'Try again' })).toBeVisible();
});

test('live mode with the mock server: job, emergency stop, reset', async ({ page }) => {
  const errors = watchErrors(page);
  await page.goto(`./?live=${encodeURIComponent(MOCK_URL)}`);
  await ready(page);
  await expect(page.locator('.source-tag')).toHaveText('Mock server');
  await expect(page.locator('.conn')).toContainText('Connected');
  await expect(page.locator('.state')).toHaveText('Idle');

  await page.getByLabel('Item').selectOption('rice_bag_03');
  await page.getByRole('button', { name: 'Send job' }).click();
  await expect(page.locator('.state')).toHaveText('Moving', { timeout: 5000 });
  await page.waitForTimeout(1000);
  await page.getByRole('button', { name: 'Emergency stop' }).click();
  await expect(page.locator('.state')).toHaveText('Emergency stop');
  await expect(page.locator('.tl-stop')).toHaveCount(1);
  // The stop is measured once the arm is still.
  await expect(page.locator('#stops-title')).toBeVisible();
  await expect(page.locator('.info .kv dd').first()).toContainText(' ms', { timeout: 5000 });

  await page.getByRole('button', { name: 'Reset' }).click();
  await expect(page.locator('.state')).toHaveText('Idle', { timeout: 5000 });
  expect(errors).toEqual([]);
});
