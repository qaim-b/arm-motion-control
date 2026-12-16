// App entry: picks the data source from the URL, builds the page, and runs the frame loop.
//
//   /                  first scenario in data/manifest.json
//   /?s=seed0          a scenario by id
//   /?live=ws://host   live mode (FORMAT.md, "Live stream"); "?live" alone uses ws://localhost:8765

import './style.css';
import { Playback } from './core/playback';
import { analyseStops, type StopInfo } from './core/stops';
import { LiveSource, RecordedSource, type DataSource } from './data/source';
import type { RunStore } from './data/store';
import { LoadError, loadManifest } from './format/load';
import type { ManifestEntry } from './format/types';
import { Viewport, type ViewPreset } from './scene/viewport';
import { el } from './ui/dom';
import { InfoPanel } from './ui/info';
import { LivePanel } from './ui/live-panel';
import { StageControls } from './ui/stage';
import { Strips } from './ui/strips';
import { Transport } from './ui/transport';

const DEFAULT_LIVE_URL = 'ws://localhost:8765';
const LIVE_WINDOW_S = 20;

const reducedMotionQuery = window.matchMedia('(prefers-reduced-motion: reduce)');
const reducedMotion = () => reducedMotionQuery.matches;
const params = new URLSearchParams(location.search);
const baseUrl = new URL(import.meta.env.BASE_URL, location.href);
const dataRoot = new URL('data/', baseUrl);

// ---------------------------------------------------------------------------------------------
// Page
// ---------------------------------------------------------------------------------------------

const playback = new Playback();
const stageEl = el('main', { class: 'stage', id: 'stage', 'aria-label': '3D view of the robot cell' });
const railEl = el('aside', { class: 'rail', 'aria-label': 'Joints and run details' });
const viewport = new Viewport(stageEl, reducedMotion);
const stage = new StageControls({
  onView: (v) => viewport.setView(v),
  onFit: () => viewport.fit(),
  onLayers: (l) => viewport.setLayers(l),
});
const strips = new Strips({
  onSeek: (t) => playback.seek(t),
  onScrubStart: () => playback.pause(),
});
const stepFrame = (dir: 1 | -1) => {
  if (store) playback.stepFrame(store.frames.times, store.frames.count, dir);
};
const transport = new Transport({ playback, onStep: stepFrame });
const info = new InfoPanel();
stageEl.append(stage.title, stage.layersWrap, stage.views, stage.helpWrap, stage.tooltip, stage.overlay);
stage.layersWrap.hidden = true;
const transportEl = el('div', { class: 'transport-bar' }, [transport.root]);
railEl.append(strips.root, info.root);
document.getElementById('app')!.append(el('div', { class: 'app' }, [stageEl, transportEl, railEl]));

// ---------------------------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------------------------

let store: RunStore | null = null;
let source: DataSource | null = null;
let lastRevision = -1;
let lastT = NaN;
let stops: StopInfo[] = [];

function applyStore(s: RunStore, live: boolean): void {
  store = s;
  viewport.setStore(s);
  strips.setStore(s, live ? LIVE_WINDOW_S : 0);
  transport.setStore(s, live);
  stage.setLayers(viewport.availability, viewport.layers);
  playback.live = live;
  playback.setRange(s.start, s.end);
  lastRevision = -1;
  if (live) playback.goLive();
  else {
    playback.seek(s.start);
    if (!reducedMotion()) playback.play();
  }
}

function describeError(e: unknown): { message: string; hint: string } {
  if (e instanceof LoadError) {
    const notFound = / 404/.test(e.message);
    return {
      message: e.message,
      hint: notFound
        ? 'The data file is missing. Export a bundle with scripts/export_viewer.py into viewer/public/data (see FORMAT.md).'
        : 'The file was reached but could not be read. Re-export the bundle with the current exporter.',
    };
  }
  return { message: (e as Error).message ?? String(e), hint: '' };
}

async function startRecorded(): Promise<void> {
  stage.showLoading('Loading the run');
  let entries: ManifestEntry[];
  try {
    entries = (await loadManifest(new URL('manifest.json', dataRoot).href)).scenarios;
    if (entries.length === 0) throw new LoadError('data/manifest.json lists no scenarios', 'manifest.json');
  } catch (e) {
    const d = describeError(e);
    stage.showError('Could not load the scenario list', d.message, d.hint, () => void startRecorded());
    return;
  }
  const wanted = params.get('s');
  const entry = entries.find((s) => s.id === wanted) ?? entries[0];
  setupScenarioPicker(entries, entry);
  await openScenario(entry);
}

function setupScenarioPicker(entries: ManifestEntry[], current: ManifestEntry): void {
  if (entries.length < 2) {
    stage.scenarioSlot.replaceChildren();
    return;
  }
  const sel = el(
    'select',
    { class: 'scenario-select', 'aria-label': 'Scenario' },
    entries.map((s) => el('option', { value: s.id }, [s.title])),
  );
  sel.value = current.id;
  sel.addEventListener('change', () => {
    // Each scenario loads on its own page view, so only the chosen bundle is fetched.
    const url = new URL(location.href);
    url.searchParams.set('s', sel.value);
    location.assign(url);
  });
  stage.scenarioSlot.replaceChildren(sel);
}

async function openScenario(entry: ManifestEntry): Promise<void> {
  source?.close();
  const src = new RecordedSource(new URL(entry.bundle, dataRoot).href);
  source = src;
  stage.showLoading(`Loading ${entry.title}`);
  try {
    const s = await src.start((loaded, total) => stage.setProgress(loaded, total));
    if (source !== src) return;
    stage.setTitle(src.title);
    document.title = `${src.title}: arm-motion-control`;
    applyStore(s, false);
    info.setRecorded(s, src.json!);
    stage.hideOverlay();
  } catch (e) {
    if ((e as Error).name === 'AbortError') return;
    const d = describeError(e);
    stage.showError(`Could not load ${entry.title}`, d.message, d.hint, () => void openScenario(entry));
  }
}

async function startLive(url: string): Promise<void> {
  stage.showLoading(`Connecting to ${url}`);
  stage.setTitle('Live');
  document.title = 'Live: arm-motion-control';
  const live = new LiveSource(url, { baseUrl: baseUrl.href });
  source = live;
  const panel = new LivePanel(live, (name) => store?.scene.bodies.find((b) => b.name === name)?.label ?? name);
  railEl.prepend(panel.root);
  info.setLive();
  try {
    const s = await live.start((loaded, total) => stage.setProgress(loaded, total));
    applyStore(s, true);
    stage.hideOverlay();
  } catch (e) {
    stage.showError(
      'Could not start live mode',
      (e as Error).message,
      'Start the server first. For the test server: npm run mock (in viewer/), then reload this page.',
      () => location.reload(),
    );
  }
}

// ---------------------------------------------------------------------------------------------
// Frame loop
// ---------------------------------------------------------------------------------------------

let lastNow = performance.now();
function frame(now: number): void {
  const dt = Math.min(0.1, Math.max(0, (now - lastNow) / 1000));
  lastNow = now;
  const s = store;
  if (s) {
    const changed = s.revision !== lastRevision;
    if (changed) {
      lastRevision = s.revision;
      if (playback.live) playback.setRange(s.start, s.end);
      stops = analyseStops(s);
      viewport.setStops(stops);
      strips.setStops(stops);
      transport.setStops(stops);
      info.setStops(stops);
    }
    playback.tick(dt);
    if (changed || playback.t !== lastT) {
      lastT = playback.t;
      viewport.update(playback.t);
    }
    strips.update(playback.t);
    transport.update();
  }
  viewport.render(now);
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

// ---------------------------------------------------------------------------------------------
// Keyboard and pointer
// ---------------------------------------------------------------------------------------------

const VIEW_KEYS: Record<string, ViewPreset> = { '1': 'three-quarter', '2': 'front', '3': 'side', '4': 'top' };

document.addEventListener('keydown', (e) => {
  if (e.defaultPrevented || e.ctrlKey || e.metaKey || e.altKey) return;
  const t = e.target as HTMLElement;
  if (t.closest('input, select, textarea, [contenteditable="true"]')) return;
  // Space on a focused button activates that button; it must not also toggle playback.
  if (e.key === ' ' && t.closest('button, a[href], summary, [role="button"]')) return;
  if (!store) return;
  let handled = true;
  switch (e.key) {
    case ' ':
      playback.toggle();
      break;
    case 'ArrowLeft':
      if (e.shiftKey) playback.seek(playback.t - 1);
      else stepFrame(-1);
      break;
    case 'ArrowRight':
      if (e.shiftKey) playback.seek(playback.t + 1);
      else stepFrame(1);
      break;
    case 'Home':
      playback.seek(playback.start);
      break;
    case 'End':
      playback.seek(playback.end);
      break;
    case '[':
      playback.stepSpeed(-1);
      break;
    case ']':
      playback.stepSpeed(1);
      break;
    case 'f':
    case 'F':
      viewport.fit();
      break;
    case 'l':
    case 'L':
      stage.toggleLayers();
      break;
    case '?':
      stage.toggleHelp();
      break;
    default:
      if (VIEW_KEYS[e.key]) viewport.setView(VIEW_KEYS[e.key]);
      else handled = false;
  }
  if (handled) e.preventDefault();
});

let pendingPick: PointerEvent | null = null;
stageEl.addEventListener('pointermove', (e) => {
  if (e.pointerType !== 'mouse' || e.buttons !== 0) {
    stage.tooltip.hidden = true;
    return;
  }
  if (!pendingPick) {
    requestAnimationFrame(() => {
      const ev = pendingPick!;
      pendingPick = null;
      if (!store || (ev.target as HTMLElement).tagName !== 'CANVAS') {
        stage.tooltip.hidden = true;
        return;
      }
      stage.showItemTip(store, viewport.pickItem(ev.clientX, ev.clientY), ev.clientX, ev.clientY, stageEl);
    });
  }
  pendingPick = e;
});
stageEl.addEventListener('pointerleave', () => (stage.tooltip.hidden = true));

// ---------------------------------------------------------------------------------------------

const liveParam = params.get('live');
if (liveParam !== null) void startLive(liveParam || DEFAULT_LIVE_URL);
else void startRecorded();

// For the smoke test and debugging: read-only handles.
(window as unknown as { __viewer: unknown }).__viewer = {
  playback,
  get store() {
    return store;
  },
  get stops() {
    return stops;
  },
  viewport,
  get frameRendered() {
    return viewport.renderer.info.render.frame;
  },
};
