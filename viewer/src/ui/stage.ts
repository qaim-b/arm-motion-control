// Controls that sit on the 3D stage: title, view presets, layers, shortcuts, the item tooltip,
// and the loading and error states.

import type { RunStore } from '../data/store';
import type { GeometryMode, LayerAvailability, Layers, ViewPreset } from '../scene/viewport';
import { el, icon, ICONS } from './dom';

export interface StageOptions {
  onView: (v: ViewPreset) => void;
  onFit: () => void;
  onLayers: (l: Partial<Layers>) => void;
}

const VIEWS: [ViewPreset, string, string][] = [
  ['three-quarter', 'Overview', '1'],
  ['front', 'Front', '2'],
  ['side', 'Side', '3'],
  ['top', 'Top', '4'],
];

export class StageControls {
  readonly title: HTMLElement;
  readonly titleMain: HTMLElement;
  readonly titleSub: HTMLElement;
  readonly scenarioSlot: HTMLElement;
  readonly views: HTMLElement;
  readonly layersWrap: HTMLElement;
  readonly helpWrap: HTMLElement;
  readonly tooltip: HTMLElement;
  readonly overlay: HTMLElement;
  private layersBtn: HTMLButtonElement;
  private layersPanel: HTMLElement;
  private helpBtn: HTMLButtonElement;
  private helpPanel: HTMLElement;

  constructor(private opts: StageOptions) {
    this.titleMain = el('h1', { class: 'wordmark' }, ['arm-motion-control']);
    this.titleSub = el('p', { class: 'run-title' });
    this.scenarioSlot = el('div', { class: 'scenario-slot' });
    this.title = el('header', { class: 'stage-title' }, [this.titleMain, el('div', { class: 'title-row' }, [this.titleSub, this.scenarioSlot])]);

    const viewButtons = VIEWS.map(([v, label, key]) => {
      const b = el('button', { type: 'button', class: 'seg', title: `${label} view (${key})` }, [label]);
      b.addEventListener('click', () => opts.onView(v));
      return b;
    });
    const fit = el('button', { type: 'button', class: 'seg seg-icon', 'aria-label': 'Fit scene', title: 'Fit scene (F)' }, [icon([...ICONS.fit])]);
    fit.addEventListener('click', () => opts.onFit());
    this.views = el('div', { class: 'stage-views', role: 'group', 'aria-label': 'Camera' }, [...viewButtons, fit]);

    this.layersPanel = el('div', { class: 'popover', id: 'layers-panel', hidden: true });
    this.layersBtn = el('button', { type: 'button', class: 'stage-btn', 'aria-expanded': 'false', 'aria-controls': 'layers-panel', title: 'Layers (L)' }, [icon([...ICONS.layers]), el('span', {}, ['Layers'])]);
    this.layersBtn.addEventListener('click', () => this.togglePopover(this.layersBtn, this.layersPanel));
    this.layersWrap = el('div', { class: 'stage-layers' }, [this.layersBtn, this.layersPanel]);

    this.helpPanel = el('div', { class: 'popover popover-up', id: 'help-panel', hidden: true }, [
      el('h2', {}, ['Keyboard']),
      el(
        'dl',
        { class: 'keys' },
        [
          ['Space', 'Play or pause'],
          ['← →', 'Previous or next frame'],
          ['Shift + ← →', 'Back or forward 1 s'],
          ['Home End', 'Start or end'],
          ['[ ]', 'Slower or faster'],
          ['1 2 3 4', 'Overview, front, side, top'],
          ['F', 'Fit scene'],
          ['L', 'Layers'],
        ].map(([k, v]) => el('div', {}, [el('dt', {}, [el('kbd', {}, [k])]), el('dd', {}, [v])])),
      ),
      el('p', { class: 'help-note' }, ['Drag to orbit, right-drag or two fingers to pan, scroll or pinch to zoom.']),
    ]);
    this.helpBtn = el('button', { type: 'button', class: 'stage-btn stage-btn-icon', 'aria-expanded': 'false', 'aria-controls': 'help-panel', 'aria-label': 'Keyboard shortcuts', title: 'Keyboard shortcuts (?)' }, [icon([...ICONS.keyboard])]);
    this.helpBtn.addEventListener('click', () => this.togglePopover(this.helpBtn, this.helpPanel));
    this.helpWrap = el('div', { class: 'stage-help' }, [this.helpBtn, this.helpPanel]);

    this.tooltip = el('div', { class: 'item-tip', role: 'tooltip', hidden: true });
    this.overlay = el('div', { class: 'stage-overlay', hidden: true });

    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape') this.closePopovers(true);
    });
    document.addEventListener('pointerdown', (e) => {
      const t = e.target as Node;
      if (!this.layersWrap.contains(t) && !this.helpWrap.contains(t)) this.closePopovers(false);
    });
  }

  togglePopover(btn: HTMLButtonElement, panel: HTMLElement): void {
    const open = panel.hidden;
    this.closePopovers(false);
    panel.hidden = !open;
    btn.setAttribute('aria-expanded', String(open));
    if (open) (panel.querySelector('input, button') as HTMLElement | null)?.focus();
  }

  toggleLayers(): void {
    if (!this.layersWrap.hidden) this.togglePopover(this.layersBtn, this.layersPanel);
  }

  toggleHelp(): void {
    this.togglePopover(this.helpBtn, this.helpPanel);
  }

  private closePopovers(returnFocus: boolean): void {
    for (const [b, p] of [
      [this.layersBtn, this.layersPanel],
      [this.helpBtn, this.helpPanel],
    ] as const) {
      if (!p.hidden) {
        p.hidden = true;
        b.setAttribute('aria-expanded', 'false');
        if (returnFocus) b.focus();
      }
    }
  }

  setLayers(avail: LayerAvailability, layers: Layers): void {
    const rows: HTMLElement[] = [];
    const check = (key: 'trail' | 'path' | 'tree' | 'markers', label: string, hint: string) => {
      if (!avail[key]) return;
      const id = `layer-${key}`;
      const input = el('input', { type: 'checkbox', id, checked: layers[key] });
      input.addEventListener('change', () => this.opts.onLayers({ [key]: input.checked }));
      rows.push(el('div', { class: 'check' }, [input, el('label', { for: id }, [label, el('span', { class: 'hint' }, [hint])])]));
    };
    check('trail', 'Tool trail', 'Where the tool point has been');
    check('path', 'Planned path', 'The planner’s path, traced by the tool point');
    check('tree', 'Planner tree', 'Every edge the planner explored');
    check('markers', 'Targets and grasps', 'Pick and place poses, grasp and release points');
    if (avail.collision) {
      const radios = (['visual', 'collision'] as GeometryMode[]).map((m) => {
        const id = `geom-${m}`;
        const input = el('input', { type: 'radio', name: 'geometry', id, value: m, checked: layers.geometry === m });
        input.addEventListener('change', () => input.checked && this.opts.onLayers({ geometry: m }));
        return el('div', { class: 'radio' }, [input, el('label', { for: id }, [m === 'visual' ? 'Visual meshes' : 'Collision shapes'])]);
      });
      rows.push(el('fieldset', { class: 'geom-mode' }, [el('legend', {}, ['Geometry']), ...radios]));
    }
    this.layersPanel.replaceChildren(el('h2', {}, ['Layers']), ...rows);
    this.layersWrap.hidden = rows.length === 0;
  }

  setTitle(sub: string): void {
    this.titleSub.textContent = sub;
  }

  showItemTip(store: RunStore, body: number, x: number, y: number, host: HTMLElement): void {
    if (body < 0) {
      this.tooltip.hidden = true;
      return;
    }
    const b = store.scene.bodies[body];
    const facts: string[] = [];
    if (b.item?.mass_kg !== undefined) facts.push(`${b.item.mass_kg.toFixed(2)} kg`);
    if (b.item?.size_m) facts.push(b.item.size_m.map((v) => (v * 100).toFixed(0)).join(' × ') + ' cm');
    this.tooltip.replaceChildren(el('strong', {}, [b.label || b.name]));
    if (facts.length) this.tooltip.append(el('span', {}, [facts.join(', ')]));
    this.tooltip.hidden = false;
    const r = host.getBoundingClientRect();
    const tw = this.tooltip.offsetWidth;
    const left = Math.min(x - r.left + 14, r.width - tw - 8);
    this.tooltip.style.transform = `translate(${Math.max(8, left)}px, ${Math.max(8, y - r.top - 44)}px)`;
  }

  showLoading(what: string): void {
    this.overlay.hidden = false;
    this.overlay.dataset.kind = 'loading';
    this.overlay.replaceChildren(
      el('div', { class: 'overlay-card', role: 'status', 'aria-live': 'polite' }, [
        el('p', { class: 'overlay-title' }, [what]),
        el('div', { class: 'progress', 'aria-hidden': 'true' }, [el('span', { class: 'progress-fill' })]),
        el('p', { class: 'overlay-detail' }, ['Starting']),
      ]),
    );
  }

  setProgress(loaded: number, total: number): void {
    const fill = this.overlay.querySelector<HTMLElement>('.progress-fill');
    const detail = this.overlay.querySelector('.overlay-detail');
    if (!fill || !detail) return;
    const f = total > 0 ? Math.min(1, loaded / total) : 0;
    fill.style.width = `${(f * 100).toFixed(1)}%`;
    detail.textContent = total > 0 ? `${(loaded / 1e6).toFixed(2)} of ${(total / 1e6).toFixed(2)} MB` : 'Starting';
  }

  showError(title: string, message: string, hint: string, retry?: () => void): void {
    this.overlay.hidden = false;
    this.overlay.dataset.kind = 'error';
    const button = retry ? el('button', { type: 'button', class: 'btn btn-primary' }, ['Try again']) : null;
    button?.addEventListener('click', retry!);
    this.overlay.replaceChildren(
      el('div', { class: 'overlay-card', role: 'alert' }, [
        el('p', { class: 'overlay-title' }, [title]),
        el('p', { class: 'overlay-message' }, [message]),
        hint ? el('p', { class: 'overlay-detail' }, [hint]) : null,
        button,
      ]),
    );
    button?.focus();
  }

  hideOverlay(): void {
    this.overlay.hidden = true;
    this.overlay.replaceChildren();
  }
}
