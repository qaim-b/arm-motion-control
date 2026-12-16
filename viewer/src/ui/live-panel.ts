// Live control: what the server is doing (connection, state, control loop, job) and the three
// commands that go upstream on the same socket: send a job, emergency stop, reset.

import type { LiveSource } from '../data/source';
import { CommandError } from '../data/source';
import type { LiveStatus } from '../format/types';
import { el } from './dom';

const STATE_NAMES: Record<string, string> = {
  idle: 'Idle',
  planning: 'Planning',
  moving: 'Moving',
  stopping: 'Stopping',
  fault: 'Fault',
  estop: 'Emergency stop',
  recovering: 'Recovering',
};

const STATE_TONE: Record<string, string> = {
  idle: 'calm',
  planning: 'active',
  moving: 'active',
  stopping: 'warn',
  fault: 'alarm',
  estop: 'alarm',
  recovering: 'warn',
};

export class LivePanel {
  readonly root: HTMLElement;
  private conn: HTMLElement;
  private connText: HTMLElement;
  private source: HTMLElement;
  private state: HTMLElement;
  private loop: HTMLElement;
  private jitter: HTMLElement;
  private job: HTMLElement;
  private jobBar: HTMLElement;
  private jobFill: HTMLElement;
  private itemSel: HTMLSelectElement;
  private sendBtn: HTMLButtonElement;
  private resetBtn: HTMLButtonElement;
  private estopBtn: HTMLButtonElement;
  private message: HTMLElement;
  private last: LiveStatus | null = null;

  constructor(
    private live: LiveSource,
    private itemLabel: (name: string) => string,
  ) {
    this.connText = el('span', {}, ['Connecting']);
    this.conn = el('span', { class: 'conn', 'data-state': 'connecting', role: 'status' }, [el('span', { class: 'conn-dot', 'aria-hidden': 'true' }), this.connText]);
    this.source = el('span', { class: 'source-tag' });
    this.state = el('span', { class: 'state', 'data-tone': 'calm' }, ['–']);
    this.loop = el('span', { class: 'num', 'data-tone': 'calm' }, ['–']);
    this.jitter = el('span', { class: 'num' }, ['–']);
    this.job = el('span', {}, ['None']);
    this.jobFill = el('span', { class: 'job-fill' });
    this.jobBar = el('span', { class: 'job-bar', role: 'progressbar', 'aria-label': 'Job progress', 'aria-valuemin': '0', 'aria-valuemax': '100', 'aria-valuenow': '0', hidden: true }, [this.jobFill]);
    this.itemSel = el('select', { id: 'item-select', class: 'item-select' });
    this.sendBtn = el('button', { type: 'button', class: 'btn btn-primary' }, ['Send job']);
    this.resetBtn = el('button', { type: 'button', class: 'btn' }, ['Reset']);
    this.estopBtn = el('button', { type: 'button', class: 'estop', 'aria-label': 'Emergency stop' }, [
      el('span', { class: 'estop-cap', 'aria-hidden': 'true' }),
      el('span', { class: 'estop-label' }, ['Emergency stop']),
    ]);
    this.message = el('p', { class: 'cmd-message', role: 'status', 'aria-live': 'polite' });

    this.sendBtn.addEventListener('click', () => this.run('Send job', { cmd: 'send_job', args: { item: this.itemSel.value } }));
    this.resetBtn.addEventListener('click', () => this.run('Reset', { cmd: 'reset' }));
    this.estopBtn.addEventListener('click', () => this.run('Emergency stop', { cmd: 'estop' }));

    this.root = el('section', { class: 'rail-section live-panel', 'aria-labelledby': 'live-title' }, [
      el('div', { class: 'section-head' }, [
        el('div', { class: 'head-main' }, [el('h2', { id: 'live-title' }, ['Controller']), this.conn]),
        this.source,
      ]),
      el('dl', { class: 'kv-list' }, [
        el('div', { class: 'kv' }, [el('dt', {}, ['State']), el('dd', {}, [this.state])]),
        el('div', { class: 'kv', title: 'Measured by the server over the last second: loop rate, against the nominal rate' }, [
          el('dt', {}, ['Control loop']),
          el('dd', {}, [this.loop]),
        ]),
        el('div', { class: 'kv', title: 'Measured by the server over the last second: how far each loop period was from nominal, median and maximum' }, [
          el('dt', {}, ['Loop jitter']),
          el('dd', {}, [this.jitter]),
        ]),
        el('div', { class: 'kv' }, [el('dt', {}, ['Job']), el('dd', { class: 'job' }, [this.job, this.jobBar])]),
      ]),
      el('div', { class: 'live-actions' }, [
        el('div', { class: 'job-row' }, [
          el('label', { for: 'item-select', class: 'field-label' }, ['Item']),
          this.itemSel,
          this.sendBtn,
        ]),
        el('div', { class: 'safety-row' }, [this.estopBtn, this.resetBtn]),
      ]),
      this.message,
    ]);

    live.subscribe((e) => {
      if (e.type === 'connection') this.setConnection(e.state, e.detail);
      if (e.type === 'status') this.setStatus(e.status);
      if (e.type === 'hello') this.setHello();
    });
    this.setConnection(live.connection, live.url);
    if (live.hello) this.setHello();
  }

  private setHello(): void {
    const h = this.live.hello!;
    const items = h.items ?? [];
    this.itemSel.replaceChildren(...items.map((name) => el('option', { value: name }, [this.itemLabel(name)])));
    // Pick the last item: with a stack, the top one is picked first.
    if (items.length) this.itemSel.value = items[items.length - 1];
    this.source.textContent = h.source === 'mock' ? 'Mock server' : h.server ?? h.source;
    this.source.title = h.source === 'mock' ? 'Test server in viewer/dev: replays a recorded run; its numbers are not from the real controller' : '';
    this.source.dataset.mock = String(h.source === 'mock');
    const cmds = new Set(h.commands ?? ['send_job', 'estop', 'reset']);
    this.sendBtn.hidden = !cmds.has('send_job');
    this.itemSel.parentElement!.hidden = !cmds.has('send_job');
    this.estopBtn.hidden = !cmds.has('estop');
    this.resetBtn.hidden = !cmds.has('reset');
  }

  private setConnection(state: string, detail: string): void {
    this.conn.dataset.state = state;
    const text = state === 'open' ? 'Connected' : state === 'connecting' ? 'Connecting' : state === 'error' ? 'Failed' : 'Disconnected';
    this.connText.textContent = text;
    this.conn.title = detail;
    this.syncButtons();
  }

  private setStatus(s: LiveStatus): void {
    this.last = s;
    const name = STATE_NAMES[s.state] ?? s.state;
    if (this.state.textContent !== name) this.state.textContent = name;
    this.state.dataset.tone = STATE_TONE[s.state] ?? 'calm';
    if (s.loop) {
      const target = s.loop.period_us ? 1e6 / s.loop.period_us : null;
      const rate = `${fmtHz(s.loop.rate_hz)}${target ? ` of ${fmtHz(target)}` : ''}`;
      if (this.loop.textContent !== rate) this.loop.textContent = rate;
      this.loop.dataset.tone = target && s.loop.rate_hz < 0.9 * target ? 'warn' : 'calm';
      const jit = `${fmtUs(s.loop.jitter_p50_us)} median, ${fmtUs(s.loop.jitter_max_us)} max`;
      if (this.jitter.textContent !== jit) this.jitter.textContent = jit;
    }
    if (s.job) {
      const pct = Math.round(Math.min(1, Math.max(0, s.job.progress)) * 100);
      const text = `${this.itemLabel(s.job.item)}, ${s.job.phase.toLowerCase()}`;
      if (this.job.textContent !== text) this.job.textContent = text;
      this.jobBar.hidden = false;
      this.jobFill.style.width = `${pct}%`;
      this.jobBar.setAttribute('aria-valuenow', String(pct));
    } else {
      if (this.job.textContent !== 'None') this.job.textContent = 'None';
      this.jobBar.hidden = true;
    }
    this.syncButtons();
  }

  private syncButtons(): void {
    const open = this.live.connection === 'open';
    const st = this.last?.state ?? 'idle';
    this.sendBtn.disabled = !open || st !== 'idle';
    this.resetBtn.disabled = !open || !(st === 'estop' || st === 'fault');
    this.estopBtn.disabled = !open;
    this.estopBtn.classList.toggle('is-latched', st === 'estop');
  }

  private async run(name: string, cmd: Parameters<LiveSource['send']>[0]): Promise<void> {
    this.message.dataset.tone = 'calm';
    this.message.textContent = `${name}: sent`;
    try {
      const ack = await this.live.send(cmd);
      this.message.textContent = ack.job ? `${name}: accepted as job ${ack.job}` : `${name}: accepted`;
    } catch (e) {
      const err = e as CommandError;
      this.message.dataset.tone = 'alarm';
      this.message.textContent = `${name} refused: ${err.message}${err.code ? ` (${err.code})` : ''}`;
    }
  }
}

function fmtUs(us: number): string {
  if (us >= 100_000) return `${(us / 1000).toFixed(0)} ms`;
  return us >= 1000 ? `${(us / 1000).toFixed(1)} ms` : `${us.toFixed(0)} µs`;
}

function fmtHz(hz: number): string {
  return `${hz.toFixed(0)} Hz`; // same unit for the measured and the nominal rate
}
