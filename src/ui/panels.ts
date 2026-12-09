import { keyLine } from './coach';

export type Tone = 'normal' | 'good' | 'warn' | 'alarm' | 'muted';

export interface PanelRow {
  key: string;
  label: string;
  /** Larger figure, for the one number that matters most in the panel. */
  big?: boolean;
  /** Centre-zero bars, one per label, instead of text. */
  bars?: readonly string[];
}

function el<K extends keyof HTMLElementTagNameMap>(tag: K, className = '', text = ''): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

/** A titled HUD panel of label/value rows, with a status badge in its title bar. */
export class Panel {
  readonly element: HTMLElement;
  private readonly values = new Map<string, HTMLElement>();
  private readonly labels = new Map<string, HTMLElement>();
  private readonly barRows = new Map<string, { fills: HTMLElement[]; text: HTMLElement }>();
  private readonly badge: HTMLElement;

  /** `unit` is shown small beside the title, for a panel whose numbers all share one. */
  constructor(parent: HTMLElement, title: string, rows: readonly PanelRow[], unit = '') {
    this.element = el('section', 'panel');
    const head = el('div', 'panel-head');
    const name = el('span', 'panel-title', title);
    if (unit) name.append(el('span', 'panel-unit', unit));
    this.badge = el('span', 'badge');
    head.append(name, this.badge);
    this.element.append(head);
    for (const row of rows) {
      const line = el('div', row.big ? 'row big' : 'row');
      const value = el('span', 'value');
      const label = el('span', 'label', row.label);
      line.append(label, value);
      this.values.set(row.key, value);
      this.labels.set(row.key, label);
      if (row.bars) {
        value.classList.add('bars');
        const fills = row.bars.map((axis) => {
          const bar = el('span', 'bar');
          const fill = el('i');
          bar.append(fill);
          value.append(el('span', 'bar-axis', axis), bar);
          return fill;
        });
        const text = el('span', 'bar-text');
        value.append(text);
        this.barRows.set(row.key, { fills, text });
      }
      this.element.append(line);
    }
    parent.append(this.element);
  }

  setLabel(key: string, text: string): void {
    const node = this.labels.get(key);
    if (node && node.textContent !== text) node.textContent = text;
  }

  set(key: string, text: string, tone: Tone = 'normal'): void {
    const node = this.values.get(key);
    if (!node) return;
    if (node.textContent !== text) node.textContent = text;
    if (node.dataset.tone !== tone) node.dataset.tone = tone;
  }

  /** Centre-zero bars: each value is −1..1 of full scale; past 0.7 they warn, past 0.95 they alarm. */
  setBars(key: string, values: readonly number[], text: string): void {
    const row = this.barRows.get(key);
    if (!row) return;
    values.forEach((v, i) => {
      const a = Math.min(1, Math.abs(v));
      const fill = row.fills[i];
      fill.style.left = `${v >= 0 ? 50 : 50 - a * 50}%`;
      fill.style.width = `${a * 50}%`;
      fill.dataset.tone = a >= 0.95 ? 'alarm' : a >= 0.7 ? 'warn' : 'normal';
    });
    if (row.text.textContent !== text) row.text.textContent = text;
  }

  setBadge(text: string, tone: Tone = 'normal'): void {
    if (this.badge.textContent !== text) this.badge.textContent = text;
    if (this.badge.dataset.tone !== tone) this.badge.dataset.tone = tone;
  }
}

/** One message at a time, above the buttons; it clears itself. */
export class Toast {
  private timer = 0;
  constructor(private readonly node: HTMLElement) {}

  say(text: string, tone: Tone = 'normal', ms = 4000): void {
    this.node.textContent = text;
    this.node.dataset.tone = tone;
    this.node.hidden = false;
    clearTimeout(this.timer);
    if (ms > 0) this.timer = window.setTimeout(() => (this.node.hidden = true), ms);
  }
}

/**
 * A big message for a moment, for news that mustn't be missed: a grab the jaws couldn't make, and
 * why. `place` keeps it beside a point on the screen. Every `show` pops it in again, so pressing
 * again shakes it again.
 */
export class Callout {
  private timer = 0;
  private readonly card: HTMLElement;
  private width = 0;
  private height = 0;

  constructor(private readonly node: HTMLElement) {
    this.card = el('div', 'callout-card');
    node.replaceChildren(this.card);
  }

  get visible(): boolean {
    return !this.node.hidden;
  }

  show(title: string, detail = '', tone: Tone = 'warn', ms = 2600): void {
    this.card.replaceChildren(el('div', 'callout-title', title));
    if (detail) this.card.append(el('div', 'callout-detail', detail));
    this.node.dataset.tone = tone;
    this.card.style.setProperty('--life', `${ms}ms`);
    this.node.hidden = false;
    this.card.classList.remove('pop');
    this.width = this.node.offsetWidth; // (measuring also restarts the animation)
    this.height = this.node.offsetHeight;
    this.card.classList.add('pop');
    clearTimeout(this.timer);
    this.timer = window.setTimeout(() => this.hide(), ms);
  }

  hide(): void {
    clearTimeout(this.timer);
    this.node.hidden = true;
    this.card.classList.remove('pop');
  }

  /**
   * Centres it over a point on the screen (CSS pixels), `clear` pixels above it, or as far below
   * when there's no room above; never higher than `ceiling`. With no point, it sits high in the
   * middle.
   */
  place(point: { x: number; y: number; clear: number } | null, ceiling: number): void {
    const margin = 12;
    let left = (window.innerWidth - this.width) / 2;
    let top = window.innerHeight * 0.28;
    if (point) {
      left = point.x - this.width / 2;
      top = point.y - point.clear - this.height;
      if (top < ceiling) top = point.y + point.clear;
    }
    left = Math.min(Math.max(left, margin), window.innerWidth - this.width - margin);
    top = Math.min(Math.max(top, ceiling), window.innerHeight - this.height - margin);
    this.node.style.transform = `translate(${left.toFixed(1)}px, ${top.toFixed(1)}px)`;
  }
}

/** The controls reference, shown over the scene. */
export class Help {
  constructor(
    private readonly node: HTMLElement,
    sections: readonly { title: string; keys: readonly [string, string][] }[],
  ) {
    const card = el('div', 'help-card');
    card.append(el('div', 'help-title', 'Controls'));
    const grid = el('div', 'help-grid');
    for (const section of sections) {
      const block = el('section', 'help-block');
      block.append(el('div', 'help-section', section.title));
      const list = el('dl', 'help-keys');
      for (const [key, what] of section.keys) {
        const dt = el('dt');
        dt.append(keyLine(key, 'help-caps'));
        list.append(dt, el('dd', '', what));
      }
      block.append(list);
      grid.append(block);
    }
    card.append(grid, el('div', 'help-foot', '? or Esc to close'));
    node.replaceChildren(card);
    node.addEventListener('click', (e) => {
      if (e.target === node) this.toggle(false);
    });
  }

  get open(): boolean {
    return !this.node.hidden;
  }

  toggle(open = !this.open): void {
    this.node.hidden = !open;
  }
}

/** Fixed-width number, e.g. fixed(17.4, 3) → "17.400". */
export const fixed = (x: number, digits: number): string => (Object.is(x, -0) ? 0 : x).toFixed(digits);

/** Compact scientific notation for tiny drifts, e.g. 3.1e-13. Exact zero prints as "0". */
export const sci = (x: number): string => (x === 0 ? '0' : x.toExponential(1).replace('e+', 'e'));
