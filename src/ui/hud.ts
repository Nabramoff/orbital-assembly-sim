export interface HudRow {
  key: string;
  label: string;
  /** Show centre-zero bars, one per label, instead of text. */
  bars?: readonly string[];
}

/** Minimal text HUD: a title bar, label/value rows, and a key hint line. */
export class Hud {
  private readonly values = new Map<string, HTMLElement>();
  private readonly barFills = new Map<string, { fills: HTMLElement[]; text: HTMLElement }>();
  private readonly subtitle: HTMLElement;
  private readonly message: HTMLElement;
  private messageTimer = 0;

  constructor(root: HTMLElement, title: string, rows: HudRow[], keys: string) {
    const head = el('div', 'hud-head');
    this.subtitle = el('span', 'hud-sub');
    head.append(el('span', 'hud-title', title), this.subtitle);

    const grid = el('dl', 'hud-grid');
    for (const row of rows) {
      const value = el('dd');
      grid.append(el('dt', '', row.label), value);
      this.values.set(row.key, value);
      if (row.bars) {
        value.className = 'hud-bars';
        const fills = row.bars.map((axis) => {
          const bar = el('span', 'bar');
          const fill = el('i');
          bar.append(fill);
          value.append(el('span', 'bar-axis', axis), bar);
          return fill;
        });
        const text = el('span', 'bar-text');
        value.append(text);
        this.barFills.set(row.key, { fills, text });
      }
    }
    this.message = el('div', 'hud-message');
    root.replaceChildren(head, grid, this.message, el('div', 'hud-keys', keys));
  }

  /** Shows a one-line message under the readouts; it clears itself after `ms` (0 keeps it). */
  say(text: string, tone: 'info' | 'good' | 'warn' = 'info', ms = 3500): void {
    this.message.textContent = text;
    this.message.dataset.tone = tone;
    clearTimeout(this.messageTimer);
    if (ms > 0) this.messageTimer = window.setTimeout(() => (this.message.textContent = ''), ms);
  }

  set(key: string, text: string): void {
    const node = this.values.get(key);
    if (node && node.textContent !== text) node.textContent = text;
  }

  /** Sets centre-zero bars: each value is −1..1 of full scale; past 0.7 they warn, past 0.95 they alarm. */
  setBars(key: string, values: readonly number[], text: string): void {
    const bars = this.barFills.get(key);
    if (!bars) return;
    values.forEach((v, i) => {
      const fill = bars.fills[i];
      const a = Math.min(1, Math.abs(v));
      fill.style.left = `${v >= 0 ? 50 : 50 - a * 50}%`;
      fill.style.width = `${a * 50}%`;
      fill.className = a >= 0.95 ? 'full' : a >= 0.7 ? 'warn' : '';
    });
    if (bars.text.textContent !== text) bars.text.textContent = text;
  }

  setSubtitle(text: string): void {
    if (this.subtitle.textContent !== text) this.subtitle.textContent = text;
  }
}

function el<K extends keyof HTMLElementTagNameMap>(tag: K, className = '', text = ''): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

/** Fixed-width number, e.g. fixed(17.4, 3) → "17.400". */
export const fixed = (x: number, digits: number): string => (Object.is(x, -0) ? 0 : x).toFixed(digits);

/** Compact scientific notation for tiny drifts, e.g. 3.1e-13. Exact zero prints as "0". */
export const sci = (x: number): string => (x === 0 ? '0' : x.toExponential(1).replace('e+', 'e'));

/** Mission clock: T+ mm:ss.s */
export function missionTime(seconds: number): string {
  const m = Math.floor(seconds / 60);
  const s = seconds - m * 60;
  return `T+ ${String(m).padStart(2, '0')}:${s.toFixed(1).padStart(4, '0')}`;
}
