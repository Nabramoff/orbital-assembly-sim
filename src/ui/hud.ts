export interface HudRow {
  key: string;
  label: string;
}

/** Minimal text HUD: a title bar, label/value rows, and a key hint line. */
export class Hud {
  private readonly values = new Map<string, HTMLElement>();
  private readonly subtitle: HTMLElement;

  constructor(root: HTMLElement, title: string, rows: HudRow[], keys: string) {
    const head = el('div', 'hud-head');
    this.subtitle = el('span', 'hud-sub');
    head.append(el('span', 'hud-title', title), this.subtitle);

    const grid = el('dl', 'hud-grid');
    for (const row of rows) {
      const value = el('dd');
      grid.append(el('dt', '', row.label), value);
      this.values.set(row.key, value);
    }
    root.replaceChildren(head, grid, el('div', 'hud-keys', keys));
  }

  set(key: string, text: string): void {
    const node = this.values.get(key);
    if (node && node.textContent !== text) node.textContent = text;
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
