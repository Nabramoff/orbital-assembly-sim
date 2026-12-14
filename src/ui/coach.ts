import type { Tone } from './panels';

export interface CoachAction {
  label: string;
  primary?: boolean;
  onClick(): void;
}

export interface CoachContent {
  title: string;
  /** Keys to press, shown as caps before the title ("Shift + A" — move left 7 cm). */
  press?: string;
  /** Which way the move keys steer right now, shown beside the title. */
  frame?: 'view' | 'tool';
  /** Where this is in a sequence, small at the right of the title: "3/14". */
  step?: string;
  body?: string;
  /** A line of live numbers under the body, updated in place (the card isn't rebuilt for it). */
  live?: string;
  /** The keys for it, written like "W A S D · Q E" or "Shift + W"; single letters and key names become caps. */
  keys?: string;
  tone?: Tone;
  actions?: readonly CoachAction[];
  /** 0..1, drawn as a thin bar along the bottom. */
  progress?: number;
}

const KEY_NAMES = new Set(['Shift', 'Space', 'Esc', 'Tab', '⌫', '?', '+']);

const FRAME_NAMES = { view: 'View', tool: 'Tool' } as const;
const FRAME_TIPS = { view: 'Steering by your view (F switches)', tool: 'Steering along the tool (F switches)' } as const;

/** The card at the top of the screen that says what's happening and what to do next. */
export class Coach {
  private shown = '';
  private readonly bar: HTMLElement;
  private readonly liveLine: HTMLElement;

  constructor(private readonly node: HTMLElement) {
    this.bar = document.createElement('i');
    this.liveLine = document.createElement('div');
    this.liveLine.className = 'coach-live';
  }

  get visible(): boolean {
    return !this.node.hidden;
  }

  show(content: CoachContent): void {
    // Rebuild only when something changed, so buttons don't lose hover or focus every frame.
    const key = JSON.stringify({ ...content, actions: content.actions?.map((a) => [a.label, a.primary]), progress: undefined, live: undefined });
    if (key !== this.shown) {
      this.shown = key;
      this.node.replaceChildren(...this.build(content));
      this.node.dataset.tone = content.tone ?? 'normal';
    }
    this.liveLine.hidden = !content.live;
    if (content.live && this.liveLine.textContent !== content.live) this.liveLine.textContent = content.live;
    this.bar.hidden = content.progress === undefined;
    if (content.progress !== undefined) this.bar.style.width = `${Math.round(Math.min(1, Math.max(0, content.progress)) * 100)}%`;
    this.node.hidden = false;
  }

  hide(): void {
    this.node.hidden = true;
    this.shown = '';
  }

  private build(c: CoachContent): HTMLElement[] {
    const out: HTMLElement[] = [];
    const head = document.createElement('div');
    head.className = 'coach-head';
    const title = document.createElement('div');
    title.className = 'coach-title';
    if (c.press) {
      // "Shift + A — move left 7 cm": the keys, then what they do.
      title.append(keyLine(c.press, 'coach-press'), document.createTextNode(` — ${c.title}`));
    } else title.textContent = c.title;
    head.append(title);
    if (c.frame || c.step) {
      const side = document.createElement('div');
      side.className = 'coach-side';
      if (c.frame) {
        const frame = document.createElement('span');
        frame.className = 'coach-frame';
        frame.dataset.frame = c.frame;
        frame.textContent = FRAME_NAMES[c.frame];
        frame.title = FRAME_TIPS[c.frame];
        frame.setAttribute('aria-label', FRAME_TIPS[c.frame]);
        side.append(frame);
      }
      if (c.step) {
        const step = document.createElement('span');
        step.className = 'coach-step';
        step.textContent = c.step;
        side.append(step);
      }
      head.append(side);
    }
    out.push(head);
    if (c.body) {
      const body = document.createElement('div');
      body.className = 'coach-body';
      body.textContent = c.body;
      out.push(body);
    }
    out.push(this.liveLine);
    if (c.keys) out.push(keyLine(c.keys));
    if (c.actions?.length) {
      const row = document.createElement('div');
      row.className = 'coach-actions';
      for (const a of c.actions) {
        const button = document.createElement('button');
        button.type = 'button';
        button.className = a.primary ? 'primary' : '';
        button.textContent = a.label;
        button.addEventListener('click', () => {
          button.blur();
          a.onClick();
        });
        row.append(button);
      }
      out.push(row);
    }
    const track = document.createElement('div');
    track.className = 'coach-progress';
    track.append(this.bar);
    out.push(track);
    return out;
  }
}

/** "W A S D · Q E" as little key caps, with any words in between as plain text. */
export function keyLine(keys: string, className = 'coach-keys'): HTMLElement {
  const line = document.createElement('div');
  line.className = className;
  for (const token of keys.split(/\s+/).filter(Boolean)) {
    const isKey = /^[A-Z0-9]$/.test(token) || KEY_NAMES.has(token);
    const node = document.createElement(isKey && token !== '+' ? 'kbd' : 'span');
    node.textContent = token === '·' ? ' · ' : token;
    if (token === '·') node.className = 'sep';
    line.append(node);
  }
  return line;
}
