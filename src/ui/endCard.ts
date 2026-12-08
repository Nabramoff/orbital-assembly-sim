import type { Tone } from './panels';

export interface EndCardAction {
  label: string;
  primary?: boolean;
  onClick(): void;
}

export interface EndCardContent {
  title: string;
  tone: Tone;
  /** One line under the title: what was done, or why it failed. */
  summary: string;
  /** The big figure, or null when there's no score. */
  score: string | null;
  /** A line under the score, e.g. why there isn't one. */
  note?: string;
  noteTone?: Tone;
  rows: readonly [string, string][];
  actions: readonly EndCardAction[];
}

function el<K extends keyof HTMLElementTagNameMap>(tag: K, className = '', text = ''): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

/** The card over the scene at the end of a run: how it went, the score, and what next. */
export class EndCard {
  constructor(private readonly node: HTMLElement) {
    node.addEventListener('click', (e) => {
      if (e.target === node) this.hide();
    });
  }

  get open(): boolean {
    return !this.node.hidden;
  }

  show(content: EndCardContent): void {
    const card = el('div', 'end-card');
    const title = el('div', 'end-title', content.title);
    title.dataset.tone = content.tone;
    card.append(title, el('div', 'end-summary', content.summary));

    if (content.score !== null) {
      const score = el('div', 'end-score');
      score.append(el('span', 'end-score-label', 'Score'), el('strong', '', content.score));
      card.append(score);
    }
    if (content.note) {
      const note = el('div', 'end-note', content.note);
      note.dataset.tone = content.noteTone ?? 'normal';
      card.append(note);
    }

    const rows = el('dl', 'end-rows');
    for (const [label, value] of content.rows) rows.append(el('dt', '', label), el('dd', '', value));
    card.append(rows);

    const actions = el('div', 'end-actions');
    for (const a of content.actions) {
      const button = el('button', a.primary ? 'primary' : '', a.label);
      button.type = 'button';
      button.addEventListener('click', () => {
        button.blur();
        a.onClick();
      });
      actions.append(button);
    }
    card.append(actions);
    this.node.replaceChildren(card);
    this.node.hidden = false;
  }

  hide(): void {
    this.node.hidden = true;
  }
}
