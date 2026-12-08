import type { Tone } from './panels';
import { cleanName } from '../scores';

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
  /** A line under the score: a new high score, a place in the table, or why it doesn't count. */
  note?: string;
  noteTone?: Tone;
  /** For a run that made the high-score table: the initials it's under, which the player can change. */
  name?: { value: string; onChange(name: string): void };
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
    let input: HTMLInputElement | null = null;
    if (content.name) {
      const name = content.name;
      const field = el('label', 'end-name');
      input = el('input');
      input.value = name.value;
      input.maxLength = 3;
      input.placeholder = 'AAA';
      input.autocomplete = 'off';
      input.spellcheck = false;
      input.setAttribute('autocapitalize', 'characters');
      input.addEventListener('input', () => {
        const clean = cleanName(input!.value);
        if (input!.value !== clean) input!.value = clean;
        name.onChange(clean);
      });
      input.addEventListener('keydown', (e) => {
        if (e.key === 'Enter' || e.key === 'Escape') input!.blur();
      });
      field.append(el('span', '', 'Your initials'), input);
      card.append(field);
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
    if (input) {
      input.focus();
      input.select();
    }
  }

  hide(): void {
    this.node.hidden = true;
  }
}
