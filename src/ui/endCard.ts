import type { Tone } from './panels';

export interface EndCardContent {
  title: string;
  tone: Tone;
  /** One line under the title: why the mission failed, or what was done. */
  summary: string;
  rows: readonly [string, string][];
  /** The big figure at the bottom, with its label. */
  score: { label: string; value: string };
  foot: string;
}

/** The card over the scene at the end of a run: how it went, and the score. */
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
    const card = document.createElement('div');
    card.className = 'end-card';
    const title = document.createElement('div');
    title.className = 'end-title';
    title.dataset.tone = content.tone;
    title.textContent = content.title;
    const summary = document.createElement('div');
    summary.className = 'end-summary';
    summary.textContent = content.summary;
    const rows = document.createElement('dl');
    rows.className = 'end-rows';
    for (const [label, value] of content.rows) {
      const dt = document.createElement('dt');
      dt.textContent = label;
      const dd = document.createElement('dd');
      dd.textContent = value;
      rows.append(dt, dd);
    }
    const score = document.createElement('div');
    score.className = 'end-score';
    const scoreLabel = document.createElement('span');
    scoreLabel.textContent = content.score.label;
    const scoreValue = document.createElement('strong');
    scoreValue.textContent = content.score.value;
    score.append(scoreLabel, scoreValue);
    const foot = document.createElement('div');
    foot.className = 'end-foot';
    foot.textContent = content.foot;
    card.append(title, summary, rows, score, foot);
    this.node.replaceChildren(card);
    this.node.hidden = false;
  }

  hide(): void {
    this.node.hidden = true;
  }
}
