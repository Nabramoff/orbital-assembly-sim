import { MISSIONS, missionById, playable, type MissionId, type MissionSpec } from '../missions';
import { TABLE_SIZE, topScores } from '../scores';
import { KeycapBar, MOVE_CLUSTER, TURN_CLUSTER } from './keycaps';
import { LOCK_ICON, LOGO_MARK, MISSION_ICONS, PLAY_ICON } from './icons';

const REPO_URL = 'https://github.com/Nabramoff/orbital-assembly-sim';

/** The keys worth knowing besides the move and turn blocks. */
const KEYS: [string, string][] = [
  ['Space', 'grab, or let go'],
  ['Shift', 'hold to go slow'],
  ['F', 'steer along the tool'],
  ['H', 'wheel hold'],
  ['R', 'thrusters'],
  ['C', 'cameras'],
  ['M', 'this menu'],
  ['?', 'every control'],
];

function el<K extends keyof HTMLElementTagNameMap>(tag: K, className = '', text = ''): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

const clock = (seconds: number) => `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`;
const day = (ms: number) => new Date(ms).toLocaleDateString('en-US', { month: 'short', day: 'numeric' });

export interface LandingOptions {
  /** What's selected when the page opens. */
  selected: MissionId;
  onPlay(mission: MissionSpec): void;
  /** Back to the run the menu was opened over. */
  onResume(): void;
}

type Tab = 'how' | 'scores';

/**
 * The front page, and the menu: the game's name and what it's about, what you can play (and the
 * missions still to come), how to play, high scores, and a big Play button. On arrival it sits over
 * the spacecraft flying itself; during a run, M brings it back over the paused scene.
 */
export class Landing {
  private selected: MissionSpec;
  private resumable = false;
  private readonly playable = MISSIONS.filter(playable);
  private readonly rows = new Map<MissionId, HTMLButtonElement>();
  private readonly best: HTMLElement;
  private readonly resume: HTMLButtonElement;
  private readonly keycaps: KeycapBar;
  private readonly board: HTMLElement;
  private readonly tabs = new Map<Tab, { tab: HTMLButtonElement; panel: HTMLElement }>();

  constructor(
    private readonly node: HTMLElement,
    private readonly options: LandingOptions,
  ) {
    const veil = el('div', 'ld-veil');

    // ---- Name, pitch, what to play, Play
    const main = el('main', 'ld-main');
    const brand = el('header', 'ld-brand');
    const mark = el('div', 'ld-mark');
    mark.innerHTML = LOGO_MARK;
    const logo = el('h1', 'ld-logo');
    logo.append(el('span', 'ld-logo-a', 'Orbital'), el('span', 'ld-logo-b', 'Assembly'));
    brand.append(mark, logo);

    const pitch = el('p', 'ld-pitch');
    pitch.append(
      el('strong', '', 'Fly a robot arm on a spacecraft floating free above Earth.'),
      ' Every move pushes back: swing the arm and the whole spacecraft turns. Fit new solar panels without sending it into a spin.',
    );

    const levels = el('div', 'ld-levels');
    levels.setAttribute('role', 'radiogroup');
    levels.setAttribute('aria-label', 'What to play');
    this.best = el('span', 'ld-best');
    for (const m of this.playable) {
      const row = el('button', 'ld-level');
      row.type = 'button';
      row.setAttribute('role', 'radio');
      const icon = el('span', 'ld-icon');
      icon.innerHTML = MISSION_ICONS[m.id];
      const text = el('span', 'ld-level-text');
      text.append(el('span', 'ld-level-title', m.title), el('span', 'ld-level-sum', m.summary));
      const side = el('span', 'ld-side');
      side.append(el('span', 'ld-tag', m.tag));
      if (m.id === 'solar') side.append(this.best);
      row.append(icon, text, side);
      row.addEventListener('click', () => this.select(m));
      row.addEventListener('dblclick', () => this.play());
      this.rows.set(m.id, row);
      levels.append(row);
    }

    // The missions still to come: one locked row at the foot of the list.
    const later = MISSIONS.filter((x) => !playable(x));
    if (later.length) {
      const soon = el('div', 'ld-level ld-locked');
      soon.title = later.map((m) => `${m.tag}, ${m.title}: ${m.summary}`).join('\n');
      const lock = el('span', 'ld-icon');
      lock.innerHTML = LOCK_ICON;
      const text = el('span', 'ld-level-text');
      text.append(el('span', 'ld-level-title', 'More missions soon'), el('span', 'ld-level-sum', later.map((m) => m.title).join(' · ')));
      soon.append(lock, text);
      levels.append(soon);
    }

    const actions = el('div', 'ld-actions');
    const play = el('button', 'ld-play');
    play.type = 'button';
    play.innerHTML = PLAY_ICON;
    play.append(el('span', '', 'Play now'));
    play.addEventListener('click', () => this.play());
    this.resume = el('button', 'ld-resume', 'Resume');
    this.resume.type = 'button';
    this.resume.addEventListener('click', () => options.onResume());
    actions.append(play, this.resume);
    main.append(brand, pitch, levels, actions);

    // ---- How to play and high scores, in tabs
    const info = el('aside', 'ld-info');
    const tablist = el('div', 'ld-tabs');
    tablist.setAttribute('role', 'tablist');
    const how = el('section', 'ld-panel ld-how');
    this.board = el('section', 'ld-panel ld-scores');
    for (const [id, label, panel] of [
      ['how', 'How to play', how],
      ['scores', 'High scores', this.board],
    ] as const) {
      const tab = el('button', 'ld-tab', label);
      tab.type = 'button';
      tab.setAttribute('role', 'tab');
      tab.addEventListener('click', () => this.showTab(id));
      panel.setAttribute('role', 'tabpanel');
      this.tabs.set(id, { tab, panel });
      tablist.append(tab);
    }

    how.append(el('p', 'ld-goal', 'Grab each new panel by its pin, carry it to its bay and ease it in. Hit anything faster than 5 cm/s and the run is over.'));
    this.keycaps = new KeycapBar(how, { clusters: [MOVE_CLUSTER, TURN_CLUSTER], actions: [] });
    const keys = el('dl', 'ld-keys');
    for (const [key, what] of KEYS) {
      const dt = el('dt');
      dt.append(el('kbd', '', key));
      keys.append(dt, el('dd', '', what));
    }
    how.append(keys, el('p', 'ld-tip', 'Slow is smooth: the faster the arm moves, the more the spacecraft swings.'));
    info.append(tablist, how, this.board);

    const foot = el('footer', 'ld-foot');
    const link = el('a', '', 'Source on GitHub');
    link.href = REPO_URL;
    link.target = '_blank';
    link.rel = 'noopener';
    foot.append('Real rigid-body physics by MuJoCo, running in your browser. ', link);

    node.replaceChildren(veil, main, info, foot);
    this.selected = this.playable[0];
    this.select(missionById(options.selected) ?? this.playable[0]);
    this.showTab('how');
  }

  get open(): boolean {
    return !this.node.hidden;
  }

  /** Opens the page; `resumable` when it's over a run you can go back to. */
  show(resumable: boolean, selected?: MissionId): void {
    this.resumable = resumable;
    this.resume.hidden = !resumable;
    const pick = selected && missionById(selected);
    if (pick && playable(pick)) this.select(pick);
    this.refreshScores();
    this.node.hidden = false;
    document.body.classList.add('landing-open');
    // Replay the entrance.
    this.node.classList.remove('ld-enter');
    void this.node.offsetWidth;
    this.node.classList.add('ld-enter');
  }

  hide(): void {
    this.node.hidden = true;
    document.body.classList.remove('landing-open');
  }

  play(): void {
    this.options.onPlay(this.selected);
  }

  /** The keyboard while the page is open: arrows choose, Enter plays, Esc or M goes back to the run. True if it was used. */
  key(event: KeyboardEvent): boolean {
    if (event.key === 'ArrowDown' || event.key === 'ArrowUp') {
      const list = this.playable;
      const i = list.indexOf(this.selected) + (event.key === 'ArrowDown' ? 1 : -1);
      this.select(list[(i + list.length) % list.length], true);
      return true;
    }
    if (event.key === 'Enter') {
      const active = document.activeElement;
      // A focused button or link does its own thing; anywhere else (or a mission row), Enter plays.
      if (active instanceof HTMLAnchorElement || (active instanceof HTMLButtonElement && !active.classList.contains('ld-level'))) return false;
      this.play();
      return true;
    }
    if ((event.key === 'Escape' || event.code === 'KeyM') && this.resumable) {
      this.options.onResume();
      return true;
    }
    return false;
  }

  /** Lights the keys in How to play as they're pressed. */
  setPressed(codes: Iterable<string>): void {
    this.keycaps.setPressed(codes);
  }

  private select(mission: MissionSpec, focus = false): void {
    this.selected = mission;
    for (const [id, row] of this.rows) {
      const on = id === mission.id;
      row.setAttribute('aria-checked', String(on));
      row.tabIndex = on ? 0 : -1;
      if (on && focus) row.focus();
    }
  }

  private showTab(id: Tab): void {
    if (id === 'scores') this.refreshScores();
    for (const [key, { tab, panel }] of this.tabs) {
      tab.setAttribute('aria-selected', String(key === id));
      panel.hidden = key !== id;
    }
  }

  private refreshScores(): void {
    const entries = topScores('solar');
    this.best.textContent = entries.length ? `Best ${entries[0].score.toLocaleString('en-US')}` : '';
    const head = el('div', 'ld-board-head');
    head.append(el('span', 'ld-board-title', 'Solar panel repair'), el('span', 'ld-tag', 'Mission 1'));
    // Arcade style: every place on the table is there, the empty ones waiting.
    const board = el('ol', 'ld-board');
    for (let i = 0; i < TABLE_SIZE; i++) {
      const e = entries[i];
      const line = el('li', e ? '' : 'empty');
      if (e?.orbit) line.title = 'Flown in orbit';
      line.append(
        el('span', 'rank', String(i + 1)),
        el('span', 'name', e ? e.name || '---' : '---'),
        el('span', 'score', e ? e.score.toLocaleString('en-US') : '—'),
        el('span', 'time', e ? clock(e.time) : ''),
        el('span', 'date', e ? day(e.date) : ''),
      );
      board.append(line);
    }
    const note = entries.length ? 'Scores are kept in this browser.' : 'No scores yet: finish Mission 1 to set the first.';
    this.board.replaceChildren(head, board, el('p', 'ld-board-note', note));
  }
}
