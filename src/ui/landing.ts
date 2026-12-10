import { MISSIONS, missionById, playable, type MissionId, type MissionSpec } from '../missions';
import { KeycapBar, MOVE_CLUSTER, TURN_CLUSTER } from './keycaps';
import { GITHUB_ICON, LOCK_ICON, LOGO_MARK, MISSION_ICONS, MUSIC_ICON, MUSIC_OFF_ICON, PLAY_ICON } from './icons';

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

export interface LandingOptions {
  /** What's selected when the page opens. */
  selected: MissionId;
  onPlay(mission: MissionSpec): void;
  /** Back to the run the menu was opened over. */
  onResume(): void;
  /** The music switch. */
  onMusic(): void;
}

/**
 * The front page, and the menu: the game's name and what it's about, what you can play (and the
 * missions still to come), how to play, and a big Play button. On arrival it sits over the
 * spacecraft flying itself; during a run, M brings it back over the paused scene.
 */
export class Landing {
  private selected: MissionSpec;
  private resumable = false;
  private readonly playable = MISSIONS.filter(playable);
  private readonly rows = new Map<MissionId, HTMLButtonElement>();
  private readonly resume: HTMLButtonElement;
  private readonly music: HTMLButtonElement;
  private readonly keycaps: KeycapBar;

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

    const pitch = el('div', 'ld-pitch');
    const question = el('p');
    question.append(
      el('strong', '', 'How do robots work in outer space?'),
      ' Without solid ground to anchor them or air resistance to slow them down, moving objects in orbit is very different from moving them on Earth. Every action has a reaction: swing a robot arm, and the whole spacecraft turns with it.',
    );
    const invite = el('p', 'ld-invite');
    invite.append(
      el('b', '', 'Try operating a space robot yourself!'),
      ' Install new solar panels on a satellite, clean up space debris, and catch a tumbling spacecraft – but be careful managing your momentum to avoid spinning out and ending your mission!',
    );
    pitch.append(question, invite);

    const levels = el('div', 'ld-levels');
    levels.setAttribute('role', 'radiogroup');
    levels.setAttribute('aria-label', 'What to play');
    for (const m of this.playable) {
      const row = el('button', 'ld-level');
      row.type = 'button';
      row.setAttribute('role', 'radio');
      const icon = el('span', 'ld-icon');
      icon.innerHTML = MISSION_ICONS[m.id];
      const text = el('span', 'ld-level-text');
      text.append(el('span', 'ld-level-title', m.title), el('span', 'ld-level-sum', m.summary));
      row.append(icon, text, el('span', 'ld-tag', m.tag));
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

    // ---- How to play
    const info = el('aside', 'ld-info');
    info.setAttribute('aria-label', 'How to play');
    info.append(
      el('h2', 'ld-info-title', 'How to play'),
      el('p', 'ld-goal', 'Grab each new panel by its pin, carry it to its bay and ease it in. Hit anything faster than 5 cm/s and the run is over.'),
    );
    this.keycaps = new KeycapBar(info, { clusters: [MOVE_CLUSTER, TURN_CLUSTER], actions: [] });
    const keys = el('dl', 'ld-keys');
    for (const [key, what] of KEYS) {
      const dt = el('dt');
      dt.append(el('kbd', '', key));
      keys.append(dt, el('dd', '', what));
    }
    info.append(keys, el('p', 'ld-tip', 'Slow is smooth: the faster the arm moves, the more the spacecraft swings.'));

    const foot = el('footer', 'ld-foot');
    this.music = el('button', 'ld-music');
    this.music.type = 'button';
    this.music.dataset.music = '';
    this.music.addEventListener('click', () => options.onMusic());
    const link = el('a');
    link.href = REPO_URL;
    link.target = '_blank';
    link.rel = 'noopener';
    link.innerHTML = GITHUB_ICON;
    link.append('Source');
    link.title = 'The source on GitHub';
    foot.append(this.music, link);

    node.replaceChildren(veil, main, info, foot);
    this.selected = this.playable[0];
    this.select(missionById(options.selected) ?? this.playable[0]);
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

  /** Shows on its switch whether the music is on. */
  setMusic(on: boolean): void {
    this.music.innerHTML = on ? MUSIC_ICON : MUSIC_OFF_ICON;
    this.music.append(on ? 'Music on' : 'Music off');
    this.music.setAttribute('aria-pressed', String(on));
    this.music.title = `Ambient music ${on ? 'on' : 'off'} (V)`;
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
}
