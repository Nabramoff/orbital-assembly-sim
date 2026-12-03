import { MISSIONS, playable, type MissionId, type MissionSpec } from '../missions';
import { KeycapBar, MOVE_CLUSTER, TURN_CLUSTER, type Action } from './keycaps';

function el<K extends keyof HTMLElementTagNameMap>(tag: K, className = '', text = ''): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

/** The keys worth knowing before anything else, drawn big. */
const FIRST_KEYS: Action[] = [
  { code: 'ShiftLeft', label: 'Shift', text: 'fine control', title: '' },
  { code: 'Space', label: 'Space', text: 'grab · let go', title: '' },
  { code: 'KeyF', label: 'F', text: 'steer by view · tool', title: '' },
  { code: 'KeyH', label: 'H', text: 'wheels hold', title: '' },
  { code: 'KeyR', label: 'R', text: 'RCS thrusters', title: '' },
  { code: 'KeyC', label: 'C', text: 'tool cameras', title: '' },
  { code: 'KeyP', label: 'P', text: 'pause', title: '' },
  { code: 'KeyM', label: 'M', text: 'this menu', title: '' },
];

/**
 * The welcome screen and mission menu: what this is, the controls, and the missions (the playable
 * ones, and the ones still to come). Pops up on arrival and comes back with M.
 */
export class IntroMenu {
  /** Each playable mission's "Start ▸" label, to say "Restart ▸" on the one being flown. */
  private readonly goLabels = new Map<MissionId, HTMLElement>();

  constructor(
    private readonly node: HTMLElement,
    options: { current: MissionId | null; onPick(mission: MissionSpec): void; onClose(): void },
  ) {
    const card = el('div', 'intro-card');
    const head = el('div', 'intro-head');
    head.append(el('div', 'intro-title', 'ORBITAL ASSEMBLY'), el('div', 'intro-pitch', 'Fly a robot arm on a spacecraft floating free in orbit. There’s nothing to push against: whatever the arm pushes, the spacecraft feels.'));

    const controls = el('section', 'intro-section');
    controls.append(el('div', 'intro-label', 'CONTROLS'));
    new KeycapBar(controls, { clusters: [MOVE_CLUSTER, TURN_CLUSTER], actions: FIRST_KEYS, large: true });
    controls.append(
      el(
        'p',
        'intro-note',
        'Hold a key to send the blue target ghost on its way; the arm follows it at its own pace. Or drag the ghost’s arrows and rings with the mouse. The same keys are on screen, and they light up as you press them.',
      ),
    );

    const missions = el('section', 'intro-section');
    missions.append(el('div', 'intro-label', 'MISSIONS'));
    const list = el('div', 'intro-missions');
    for (const m of MISSIONS) {
      const open = playable(m);
      const item = el(open ? 'button' : 'div', open ? 'intro-mission' : 'intro-mission soon');
      if (item instanceof HTMLButtonElement) {
        item.type = 'button';
        item.addEventListener('click', () => options.onPick(m));
      }
      const text = el('div', 'intro-mission-text');
      text.append(el('div', 'intro-mission-tag', m.tag), el('div', 'intro-mission-title', m.title), el('div', 'intro-mission-summary', m.summary));
      const go = el('span', 'intro-go', open ? 'Start ▸' : 'Coming soon');
      if (open) this.goLabels.set(m.id, go);
      item.append(text, go);
      list.append(item);
    }
    this.setCurrent(options.current);
    missions.append(list);

    const foot = el('div', 'intro-foot');
    const skip = el('button', 'intro-skip', 'Skip · just let me fly');
    skip.type = 'button';
    skip.addEventListener('click', () => options.onClose());
    foot.append(skip, el('span', 'intro-hint', 'New here? Start with training.  M brings this menu back.'));

    card.append(head, controls, missions, foot);
    node.replaceChildren(card);
    node.addEventListener('click', (e) => {
      if (e.target === node) options.onClose();
    });
  }

  get open(): boolean {
    return !this.node.hidden;
  }

  /** The mission being flown now, if any: its entry offers a restart. */
  setCurrent(current: MissionId | null): void {
    for (const [id, label] of this.goLabels) label.textContent = id === current ? 'Restart ▸' : 'Start ▸';
  }

  show(): void {
    this.node.hidden = false;
  }

  hide(): void {
    this.node.hidden = true;
  }
}
