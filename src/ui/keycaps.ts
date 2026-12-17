/**
 * The keyboard, drawn: key caps that light up while their key is held (or while the autopilot is
 * doing what that key would do), and that are buttons too. Tap or hold one on a touch screen and
 * it's as good as the key.
 */

export interface Cap {
  /** `KeyboardEvent.code` of the key. */
  code: string;
  /** What's printed on it. */
  label: string;
  /** A small mark under the label: which way it moves or turns. */
  glyph?: string;
}

/** A block of caps, like WASD, with a title under it. */
export interface Cluster {
  id: string;
  title: string;
  rows: readonly (readonly Cap[])[];
}

/** One cap with a word beside it, for a one-press action (grab, pause…). */
export interface Action extends Cap {
  text: string;
  title: string;
  /** What a click or tap does. Without it the cap is only a picture (as in the intro). */
  onPress?(): void;
}

function el<K extends keyof HTMLElementTagNameMap>(tag: K, className = '', text = ''): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

export class KeycapBar {
  readonly element: HTMLElement;
  private readonly caps = new Map<string, HTMLElement[]>();
  private readonly texts = new Map<string, HTMLElement>();
  private readonly titles = new Map<string, HTMLElement>();
  private readonly blocks = new Map<string, HTMLElement>();
  private readonly flashes = new Map<string, number>();
  private pressed = new Set<string>();
  private hinted = new Set<string>();

  constructor(
    root: HTMLElement,
    options: {
      clusters: readonly Cluster[];
      actions: readonly Action[];
      /** Called when a cluster cap is pressed or let go with the pointer: hold to jog. */
      onHold?(code: string, down: boolean): void;
      large?: boolean;
    },
  ) {
    this.element = el('div', options.large ? 'keycaps large' : 'keycaps');
    for (const cluster of options.clusters) {
      const block = el('div', 'kc-cluster');
      const grid = el('div', 'kc-grid');
      for (const row of cluster.rows) {
        const line = el('div', 'kc-row');
        for (const cap of row) line.append(this.cap(cap, options.onHold));
        grid.append(line);
      }
      const title = el('div', 'kc-title', cluster.title);
      this.titles.set(cluster.id, title);
      this.blocks.set(cluster.id, block);
      block.append(grid, title);
      this.element.append(block);
    }
    if (options.actions.length) {
      const actions = el('div', 'kc-actions');
      for (const action of options.actions) {
        const item = action.onPress ? el('button', 'kc-action') : el('div', 'kc-action');
        if (item instanceof HTMLButtonElement) {
          item.type = 'button';
          item.addEventListener('click', () => {
            action.onPress?.();
            item.blur(); // keep Space from clicking it again
          });
        }
        item.title = action.title;
        const text = el('span', 'kc-text', action.text);
        this.texts.set(action.code, text);
        item.append(this.cap(action), text);
        this.register(action.code, item);
        actions.append(item);
      }
      this.element.append(actions);
    }
    root.append(this.element);
  }

  private cap(spec: Cap, onHold?: (code: string, down: boolean) => void): HTMLElement {
    const cap = el('span', spec.label.length > 1 ? 'kc-cap wide' : 'kc-cap');
    cap.append(el('b', '', spec.label));
    if (spec.glyph) cap.append(el('i', '', spec.glyph));
    this.register(spec.code, cap);
    if (onHold) {
      cap.classList.add('holdable');
      const up = (e: PointerEvent) => {
        if (!cap.classList.contains('held')) return;
        cap.classList.remove('held');
        onHold(spec.code, false);
        e.preventDefault();
      };
      cap.addEventListener('pointerdown', (e) => {
        cap.setPointerCapture(e.pointerId);
        cap.classList.add('held');
        onHold(spec.code, true);
        e.preventDefault();
      });
      cap.addEventListener('pointerup', up);
      cap.addEventListener('pointercancel', up);
      cap.addEventListener('lostpointercapture', up);
    }
    return cap;
  }

  private register(code: string, node: HTMLElement): void {
    const list = this.caps.get(code) ?? [];
    list.push(node);
    this.caps.set(code, list);
  }

  /** Lights the caps of the keys held now (plus any still flashing). Call every frame. */
  setPressed(codes: Iterable<string>): void {
    const now = performance.now();
    const next = new Set(codes);
    for (const [code, until] of this.flashes) {
      if (until > now) next.add(code);
      else this.flashes.delete(code);
    }
    for (const code of this.pressed) if (!next.has(code)) this.caps.get(code)?.forEach((n) => n.classList.remove('down'));
    for (const code of next) if (!this.pressed.has(code)) this.caps.get(code)?.forEach((n) => n.classList.add('down'));
    this.pressed = next;
  }

  /** Lights a cap for a moment, as if it were tapped. */
  flash(code: string, ms = 600): void {
    this.flashes.set(code, performance.now() + ms);
  }

  /** Shows a switch as on (lit) or off. */
  setOn(code: string, on: boolean): void {
    this.caps.get(code)?.forEach((n) => n.classList.toggle('on', on));
  }

  setText(code: string, text: string): void {
    const node = this.texts.get(code);
    if (node && node.textContent !== text) node.textContent = text;
  }

  /** A block of caps, by its cluster's id ("move", "turn"). */
  cluster(id: string): HTMLElement | undefined {
    return this.blocks.get(id);
  }

  setTitle(cluster: string, text: string): void {
    const node = this.titles.get(cluster);
    if (node && node.textContent !== text) node.textContent = text;
  }

  /** Marks the caps the coach says to press next (and unmarks the rest). */
  setHint(codes: readonly string[]): void {
    const next = new Set(codes);
    if (next.size === this.hinted.size && [...next].every((c) => this.hinted.has(c))) return;
    for (const code of this.hinted) if (!next.has(code)) this.caps.get(code)?.forEach((n) => n.classList.remove('hint'));
    for (const code of next) if (!this.hinted.has(code)) this.caps.get(code)?.forEach((n) => n.classList.add('hint'));
    this.hinted = next;
  }

  /** Greys a cap out (say, grab while there's nothing to grab). */
  setDisabled(code: string, disabled: boolean): void {
    this.caps.get(code)?.forEach((n) => n.classList.toggle('disabled', disabled));
  }
}

/** The move and turn blocks: WASD-QE for translation, IJKL-UO for rotation. */
export const MOVE_CLUSTER: Cluster = {
  id: 'move',
  title: 'Move',
  rows: [
    [
      { code: 'KeyQ', label: 'Q', glyph: 'down' },
      { code: 'KeyW', label: 'W', glyph: 'ahead' },
      { code: 'KeyE', label: 'E', glyph: 'up' },
    ],
    [
      { code: 'KeyA', label: 'A', glyph: 'left' },
      { code: 'KeyS', label: 'S', glyph: 'back' },
      { code: 'KeyD', label: 'D', glyph: 'right' },
    ],
  ],
};

export const TURN_CLUSTER: Cluster = {
  id: 'turn',
  title: 'Turn',
  rows: [
    [
      { code: 'KeyU', label: 'U', glyph: '↺' },
      { code: 'KeyI', label: 'I', glyph: '▲' },
      { code: 'KeyO', label: 'O', glyph: '↻' },
    ],
    [
      { code: 'KeyJ', label: 'J', glyph: '◀' },
      { code: 'KeyK', label: 'K', glyph: '▼' },
      { code: 'KeyL', label: 'L', glyph: '▶' },
    ],
  ],
};
