import type { V3 } from '../math';

/** Keys that jog the tool target. Translation is camera-relative; rotation is about the tool's axes. */
const MOVE: Record<string, [number, number]> = {
  KeyD: [0, 1], KeyA: [0, -1], // camera right
  KeyE: [1, 1], KeyQ: [1, -1], // camera up
  KeyW: [2, 1], KeyS: [2, -1], // camera forward
};
const TURN: Record<string, [number, number]> = {
  KeyI: [0, 1], KeyK: [0, -1], // about tool x
  KeyJ: [1, 1], KeyL: [1, -1], // about tool y
  KeyU: [2, 1], KeyO: [2, -1], // about tool z (roll)
};

export const JOG_KEYS = new Set([...Object.keys(MOVE), ...Object.keys(TURN), 'ShiftLeft', 'ShiftRight']);

/** Tracks held keys and turns them into jog directions. */
export class KeyboardJog {
  private readonly held = new Set<string>();

  constructor(target: Window) {
    target.addEventListener('keydown', (e) => {
      if (JOG_KEYS.has(e.code) && !e.metaKey && !e.ctrlKey && !e.altKey) this.held.add(e.code);
    });
    target.addEventListener('keyup', (e) => this.held.delete(e.code));
    target.addEventListener('blur', () => this.held.clear());
  }

  get fine(): boolean {
    return this.held.has('ShiftLeft') || this.held.has('ShiftRight');
  }

  /** Move direction in camera axes (right, up, forward), each −1..1. */
  get move(): V3 {
    return this.axes(MOVE);
  }

  /** Turn direction about the tool's x, y and z axes, each −1..1. */
  get turn(): V3 {
    return this.axes(TURN);
  }

  get active(): boolean {
    return [...this.held].some((k) => k in MOVE || k in TURN);
  }

  private axes(map: Record<string, [number, number]>): V3 {
    const v: V3 = [0, 0, 0];
    for (const key of this.held) {
      const m = map[key];
      if (m) v[m[0]] += m[1];
    }
    return v;
  }
}
