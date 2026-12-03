import type { V3 } from '../math';

/**
 * Keys that jog the tool target. Translation is along the axes of the view you steer by: right, up,
 * forward (the main camera's, or, in tool mode, the boresight camera's). Rotation is about the tool's
 * own axes, named as the boresight camera sees them: its up is the tool's x, its right the tool's y,
 * and it looks along the tool's z.
 */
const MOVE: Record<string, [number, number]> = {
  KeyD: [0, 1], KeyA: [0, -1], // right, left
  KeyE: [1, 1], KeyQ: [1, -1], // up, down
  KeyW: [2, 1], KeyS: [2, -1], // forward, back
};
const TURN: Record<string, [number, number]> = {
  KeyI: [1, 1], KeyK: [1, -1], // tip the tool's axis up, down (about its y)
  KeyJ: [0, 1], KeyL: [0, -1], // swing it left, right (about its x)
  KeyU: [2, -1], KeyO: [2, 1], // roll it anticlockwise, clockwise, seen from behind (about its z)
};

const FINE = ['ShiftLeft', 'ShiftRight'];
export const JOG_KEYS = new Set([...Object.keys(MOVE), ...Object.keys(TURN), ...FINE]);

/** Tracks held keys, and on-screen caps held with the pointer, and turns them into jog directions. */
export class KeyboardJog {
  private readonly held = new Set<string>();
  private readonly touched = new Set<string>();

  constructor(target: Window) {
    target.addEventListener('keydown', (e) => {
      if (JOG_KEYS.has(e.code) && !e.metaKey && !e.ctrlKey && !e.altKey) this.held.add(e.code);
    });
    target.addEventListener('keyup', (e) => this.held.delete(e.code));
    target.addEventListener('blur', () => {
      this.held.clear();
      this.touched.clear();
    });
  }

  /** An on-screen cap pressed or let go. */
  press(code: string, down: boolean): void {
    if (down) this.touched.add(code);
    else this.touched.delete(code);
  }

  /** Every key held right now, from the keyboard or the screen. */
  get codes(): Set<string> {
    return new Set([...this.held, ...this.touched]);
  }

  get fine(): boolean {
    return FINE.some((k) => this.held.has(k) || this.touched.has(k));
  }

  /** Move direction along the steering axes (right, up, forward), each −1..1. */
  get move(): V3 {
    return this.axes(MOVE);
  }

  /** Turn direction about the tool's x, y and z axes, each −1..1. */
  get turn(): V3 {
    return this.axes(TURN);
  }

  get active(): boolean {
    return [...this.codes].some((k) => k in MOVE || k in TURN);
  }

  private axes(map: Record<string, [number, number]>): V3 {
    const v: V3 = [0, 0, 0];
    for (const key of this.codes) {
      const m = map[key];
      if (m) v[m[0]] += m[1];
    }
    return v;
  }
}

/**
 * The keys a player would hold for a motion: `move` along the steering axes and `turn` about the
 * tool's, each as a fraction of full speed. Anything under `threshold` doesn't count.
 */
export function keysFor(move: V3, turn: V3, threshold = 0.15): string[] {
  const codes: string[] = [];
  for (const [code, [axis, sign]] of Object.entries(MOVE)) if (move[axis] * sign > threshold) codes.push(code);
  for (const [code, [axis, sign]] of Object.entries(TURN)) if (turn[axis] * sign > threshold) codes.push(code);
  return codes;
}
