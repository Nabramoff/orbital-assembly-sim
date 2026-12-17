import type { Approach, CaptureEnvelope } from '../sim/grapple';
import type { BayAlignment } from '../sim/assembly';
import type { StopEstimate } from '../sim/lineUp';
import type { Tone } from '../ui/panels';
import { DEFAULT_PROFILE } from '../control/profile';
import { inBasis, inToolAxes, type SteerBasis, type SteerFrame } from '../control/steering';
import { qconj, qlog, qmul, qrotate, vadd, vcross, vdot, vnorm, vscale, vsub, type V3 } from '../math';

/**
 * Live coaching: from what's measured right now (the approach to a pin, or a held panel's line-up
 * with its bay) and the axes the keys steer along right now, the one thing to do next, with its
 * keys. The keys come from the same steering axes the keyboard uses, so "A: move left 7 cm" is
 * what A will do. Thresholds have a little hysteresis, so the advice doesn't flicker at an edge; the
 * grab and latch checks themselves are exact.
 */

export type CueStep =
  | 'reach' // fly to the line-up point, 25 cm out from the handle
  | 'turn' // square the tool to the handle
  | 'roll' // roll the claw so the bar lies across its fingers
  | 'center' // put the handle on the tool's line
  | 'close' // close in along the tool
  | 'frame' // switch steering frame first
  | 'slow' // coming in faster than a grab allows
  | 'stop' // can't stop before the handle at this speed
  | 'back' // the handle is behind the claw
  | 'limit' // close: the one limit still stopping the grab
  | 'grab' // all inside the envelope: Space
  | 'lift' // holding it: lift it clear
  | 'square' // turn the held panel to match its bay
  | 'ease' // bring the held panel into its bay
  | 'latching' // inside the bay's envelope: it latches by itself
  | 'wait' // the claw or the latch are working: hold still
  | 'match' // Match Rotation: switch it on (or off, at a limit)
  | 'info'; // where to head next, with no one key for it

export interface Cue {
  step: CueStep;
  /** The keys, as the coach writes them ("Shift + A"); empty when the thing to do is let go, or wait. */
  press: string;
  /** Their KeyboardEvent codes, to light on screen. */
  codes: string[];
  /** What to do, after the keys: "move left 7 cm". */
  text: string;
  /** Why, or the numbers behind it. */
  detail?: string;
  tone: Tone;
}

/** How far out along the pin the tool lines up before closing in (m). */
export const LINE_UP = 0.25;
/**
 * How far behind the grab point a handle's bar may come before it runs into the claw's palm (m,
 * along the tool; negative is behind): a stop any further in pushes the palm into it.
 */
export const CONTACT_ALONG = -0.015;
/**
 * Lined up enough to close in: the tool's axis within this of the pin's (°), the claw rolled within
 * this of the bar lying across its fingers (°), and the pin within this of the tool's line (m).
 * Leaving takes more than entering.
 */
export const SQUARE_DEG = { enter: 5, leave: 2 };
export const ROLLED_DEG = { enter: 6, leave: 2 };
export const CENTERED = { enter: 0.012, leave: 0.006 };
/** A held panel turned within this of its bay (°) before easing it in. */
const BAY_SQUARE_DEG = { enter: 8, leave: 4 };

/**
 * Roughly how far the tool goes if every key is let go now (m): the motion profile brakes at its
 * acceleration limit, and the arm trails the profile by about a tenth of a second. The app has a
 * better estimate (`StopEstimate`, from a copy of the profile itself); this is for when it's missing.
 */
export function stoppingDistance(speed: number): number {
  if (speed <= 0) return 0;
  return (speed * speed) / (2 * DEFAULT_PROFILE.accel) + 0.12 * speed;
}

/** "7 cm", "1.5 cm". */
export function cm(m: number): string {
  const x = Math.abs(m) * 100;
  if (x >= 3) return `${Math.round(x)} cm`;
  return `${Math.max(0.5, Math.round(x * 2) / 2).toFixed(1)} cm`;
}

const speedText = (v: number) => `${(Math.abs(v) * 100).toFixed(1)} cm/s`;
const degText = (rad: number) => `${Math.max(1, Math.round((rad * 180) / Math.PI))}°`;

/** Per steering axis (right, up, forward): the key and word for each way. */
const MOVE_KEYS: readonly { plus: [string, string]; minus: [string, string] }[] = [
  { plus: ['KeyD', 'right'], minus: ['KeyA', 'left'] },
  { plus: ['KeyE', 'up'], minus: ['KeyQ', 'down'] },
  { plus: ['KeyW', 'ahead'], minus: ['KeyS', 'back'] },
];
/** Per tool axis (x, y, z): the turn key and word for each way (see teleop.ts). */
const TURN_KEYS: readonly { plus: [string, string]; minus: [string, string] }[] = [
  { plus: ['KeyJ', 'swing left'], minus: ['KeyL', 'swing right'] },
  { plus: ['KeyI', 'tip up'], minus: ['KeyK', 'tip down'] },
  { plus: ['KeyO', 'roll clockwise'], minus: ['KeyU', 'roll anticlockwise'] },
];

interface Pick {
  axis: number;
  code: string;
  word: string;
  /** How much along that one axis (m or rad). */
  amount: number;
  /** How much of the whole motion one key covers (0..1). */
  share: number;
}

const letter = (code: string) => code.replace(/^Key/, '');

/** The keys for a pick: "Shift + A", and their codes. */
function keysOf(p: Pick, fine: boolean): Pick & { press: string; codes: string[] } {
  return { ...p, press: fine ? `Shift + ${letter(p.code)}` : letter(p.code), codes: fine ? ['ShiftLeft', p.code] : [p.code] };
}

/** The steering axis that does most of a world-frame motion, keeping the last one unless another clearly does more. */
function pickMove(basis: SteerBasis, v: V3, last?: string): Pick {
  const c = inBasis(basis, v);
  let axis = 0;
  for (let k = 1; k < 3; k++) if (Math.abs(c[k]) > Math.abs(c[axis])) axis = k;
  const was = MOVE_KEYS.findIndex((m) => m.plus[0] === last || m.minus[0] === last);
  if (was >= 0 && Math.abs(c[was]) > 0.75 * Math.abs(c[axis])) axis = was;
  const plus = c[axis] >= 0;
  const [code, word] = plus ? MOVE_KEYS[axis].plus : MOVE_KEYS[axis].minus;
  // Along the tool, W and S go forward and back along it.
  const said = axis === 2 && basis.frame === 'tool' ? (plus ? 'forward' : 'back') : word;
  const mag = vnorm(v);
  return { axis, code, word: said, amount: Math.abs(c[axis]), share: mag > 1e-9 ? Math.abs(c[axis]) / mag : 1 };
}

/** The turn key that does most of a world-frame rotation (rotation vector, rad), about the tool's own axes. */
function pickTurn(basis: SteerBasis, r: V3, withRoll: boolean, last?: string): Pick {
  const c = inToolAxes(basis, r);
  const axes = withRoll ? [0, 1, 2] : [0, 1];
  let axis = axes[0];
  for (const k of axes) if (Math.abs(c[k]) > Math.abs(c[axis])) axis = k;
  const was = TURN_KEYS.findIndex((m) => m.plus[0] === last || m.minus[0] === last);
  if (was >= 0 && axes.includes(was) && Math.abs(c[was]) > 0.75 * Math.abs(c[axis])) axis = was;
  const [code, word] = c[axis] >= 0 ? TURN_KEYS[axis].plus : TURN_KEYS[axis].minus;
  const mag = vnorm(r);
  return { axis, code, word, amount: Math.abs(c[axis]), share: mag > 1e-9 ? Math.abs(c[axis]) / mag : 1 };
}

const lastCode = (prev: Cue | null) => prev?.codes.find((c) => c !== 'ShiftLeft');
const wasStep = (prev: Cue | null, ...steps: CueStep[]) => !!prev && steps.includes(prev.step);
const CORRIDOR_STEPS: CueStep[] = ['turn', 'roll', 'center', 'close', 'frame', 'slow', 'stop', 'limit', 'grab', 'back'];

/**
 * What to do next to grab the pin of approach `a`, steering by `basis`. `prev` is the cue given
 * last time, for the hysteresis.
 *
 * In order: grab if it would take; stop if the tool can't stop before the palm meets the bar; close
 * to it, the one limit still in the way; back off if the handle has gone past the claw; fly to the
 * line-up point 25 cm out along the pin if not there yet; then, in the corridor down the pin's axis,
 * slow down if coming in too fast, square the tool, roll the claw so the bar lies across its
 * fingers, put the pin on its line, and close in along it.
 */
export function grabCue(a: Approach, basis: SteerBasis, prev: Cue | null, env: CaptureEnvelope, stop?: StopEstimate | null): Cue {
  const zt = qrotate(a.toolQuat, [0, 0, 1]);
  const zp = qrotate(a.pinQuat, [0, 0, 1]);
  const fromPin = vscale(a.offset, -1);
  const standoff = vdot(fromPin, zp);
  const radial = vnorm(vsub(fromPin, vscale(zp, standoff)));
  const last = lastCode(prev);

  if (a.ready) return { step: 'grab', press: 'Space', codes: ['Space'], text: 'grab', detail: 'The bar is in the claw, square, across the fingers and still: it will take it.', tone: 'good' };
  const rollTurn = vscale(zt, (a.rollDeg * Math.PI) / 180);

  // Heading for the pin faster than the tool can stop: the palm would run into the bar.
  const overrun = stop?.available ? stop.rel[2] < CONTACT_ALONG && Math.hypot(stop.rel[0], stop.rel[1]) < 0.09 : a.lateralMiss < 0.09 && stoppingDistance(a.closing) > a.along - CONTACT_ALONG;
  if (a.closing > 0.01 && a.along > 0 && overrun) {
    return { step: 'stop', press: '', codes: [], text: 'Stop: let go of the move keys', detail: `Closing at ${speedText(a.closing)}, too fast to stop before the palm meets the bar.`, tone: 'alarm' };
  }

  // Close: whichever limit is still in the way, so it's clear why Space won't work yet.
  if (a.distance <= env.distance + 0.015) {
    if (a.rateDeg > env.rateDeg) {
      // The pin turning by itself (a tumbling target): turn with it. Otherwise it's the tool turning: stop.
      const pinDeg = (vnorm(a.pinSpin) * 180) / Math.PI;
      if (pinDeg > env.rateDeg / 2) {
        const t = keysOf(pickTurn(basis, vscale(a.relSpin, -1), true, last), true);
        return { step: 'limit', press: t.press, codes: t.codes, text: `${t.word} with the handle`, detail: `The handle turns ${pinDeg.toFixed(1)}°/s; the tool is ${a.rateDeg.toFixed(1)}°/s off it. A grab needs under ${env.rateDeg}°/s.`, tone: 'warn' };
      }
      return { step: 'limit', press: '', codes: [], text: 'Reduce spin', detail: `Turning ${a.rateDeg.toFixed(1)}°/s against the handle. A grab needs under ${env.rateDeg}°/s: let go of the turn keys.`, tone: 'warn' };
    }
    if (a.speed > env.speed)
      return { step: 'limit', press: '', codes: [], text: 'Slow down', detail: `Moving ${speedText(a.speed)} against the handle. A grab needs under ${env.speed * 100} cm/s.`, tone: 'warn' };
    if (a.angleDeg > env.angleDeg) {
      const t = keysOf(pickTurn(basis, squareUp(zt, zp), false, last), true);
      return { step: 'limit', press: t.press, codes: t.codes, text: `${t.word} ${degText(t.amount)}`, detail: `${Math.round(a.angleDeg)}° off square with the handle. A grab needs under ${env.angleDeg}°.`, tone: 'warn' };
    }
    if (env.rollDeg !== undefined && Math.abs(a.rollDeg) > env.rollDeg) {
      const t = keysOf(pickTurn(basis, rollTurn, true, last), true);
      return { step: 'limit', press: t.press, codes: t.codes, text: `${t.word} ${degText(t.amount)}`, detail: `The bar is ${Math.round(Math.abs(a.rollDeg))}° from lying across the fingers. A grab needs under ${env.rollDeg}°.`, tone: 'warn' };
    }
    const p = keysOf(pickMove(basis, a.offset, last), true);
    return { step: 'limit', press: p.press, codes: p.codes, text: `move ${p.word} ${cm(a.distance - env.distance * 0.7)}`, detail: `${cm(a.distance)} from the handle. A grab needs the bar within ${env.distance * 100} cm of the grab point.`, tone: 'warn' };
  }

  // The handle has gone past the claw (beside it, behind the palm): back off along the tool.
  if (a.along < -0.03) {
    const p = keysOf(pickMove(basis, vscale(zt, -1), last), false);
    return { step: 'back', press: p.press, codes: p.codes, text: `back off ${cm(0.08 - a.along)}`, detail: 'The handle has gone past the claw. Back off, then line up again.', tone: 'warn' };
  }

  const inCorridor = wasStep(prev, ...CORRIDOR_STEPS) ? radial < 0.14 && standoff > -0.02 && standoff < 0.45 : radial < 0.1 && standoff > 0 && standoff < 0.35;
  if (!inCorridor) {
    // To the line-up point: across first, then along the pin's axis, so the tool never heads in off-line.
    const lineUp = vadd(a.pinPos, vscale(zp, LINE_UP));
    const v = vsub(lineUp, a.toolPos);
    const axial = vscale(zp, vdot(v, zp));
    const across = vsub(v, axial);
    const leg = vnorm(across) > 0.025 ? across : axial;
    const p = keysOf(pickMove(basis, leg, last), vnorm(leg) < 0.1);
    return { step: 'reach', press: p.press, codes: p.codes, text: `move ${p.word} ${cm(p.amount)}`, detail: `To ${LINE_UP * 100} cm out from the handle, then line up on it.`, tone: 'normal' };
  }

  // In the corridor. Coming in faster than a grab allows: say so early, while there's room to slow.
  if (a.closing > env.speed * 1.15) {
    return { step: 'slow', press: 'Shift', codes: ['ShiftLeft'], text: 'slow down', detail: `Closing at ${speedText(a.closing)}. A grab needs under ${env.speed * 100} cm/s; with Shift the arm moves at 2.`, tone: 'warn' };
  }

  const turning = wasStep(prev, 'turn') ? a.angleDeg > SQUARE_DEG.leave : a.angleDeg > SQUARE_DEG.enter;
  if (turning) {
    const t = keysOf(pickTurn(basis, squareUp(zt, zp), false, last), a.angleDeg < 15);
    return { step: 'turn', press: t.press, codes: t.codes, text: `${t.word} ${degText(t.amount)}`, detail: `The tool is ${Math.round(a.angleDeg)}° off square with the handle. Square it up first.`, tone: 'normal' };
  }

  const rolling = wasStep(prev, 'roll') ? Math.abs(a.rollDeg) > ROLLED_DEG.leave : Math.abs(a.rollDeg) > ROLLED_DEG.enter;
  if (rolling) {
    const t = keysOf(pickTurn(basis, rollTurn, true, last), Math.abs(a.rollDeg) < 15);
    return {
      step: 'roll',
      press: t.press,
      codes: t.codes,
      text: `${t.word} ${degText(t.amount)}`,
      detail: `The bar is ${Math.round(Math.abs(a.rollDeg))}° from lying across the fingers: they only close round it square. Level it in the tool camera.`,
      tone: 'normal',
    };
  }

  const centering = wasStep(prev, 'center') ? a.lateralMiss > CENTERED.leave : a.lateralMiss > CENTERED.enter;
  if (centering) {
    // Steered by where the tool will stop once the keys come up, not where it is: the arm runs on a
    // centimetre or so after a key is let go, and steering by now overshoots the line every time.
    const ahead = stop?.available ? lateralAtStop(a, stop) : a.lateral;
    const detail = `The handle is ${cm(a.lateralMiss)} off the tool's line: going straight in would miss it. Put it on the crosshair.`;
    if (vnorm(ahead) <= CENTERED.leave) return { step: 'center', press: '', codes: [], text: 'let go: it’s drifting onto the line', detail, tone: 'normal' };
    const p = keysOf(pickMove(basis, ahead, last), true);
    return { step: 'center', press: p.press, codes: p.codes, text: `move ${p.word} ${cm(p.amount)}`, detail, tone: 'normal' };
  }

  // Lined up: close in along the tool. By the view, that's one key only if the tool points along a view axis.
  const p = keysOf(pickMove(basis, zt, last), true);
  if (basis.frame === 'view' && p.share < 0.9) {
    return { step: 'frame', press: 'F', codes: ['KeyF'], text: 'steer along the tool', detail: 'The tool doesn’t point along a view axis. Along the tool, W goes straight down it.', tone: 'normal' };
  }
  const toGo = Math.max(0, a.along - Math.sqrt(Math.max(0, (0.7 * env.distance) ** 2 - a.lateralMiss ** 2)));
  return { step: 'close', press: p.press, codes: p.codes, text: `close in ${cm(toGo)}`, detail: `Slowly, under ${env.speed * 100} cm/s, till the bar is between the fingers. Space grabs once the crosshair turns green.`, tone: 'normal' };
}

/** Where the pin will be off the tool's line once the tool stops (world, m), from the stop estimate's reading in the tool camera's axes. */
function lateralAtStop(a: Approach, stop: StopEstimate): V3 {
  return vadd(vscale(qrotate(a.toolQuat, [0, 1, 0]), stop.rel[0]), vscale(qrotate(a.toolQuat, [1, 0, 0]), stop.rel[1]));
}

/** The rotation (world rotation vector, rad) that turns the tool's axis `zt` to point down the pin's axis `zp`. */
function squareUp(zt: V3, zp: V3): V3 {
  const want = vscale(zp, -1);
  const axis = vcross(zt, want);
  const s = vnorm(axis);
  const angle = Math.atan2(s, vdot(zt, want));
  if (s < 1e-9) return [0, 0, 0];
  return vscale(axis, angle / s);
}

/**
 * Holding the next panel, near its bay: what to do to latch it. Null when it's still far off
 * (over 35 cm), where the way round matters more than any one key.
 */
export function bayCue(al: BayAlignment, basis: SteerBasis, prev: Cue | null, latch: CaptureEnvelope, stop?: StopEstimate | null): Cue | null {
  const last = lastCode(prev);
  const letGo = 'It latches by itself; Space would let go of it.';
  if (al.ready) return { step: 'latching', press: '', codes: [], text: 'Hold still: the bay is taking it', detail: 'Inside the latch’s limits.', tone: 'good' };
  // Coming in faster than it can stop: it would run into the bus. (`rel[2]` is how far out of the bay it would stop.)
  const overrun = stop?.available ? stop.rel[2] < 0.01 && Math.hypot(stop.rel[0], stop.rel[1]) < 0.3 : stoppingDistance(al.closing) > al.distance - 0.01;
  if (al.closing > 0.01 && al.distance < 0.35 && overrun) {
    return { step: 'stop', press: '', codes: [], text: 'Stop: let go of the move keys', detail: `Closing at ${speedText(al.closing)}, too fast to stop before the bay.`, tone: 'alarm' };
  }
  const turn = qlog(qmul(al.bay.quat, qconj(al.mount.quat))); // world rotation, panel to bay
  if (al.distance <= latch.distance + 0.02) {
    if (al.rateDeg > latch.rateDeg) return { step: 'limit', press: '', codes: [], text: 'Reduce spin', detail: `Turning ${al.rateDeg.toFixed(1)}°/s against the bay; under ${latch.rateDeg}°/s latches. ${letGo}`, tone: 'warn' };
    if (al.speed > latch.speed) return { step: 'limit', press: '', codes: [], text: 'Slow down', detail: `Moving ${speedText(al.speed)} against the bay; under ${latch.speed * 100} cm/s latches. ${letGo}`, tone: 'warn' };
    if (al.angleDeg > latch.angleDeg) {
      const t = keysOf(pickTurn(basis, turn, true, last), true);
      return { step: 'limit', press: t.press, codes: t.codes, text: `${t.word} ${degText(t.amount)}`, detail: `${Math.round(al.angleDeg)}° off the bay; under ${latch.angleDeg}° latches. ${letGo}`, tone: 'warn' };
    }
    const p = keysOf(pickMove(basis, al.offset, last), true);
    return { step: 'limit', press: p.press, codes: p.codes, text: `ease it ${p.word} ${cm(al.distance - latch.distance * 0.8)}`, detail: `${cm(al.distance)} from the bay; under ${latch.distance * 100} cm latches. ${letGo}`, tone: 'warn' };
  }
  if (al.distance > (wasStep(prev, 'square', 'ease', 'slow', 'stop') ? 0.45 : 0.35)) return null;
  if (al.closing > latch.speed * 1.15) {
    return { step: 'slow', press: 'Shift', codes: ['ShiftLeft'], text: 'slow down', detail: `Closing at ${speedText(al.closing)}. The latch wants under ${latch.speed * 100} cm/s.`, tone: 'warn' };
  }
  const turning = wasStep(prev, 'square') ? al.angleDeg > BAY_SQUARE_DEG.leave : al.angleDeg > BAY_SQUARE_DEG.enter;
  if (turning) {
    const t = keysOf(pickTurn(basis, turn, true, last), al.angleDeg < 15);
    return { step: 'square', press: t.press, codes: t.codes, text: `${t.word} ${degText(t.amount)}`, detail: `${Math.round(al.angleDeg)}° off the bay. Match the glowing ghost.`, tone: 'normal' };
  }
  const p = keysOf(pickMove(basis, al.offset, last), true);
  return { step: 'ease', press: p.press, codes: p.codes, text: `ease it ${p.word} ${cm(p.amount)}`, detail: `Into the ghost, slowly. ${letGo}`, tone: 'normal' };
}

/**
 * Just grabbed something: lift it clear. E lifts straight up by the view; along the tool it
 * wouldn't, so from the tool frame the first step is back to the view.
 */
export function liftCue(frame: SteerFrame, lifted: number, goal: number): Cue {
  if (frame === 'tool') return { step: 'frame', press: 'F', codes: ['KeyF'], text: 'switch to View', detail: 'Steering by the view, E lifts straight up.', tone: 'good' };
  const left = goal - lifted;
  return { step: 'lift', press: 'E', codes: ['KeyE'], text: left > 0.005 ? `lift clear ${cm(left)}` : 'lift clear', tone: 'good' };
}

/** Just let go of something: back the claw straight off it, along the tool. */
export function backOffCue(basis: SteerBasis, toolQuat: [number, number, number, number]): Cue {
  const zt = qrotate(toolQuat, [0, 0, 1]);
  const p = keysOf(pickMove(basis, vscale(zt, -1)), false);
  return { step: 'back', press: p.press, codes: p.codes, text: 'back off the handle', detail: 'Straight back along the tool, clear of the panel, before swinging anywhere.', tone: 'good' };
}
