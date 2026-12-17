import { closeInGoal, LINE_UP, lineUpOn, toolPose, type Leg } from '../sim/autopilot';
import type { Pose, Session } from '../sim/session';
import { MOVE_SPEED, TURN_SPEED, type SteerBasis, type SteerFrame } from '../control/steering';
import { qexp, qmul, vadd, vnorm, vscale, vsub, type V3 } from '../math';

/** What the training points at on screen with a glow: the move keys, the turn keys, the attitude panel, the tool camera, the approach panel. */
export type Spot = 'move' | 'turn' | 'attitude' | 'camera' | 'instrument';

/** The switches the training throws. They go through the app, so the screen shows them. */
export interface TrainingHooks {
  setHold(on: boolean): void;
  setRcs(on: boolean): void;
  /** Steers the move keys by the view or along the tool, as F does. */
  setFrame(frame: SteerFrame): void;
  /** Lights a key on screen for a moment, as if it had been pressed. */
  flash(code: string): void;
  /** Glows round one thing on screen (null for nothing). */
  spotlight(spot: Spot | null): void;
  /** Presses Space as a player would: a grab that can't happen snaps the claw shut on nothing and says why. */
  grab(): void;
  /** The axes the move keys steer along now. The tour moves along them, so the key it names is the one that lights. */
  steerBasis(): SteerBasis;
}

const DEG = Math.PI / 180;
/** How far the tour moves the target each way (m), and how far it turns the tool (rad): at a held key's speed. */
const NUDGE = 0.1;
const TURN = 20 * DEG;
/** How fast it closes in from the line-up point (m/s): a held W, slower than a player's top speed. */
const CLOSE_IN = 0.05;
/** The stuck thruster valve: its torque on the bus (N·m, bus frame), three and a half times what the wheels can push, and for how long (s). */
const MISFIRE: V3 = [0, 0.7, 0];
const MISFIRE_SECONDS = 2.5;
/** Where the tour presses Space too soon (m out from the bar), and how long it shows everything green before the real grab (s). */
const TOO_SOON = 0.08;
const SHOW_GREEN = 0.8;

/** Time to read a leg's words (s): three or four words a second, and a second to look up. */
export function readingTime(leg: Leg): number {
  const words = `${leg.caption} ${leg.note ?? ''}`.trim().split(/\s+/).length;
  return 1 + words / 3.5;
}

/** The key codes a leg's keys name: "W A S D · Q E", "Shift + W", "Space", "H · E". */
export function legCodes(keys: string): string[] {
  return keys
    .split(/[\s·+]+/)
    .filter(Boolean)
    .map((k) => (k === 'Shift' ? 'ShiftLeft' : k === 'Space' ? 'Space' : /^[A-Z]$/.test(k) ? `Key${k}` : ''))
    .filter(Boolean);
}

/**
 * The frame a leg steers in, as the app sets it: along the tool where its keys name F, by the view
 * where they name a move key but not F. A leg that names no move key (a turn, Space) leaves the frame
 * as it was.
 */
export function steersBy(leg: Leg | null): SteerFrame | null {
  const keys = leg?.keys.split(/[\s·+]+/) ?? [];
  if (!keys.some((k) => k.length === 1 && 'WASDQE'.includes(k))) return null;
  return keys.includes('F') ? 'tool' : 'view';
}

/** A leg that carries on with the words of the one before shares its card. */
const sameCard = (a: Leg | undefined, b: Leg) => !!a && a.caption === b.caption && a.note === b.note;

/** Which card each leg is told on (legs that carry on with the same words share one), and how many cards there are. */
export function cardsOf(legs: readonly Leg[]): { of: number[]; count: number } {
  const of: number[] = [];
  let card = -1;
  legs.forEach((leg, i) => of.push(sameCard(legs[i - 1], leg) ? card : ++card));
  return { of, count: card + 1 };
}

/**
 * Each card stays up at least as long as its words take to read (`clock` is sim time, s). A card
 * of one leg holds still at the end until then; a card over several legs moves straight on through
 * them, and only its last waits, if the moves were quicker than the reading.
 */
export function paced(legs: Leg[], clock: () => number): Leg[] {
  const out: Leg[] = [];
  for (let i = 0; i < legs.length; ) {
    let j = i + 1;
    while (j < legs.length && sameCard(legs[j - 1], legs[j])) j++;
    const reading = readingTime(legs[i]);
    if (j - i === 1) out.push({ ...legs[i], dwell: Math.max(legs[i].dwell ?? 0, reading) });
    else {
      let shown = 0;
      const first = legs[i];
      const last = legs[j - 1];
      out.push({
        ...first,
        enter: () => {
          shown = clock();
          first.enter?.();
        },
      });
      out.push(...legs.slice(i + 1, j - 1));
      out.push({ ...last, wait: () => clock() - shown >= reading && (last.wait?.() ?? true) });
    }
    i = j;
  }
  return out;
}

/** The training's legs, and which of them, [from, to), show what the thrusters do to momentum. */
export interface TrainingRun {
  legs: Leg[];
  physics: [number, number];
}

/**
 * The training: a tour of the controls, flown by the autopilot and told in the coach card, the keys
 * it uses lit on screen and what it talks about glowing. W A S D and Q E move the target, one
 * key at a time; I J K L and U O turn the tool; a thruster sticks open and R stops the spin; then a
 * real job, panel 1's handle: the tool camera and the approach panel, squaring up and rolling, a
 * Space pressed too soon, and the grab. It ends holding panel 1, for the player to carry in. Build
 * it after a reset: it starts from the arm's home pose.
 */
export function trainingRun(session: Session, hooks: TrainingHooks): TrainingRun {
  const s = session;
  const clock = () => s.data.time;
  const attitudeDeg = () => vnorm(s.attitude.error(s.data)) / DEG;
  const lit = (spot: Spot | null, leg: Leg): Leg => ({
    ...leg,
    enter: () => {
      hooks.spotlight(spot);
      leg.enter?.();
    },
  });

  // The pose the move and turn cards start from, and the steering axes then.
  let base: Pose = s.home;
  let basis: SteerBasis | null = null;
  const start = () => {
    base = s.target;
    basis = hooks.steerBasis();
  };
  /** `by` metres forward, right and up from where the card started. */
  const moved = ([forward, right, up]: V3) => (): Pose => {
    const b = basis!;
    return { pos: vadd(base.pos, vadd(vscale(b.forward, forward), vadd(vscale(b.right, right), vscale(b.up, up)))), quat: base.quat };
  };
  const turned = (about: V3) => (): Pose => ({ pos: base.pos, quat: qmul(base.quat, qexp(vscale(about, TURN))) });
  // Each move ends once the target is there and the arm nearly is, so the next key follows on.
  const nudge = (goal: () => Pose): Pick<Leg, 'goal' | 'done'> => ({
    goal,
    done: () => vnorm(vsub(s.target.pos, goal().pos)) < 1e-4 && vnorm(vsub(toolPose(s).pos, goal().pos)) < 0.02,
  });

  const move = {
    caption: 'Move the arm',
    keys: 'W A S D · Q E',
    note: 'W A S D move the target, the flashing tube, ahead, left, back and right. E and Q move it up and down. The arm follows the target.',
    speed: MOVE_SPEED.normal,
  };
  const turn = {
    caption: 'Turn the tool',
    keys: 'I K · J L · U O',
    note: 'I and K tip the tool up and down, J and L swing it left and right, and U and O roll it.',
    turnRate: TURN_SPEED.normal,
  };
  let started = 0;
  let fired = -1;
  const thrusters: Leg[] = [
    {
      caption: 'A thruster sticks',
      keys: '',
      note: 'The reaction wheels hold the spacecraft steady (H switches them), but only so hard. Watch a thruster valve stick open…',
      enter: () => {
        hooks.setRcs(false);
        started = s.data.time;
        fired = -1;
      },
      act: () => {
        if (fired >= 0 || s.data.time - started < 1.5) return;
        fired = s.data.time;
        s.rcs.misfire(MISFIRE, MISFIRE_SECONDS, fired);
      },
      done: () => fired >= 0 && s.data.time - fired > 4,
    },
    {
      caption: 'Thrusters on',
      keys: 'R',
      note: 'Too fast for the wheels. R switches on the thrusters, which fire to stop the spin. They push from outside, so the momentum total changes.',
      enter: () => {
        hooks.setRcs(true);
        hooks.flash('KeyR');
      },
      done: () => s.rcs.mode === 'standby' && attitudeDeg() < 1,
      timeout: 60,
    },
  ];

  const grapple = s.grapple;
  const slot = s.assembly!.order[0];
  const onPin = (standoff: number) => (): Pose => lineUpOn(s, 0, standoff);
  const along = () => (grapple.state === 'open' ? (grapple.approach(s.data)?.along ?? Infinity) : -Infinity);
  let refused = false;
  // Space, lit on screen as it's pressed.
  const press = () => {
    hooks.flash('Space');
    hooks.grab();
  };
  // The grab would take, and has for `seconds`: every row green, and the crosshair.
  let greenSince = -1;
  const greenFor = (seconds: number) => (): boolean => {
    const a = grapple.state === 'open' ? grapple.approach(s.data) : null;
    if (!a?.ready || a.target !== slot.target) {
      greenSince = -1;
      return false;
    }
    if (greenSince < 0) greenSince = s.data.time;
    return s.data.time - greenSince >= seconds;
  };
  // 25 cm over the handle, the tool still pointing as it was: where the flight goes, and stays while the cards explain.
  const hover = (): Pose => ({ pos: onPin(LINE_UP)().pos, quat: s.target.quat });
  // Squaring up only turns: the target stays where it was.
  let over: V3 = [0, 0, 0];

  const tour: Leg[] = [
    lit(null, {
      caption: 'Welcome to training',
      keys: '',
      note: 'The autopilot shows you the controls, lighting each key it uses. Press any move key to take over.',
      // The usual switches, whatever the last run left on.
      enter: () => {
        hooks.setHold(true);
        hooks.setRcs(false);
        hooks.setFrame('view');
      },
      done: () => true,
    }),
    // One key at a time: W A S D round a square, back to the start, then E up and Q down.
    lit('move', { ...move, enter: start, ...nudge(moved([NUDGE, 0, 0])) }),
    { ...move, ...nudge(moved([NUDGE, -NUDGE, 0])) },
    { ...move, ...nudge(moved([0, -NUDGE, 0])) },
    { ...move, ...nudge(moved([0, 0, 0])) },
    { ...move, ...nudge(moved([0, 0, NUDGE])) },
    { ...move, ...nudge(moved([0, 0, 0])) },
    // About the tool's own axes: I then K (its y), J then L (its x), U then O (its z).
    lit('turn', { ...turn, enter: start, goal: turned([0, 1, 0]) }),
    { ...turn, goal: turned([0, 0, 0]) },
    { ...turn, goal: turned([1, 0, 0]) },
    { ...turn, goal: turned([0, 0, 0]) },
    { ...turn, goal: turned([0, 0, -1]) },
    { ...turn, goal: turned([0, 0, 0]) },
    lit('attitude', thrusters[0]),
    lit('attitude', thrusters[1]),
    lit(null, {
      caption: `Fly to ${slot.label}’s handle`,
      keys: 'W A S D · Q E',
      note: `Now a real job: grab ${slot.label}’s yellow handle. Move first, turn later: stop 25 cm above it.`,
      goal: hover,
      speed: MOVE_SPEED.normal,
      done: () => vnorm(vsub(toolPose(s).pos, lineUpOn(s, 0, LINE_UP).pos)) < 0.02,
    }),
    lit('camera', {
      caption: 'The tool camera',
      keys: 'C',
      note: 'On the wrist, looking past the claw: the crosshair is the grab point, the dashed line the tool’s axis, the diamond the handle. C hides it.',
      goal: hover,
      done: () => true,
    }),
    lit('instrument', {
      caption: 'The approach panel',
      keys: '',
      note: 'Beside it, the handle on a scope: a grab needs it inside the 2 cm ring. Each row is a limit, green once met. Space grabs only when all are.',
      goal: hover,
      done: () => true,
    }),
    lit('instrument', {
      caption: 'Square up and roll',
      keys: 'I K · J L · U O',
      note: 'Point the tool straight at the handle and roll it till the bar lies across the fingers: Angle and Roll turn green.',
      enter: () => (over = s.target.pos),
      goal: () => ({ pos: over, quat: onPin(LINE_UP)().quat }),
      turnRate: 10 * DEG,
      settle: true,
    }),
    lit(null, {
      caption: 'Close in',
      keys: 'F · W',
      note: 'F makes W move straight along the tool: in it goes.',
      goal: closeInGoal(s, 0, LINE_UP, TOO_SOON, CLOSE_IN),
      speed: 0.2,
      turnRate: 30 * DEG,
      done: () => along() <= TOO_SOON + 0.003,
      timeout: 40,
    }),
    lit('instrument', {
      caption: 'Space too soon',
      keys: 'Space',
      note: 'From 8 cm, the claw shuts on nothing: the bar must be between the fingers, within 2 cm.',
      goal: onPin(TOO_SOON),
      enter: () => (refused = false),
      act: () => {
        if (refused) return;
        refused = true;
        press();
      },
    }),
    lit('instrument', {
      caption: 'Close in slowly',
      keys: 'F · Shift + W',
      note: 'Shift slows W to a creep. Once the bar is between the fingers, every row turns green, and the crosshair too.',
      goal: closeInGoal(s, 0, TOO_SOON),
      speed: 0.2,
      turnRate: 30 * DEG,
      enter: () => (greenSince = -1),
      done: greenFor(SHOW_GREEN),
      timeout: 40,
    }),
    lit(null, {
      caption: 'Grab',
      keys: 'Space',
      note: 'All green: Space. The fingers close round the bar and the claw draws it in. Got it!',
      enter: press,
      done: () => grapple.state === 'latched' && grapple.heldBody === slot.panel,
      timeout: 20,
    }),
  ];
  const legs = paced(tour, clock);
  const from = legs.findIndex((l) => l.caption === thrusters[0].caption);
  return { legs, physics: [from, from + thrusters.length] };
}
