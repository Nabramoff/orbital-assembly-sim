import { panelLegs, type Leg } from '../sim/autopilot';
import type { Pose, Session } from '../sim/session';
import { vadd, vnorm, type V3 } from '../math';

/** The switches the training throws. They go through the app, so the keys on screen show them. */
export interface TrainingHooks {
  setHold(on: boolean): void;
  setRcs(on: boolean): void;
  /** Lights a key on screen for a moment, as if it had been pressed. */
  flash(code: string): void;
}

const DEG = Math.PI / 180;
/** How far the arm lifts to show the spacecraft tipping (m, world frame). */
const LIFT: V3 = [-0.3, 0, 0.45];
/** The stuck thruster valve: its torque on the bus (N·m, bus frame), three and a half times what the wheels can push, and for how long (s). */
const MISFIRE: V3 = [0, 0.7, 0];
const MISFIRE_SECONDS = 2.5;

/** Time to read a leg's words (s): three or four words a second, and a second to look up. */
export function readingTime(leg: Leg): number {
  const words = `${leg.caption} ${leg.note ?? ''}`.trim().split(/\s+/).length;
  return 1 + words / 3.5;
}

/** The training's legs, and how many of them, from the start, show the physics (the rest fit panel 1). */
export interface TrainingRun {
  legs: Leg[];
  physicsSteps: number;
}

/** Each leg lasts at least as long as its words take to read. */
export const paced = (legs: Leg[]): Leg[] => legs.map((leg) => ({ ...leg, dwell: Math.max(leg.dwell ?? 0, readingTime(leg)) }));

/**
 * The training, flown by the autopilot and told in the coach card. First the physics: with the
 * wheel hold off, lifting the arm tips the spacecraft; with it on, the wheels turn it back and soak
 * up the next move; a thruster valve sticks open, and the thrusters stop the spin. Then panel 1,
 * fitted step by step. Build it after a reset: it starts from the arm's home pose.
 */
export function trainingRun(session: Session, hooks: TrainingHooks): TrainingRun {
  const s = session;
  const attitudeDeg = () => vnorm(s.attitude.error(s.data)) / DEG;
  const home = s.home;
  const raised: Pose = { pos: vadd(home.pos, LIFT), quat: home.quat };
  let started = 0;
  let fired = -1;
  const physics: Leg[] = [
    {
      caption: 'Welcome to training',
      keys: '',
      note: 'This spacecraft has lost its solar panels, and two new ones drift alongside. Watch the autopilot fit one, step by step. The keys light up as it uses them.',
      // The usual switches, whatever the last run left on: thrusters would stop the tipping it's about to show.
      enter: () => {
        hooks.setHold(true);
        hooks.setRcs(false);
      },
      done: () => true,
    },
    {
      caption: 'Wheel hold off',
      keys: 'H',
      note: 'Three reaction wheels inside keep the spacecraft pointing one way. H switches them off, to show what they do.',
      enter: () => {
        hooks.setHold(false);
        hooks.flash('KeyH');
      },
      done: () => true,
    },
    {
      caption: 'Every push pushes back',
      keys: 'E',
      note: 'With nothing to push against, the arm pushes the spacecraft instead. Lift the arm, and the spacecraft tips the other way, with just as much momentum as the arm.',
      goal: () => raised,
      speed: 0.08,
    },
    {
      caption: 'Wheel hold on',
      keys: 'H',
      note: 'The wheels spin up and turn the spacecraft back. The arm, the spacecraft and the wheels trade momentum, but the total never changes.',
      enter: () => {
        hooks.setHold(true);
        hooks.flash('KeyH');
      },
      done: () => attitudeDeg() < 0.5,
      timeout: 60,
    },
    {
      caption: 'Now the wheels hold it',
      keys: 'Q',
      note: 'Bring the arm back down, and the wheels soak up the push: the spacecraft hardly moves.',
      goal: () => home,
      speed: 0.05,
      settle: true,
    },
    {
      caption: 'A thruster sticks',
      keys: '',
      note: 'The wheels can only push so hard. Watch what happens when a thruster valve sticks open…',
      enter: () => {
        hooks.setRcs(false);
        started = s.data.time;
        fired = -1;
      },
      act: () => {
        if (fired >= 0 || s.data.time - started < 2) return;
        fired = s.data.time;
        s.rcs.misfire(MISFIRE, MISFIRE_SECONDS, fired);
      },
      done: () => fired >= 0 && s.data.time - fired > 4,
    },
    {
      caption: 'Thrusters on',
      keys: 'R',
      note: 'It’s turning faster than the wheels can stop. R switches on the thrusters. They fire in pairs that twist without pushing, and stop the spin, but they burn fuel. Unlike the wheels, they push from outside: the total changes, by just what they add.',
      enter: () => {
        hooks.setRcs(true);
        hooks.flash('KeyR');
      },
      done: () => s.rcs.mode === 'standby' && attitudeDeg() < 1,
      timeout: 60,
    },
  ];
  return { legs: paced([...physics, ...panelLegs(s, 0)]), physicsSteps: physics.length };
}
