import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, refreshKinematics, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, sub } from '../src/sim/momentum';
import { Session } from '../src/sim/session';
import { LEVEL1 } from '../src/sim/level';
import { Autopilot, carryLegs, panelLegs, type Leg } from '../src/sim/autopilot';
import { measureLineUp } from '../src/sim/lineUp';
import { CAPTURE_ENVELOPE } from '../src/sim/grapple';
import { inBasis, MOVE_SPEED, steerBasis, TURN_SPEED } from '../src/control/steering';
import { keysFor } from '../src/ui/teleop';
import { refusal } from '../src/ui/instrument';
import { cardsOf, legCodes, paced, readingTime, steersBy, trainingRun, type Spot, type TrainingHooks } from '../src/tutor/training';
import type { SteerFrame } from '../src/control/steering';
import { vnorm, vscale, vsub, type V3 } from '../src/math';

let mj: Mujoco;
let model: MjModel;
let data: MjData;
let s: Session;

beforeAll(async () => {
  mj = await loadMujoco();
  model = loadModel(mj, modelFiles, 'level1.xml');
  data = new mj.MjData(model);
  s = new Session(mj, model, data, { assembly: LEVEL1 });
});

declare const process: { env: Record<string, string | undefined> };
/** TRAINING_LOG=1 prints the training leg by leg. */
const LOG = !!process.env.TRAINING_LOG;
const attitudeDeg = () => (vnorm(s.attitude.error(data)) * 180) / Math.PI;
const clock = () => data.time;

/** The main camera where the app first puts it, looking at the arm's workspace: its world matrix (column-major). */
function cameraMatrix(eye: V3 = [4.7, 1.2, 2.3], at: V3 = [0.3, 0, 0.1]): number[] {
  const back = vsub(eye, at);
  const b = back.map((x) => x / vnorm(back)) as V3;
  const r0: V3 = [-b[1], b[0], 0];
  const r = r0.map((x) => x / vnorm(r0)) as V3;
  const u: V3 = [b[1] * r[2] - b[2] * r[1], b[2] * r[0] - b[0] * r[2], b[0] * r[1] - b[1] * r[0]];
  return [...r, 0, ...u, 0, ...b, 0, ...eye, 1];
}
const CAMERA = cameraMatrix();

/** What the training did through the app: the spotlights, and each Space it pressed (what came of it, and why, as the callout says). */
const seen = { spots: [] as (Spot | null)[], grabs: [] as { result: string; headline: string; distance: number }[] };
/** The frame the move keys steer by, as F sets it. */
let frame: SteerFrame = 'view';

/** The app's switches, minus the screen, steering by the camera where the app first puts it. */
const hooks: TrainingHooks = {
  setHold: (on) => void (s.attitude.enabled = on),
  setRcs: (on) => void (s.rcs.enabled = on),
  setFrame: (f) => void (frame = f),
  flash: () => {},
  spotlight: (spot) => void seen.spots.push(spot),
  grab: () => {
    refreshKinematics(mj, model, data);
    const lu = measureLineUp(s);
    seen.grabs.push({ result: s.grab(), headline: refusal(lu.scope)[0], distance: lu.approach?.distance ?? NaN });
  },
  steerBasis: () => steerBasis(frame, s.target.quat, CAMERA),
};

/** The keys a player would be holding to make the autopilot's motion: what the app lights on screen. */
function demoKeys(pilot: Autopilot): string[] {
  const m = pilot.motion;
  const speed = vnorm(m.linear);
  const fine = speed > 0.004 && speed < MOVE_SPEED.fine * 1.3;
  const codes = keysFor(vscale(inBasis(hooks.steerBasis(), m.linear), 1 / (fine ? MOVE_SPEED.fine : MOVE_SPEED.normal)), vscale(m.angular, 1 / TURN_SPEED.normal));
  if (fine) codes.push('ShiftLeft');
  return codes;
}

interface LegReport {
  caption: string;
  seconds: number;
  peakDeg: number;
  /** Every key lit on screen during it. */
  lit: Set<string>;
  /** The spacecraft's total angular momentum, at most, through it (N·m·s). */
  totalPeak: number;
}

/** Flies `legs` to the end (or a failure), with each leg's length, the worst attitude during it, the keys it lit, and when a grab became possible and when the claw began to close. */
function fly(legs: Leg[], limit: number): { pilot: Autopilot; legs: LegReport[]; readyAt: number; closedAt: number } {
  const pilot = new Autopilot(s, legs);
  s.pilot = pilot;
  // The app steers by the view between runs, and sets the frame for the first leg as it starts.
  frame = steersBy(legs[0]) ?? 'view';
  const reports: LegReport[] = [];
  let leg = 0;
  let start = data.time;
  let peak = 0;
  let lit = new Set<string>();
  let totalPeak = 0;
  let readyAt = -1;
  let closedAt = -1;
  const close = () => {
    const r = { caption: legs[leg]?.caption ?? '', seconds: data.time - start, peakDeg: peak, lit, totalPeak };
    reports.push(r);
    if (LOG)
      console.log(
        `${String(leg).padStart(2)} ${r.caption.padEnd(28)} ${r.seconds.toFixed(1).padStart(5)} s  peak ${peak.toFixed(2).padStart(6)}°  ` +
          `keys ${[...lit].join(' ').padEnd(14)} total ≤ ${totalPeak.toExponential(1)}  rcs ${s.rcs.mode.padEnd(10)} fastest ${(s.mission.stats.fastestImpact * 100).toFixed(1)} cm/s`,
      );
  };
  for (let i = 0; i < limit * 1000 && pilot.state === 'running'; i++) {
    s.step();
    if (i % 20) continue;
    if (pilot.index !== leg) {
      close();
      leg = pilot.index;
      start = data.time;
      peak = attitudeDeg();
      lit = new Set();
      totalPeak = 0;
      // The app switches the frame (and flashes F) as a leg that steers along the tool starts, or one by the view.
      frame = steersBy(pilot.leg) ?? frame;
    }
    peak = Math.max(peak, attitudeDeg());
    for (const code of demoKeys(pilot)) lit.add(code);
    if (readyAt < 0 && s.grapple.state === 'open' && s.grapple.approach(data)?.ready) readyAt = data.time;
    if (closedAt < 0 && s.grapple.state !== 'open') closedAt = data.time;
    if (i % 100 === 0) totalPeak = Math.max(totalPeak, norm(measureMomentum(mj, model, data).angular));
  }
  close();
  if (pilot.failure) console.log(`stopped: ${pilot.failure}`);
  return { pilot, legs: reports, readyAt, closedAt };
}

describe('training', () => {
  it('names keys that are all on screen, and tells each step on one card, with time to read it', () => {
    const { legs } = trainingRun(s, hooks);
    for (const leg of legs) {
      // Every key a step names glows on screen: none dropped in reading "W A S D · Q E" or "Shift + W".
      const named = leg.keys.split(/[\s·+]+/).filter(Boolean);
      expect(legCodes(leg.keys), leg.caption).toHaveLength(named.length);
    }
    // Moving and turning are a card each, over six moves: each key out and back.
    const cards = cardsOf(legs);
    const card = (caption: string) => legs.flatMap((l, i) => (l.caption === caption ? [cards.of[i]] : []));
    expect(card('Move the arm')).toEqual(Array(6).fill(card('Move the arm')[0]));
    expect(card('Turn the tool')).toEqual(Array(6).fill(card('Turn the tool')[0]));
    expect(cards.count).toBeLessThanOrEqual(14);
    // A one-step card holds until it's been read; a card over several moves goes straight through them, and only its last waits.
    for (const [i, leg] of legs.entries()) {
      const alone = cards.of[i - 1] !== cards.of[i] && cards.of[i + 1] !== cards.of[i];
      if (alone) expect(leg.dwell, leg.caption).toBeGreaterThanOrEqual(readingTime(leg));
      else expect(!!leg.wait, leg.caption).toBe(cards.of[i + 1] !== cards.of[i]);
    }
    // The way home, after a panel goes in, is one card over three moves.
    const home = paced(carryLegs(s, 0), clock).filter((l) => l.caption === 'Bring the arm home');
    expect(home).toHaveLength(3);
    expect(home.map((l) => !!l.wait)).toEqual([false, false, true]);
  });

  it('tours the controls, then grabs panel 1 and holds it, in under two minutes, without touching anything', () => {
    s.reset();
    // The way a run can leave them (the training itself ends with the thrusters on): it sets its own.
    s.attitude.enabled = false;
    s.rcs.enabled = true;
    seen.spots = [];
    seen.grabs = [];
    const run = trainingRun(s, hooks);
    const { pilot, legs, readyAt, closedAt } = fly(run.legs, 300);
    const st = s.mission.stats;
    const shown = legs.reduce((t, l) => t + l.seconds, 0);
    if (LOG) console.log(`training: ${shown.toFixed(0)} s; thrusters ${st.rcsImpulse.toFixed(1)} N·s; hardest contact ${st.hardestContact.toFixed(1)} N, fastest ${(st.fastestImpact * 100).toFixed(1)} cm/s`);
    expect(pilot.state).toBe('done');
    expect(shown).toBeLessThan(120);

    // Each move and turn key lights on its own, in turn: round a square and up and down, out and back.
    const keysOn = (caption: string) => legs.filter((l) => l.caption === caption).map((l) => [...l.lit].sort().join(' '));
    expect(keysOn('Move the arm')).toEqual(['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyE', 'KeyQ']);
    expect(keysOn('Turn the tool')).toEqual(['KeyI', 'KeyK', 'KeyJ', 'KeyL', 'KeyU', 'KeyO']);
    // What each card is about glows, in this order, and nothing is left glowing at the end.
    const spots = seen.spots.filter((x, i) => x !== seen.spots[i - 1]);
    expect(spots).toEqual([null, 'move', 'turn', 'attitude', null, 'camera', 'instrument', null, 'instrument', null]);

    // The stuck valve sets it turning, and the thrusters stop it. Until then the total momentum stays
    // where it started, at about nothing, however the arm moves; they push from outside, so then it doesn't.
    const at = (caption: string) => legs.find((l) => l.caption === caption)!;
    expect(at('Thrusters on').peakDeg).toBeGreaterThan(5);
    expect(st.rcsImpulse).toBeGreaterThan(0);
    for (const l of legs.slice(0, run.physics[0])) expect(l.totalPeak, l.caption).toBeLessThan(1e-3);
    expect(at('A thruster sticks').totalPeak).toBeGreaterThan(0.5);

    // Space pressed 8 cm out: refused, and the callout says why. Then in until the grab would take
    // it, green for most of a second at least, and Space again: the claw closes, and holds panel 1.
    expect(seen.grabs.map((g) => g.result)).toEqual(['not-ready', 'drawing']);
    expect(seen.grabs[0].headline).toBe('Too far to grab');
    expect(seen.grabs[0].distance).toBeGreaterThan(0.07);
    expect(seen.grabs[0].distance).toBeLessThan(0.09);
    expect(seen.grabs[1].distance).toBeLessThan(CAPTURE_ENVELOPE.distance);
    expect(closedAt - readyAt).toBeGreaterThan(0.75);
    expect(s.grapple.state).toBe('latched');
    expect(s.grapple.heldBody).toBe(s.assembly!.order[0].panel);
    expect(s.assembly!.next).toBe(0);
    expect(st.fastestImpact).toBe(0);
    expect(st.hardestContact).toBe(0);
  }, 300_000);

  it('from there, carries panel 1 into its bay and fits panel 2 too', () => {
    const one = fly(paced(carryLegs(s, 0), clock), 300);
    expect(one.pilot.state).toBe('done');
    expect(s.assembly!.next).toBe(1);
    const two = fly(paced(panelLegs(s, 1), clock), 300);
    expect(two.pilot.state).toBe('done');
    expect(s.assembly!.next).toBe(2);
    expect(s.mission.state).toBe('complete');
    expect(s.mission.stats.fastestImpact).toBe(0);
    // The thrusters pushed from outside, so momentum changed, but only by what they put in (booked).
    expect(norm(sub(measureMomentum(mj, model, data).angular, [0, 0, 0]))).toBeGreaterThan(0.1);
  }, 300_000);
});
