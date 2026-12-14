import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, spacecraftMomentum, sub } from '../src/sim/momentum';
import { Session } from '../src/sim/session';
import { LEVEL1 } from '../src/sim/level';
import { Autopilot, panelLegs, type Leg } from '../src/sim/autopilot';
import { legCodes, paced, trainingRun, type TrainingHooks } from '../src/tutor/training';
import { vnorm } from '../src/math';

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

/** What the app's switches do, minus the keys on screen. */
const hooks: TrainingHooks = {
  setHold: (on) => (s.attitude.enabled = on),
  setRcs: (on) => (s.rcs.enabled = on),
  flash: () => {},
};

interface LegReport {
  caption: string;
  seconds: number;
  peakDeg: number;
  /** What the Momentum panel shows, averaged through the leg (|N·m·s|): the arm's share, the spacecraft turning, the wheels. */
  arm: number;
  turning: number;
  wheels: number;
  /** The most the spacecraft's total angular momentum got to (N·m·s). */
  totalPeak: number;
}

/** Flies `legs` to the end (or a failure), with each leg's length, the worst attitude during it, and its momentum. */
function fly(legs: Leg[], limit: number): { pilot: Autopilot; legs: LegReport[] } {
  const pilot = new Autopilot(s, legs);
  s.pilot = pilot;
  const reports: LegReport[] = [];
  let leg = 0;
  let start = data.time;
  let peak = 0;
  let sums = { arm: 0, turning: 0, wheels: 0, n: 0, totalPeak: 0 };
  const sample = () => {
    measureMomentum(mj, model, data);
    const sv = s.servicer;
    const m = spacecraftMomentum(model, data, sv.bus, sv.busDof, sv.wheelBodies);
    sums.arm += norm(m.arm);
    sums.turning += norm(m.turning);
    sums.wheels += norm(m.wheels);
    sums.n++;
    sums.totalPeak = Math.max(sums.totalPeak, norm(m.total));
  };
  const close = () => {
    const n = Math.max(1, sums.n);
    const r = { caption: legs[leg]?.caption ?? '', seconds: data.time - start, peakDeg: peak, arm: sums.arm / n, turning: sums.turning / n, wheels: sums.wheels / n, totalPeak: sums.totalPeak };
    reports.push(r);
    if (LOG)
      console.log(
        `${String(leg).padStart(2)} ${r.caption.padEnd(34)} ${r.seconds.toFixed(1).padStart(5)} s  peak ${peak.toFixed(2).padStart(6)}°  ` +
          `momentum: arm ${r.arm.toFixed(3)}, turning ${r.turning.toFixed(3)}, wheels ${r.wheels.toFixed(3)}, total ≤ ${r.totalPeak.toExponential(1)}  ` +
          `rcs ${s.rcs.mode.padEnd(10)} hardest ${s.mission.stats.hardestContact.toFixed(1)} N, fastest ${(s.mission.stats.fastestImpact * 100).toFixed(1)} cm/s`,
      );
  };
  for (let i = 0; i < limit * 1000 && pilot.state === 'running'; i++) {
    s.step();
    if (i % 20) continue;
    peak = Math.max(peak, attitudeDeg());
    if (i % 100 === 0) sample();
    if (pilot.index !== leg) {
      close();
      leg = pilot.index;
      start = data.time;
      peak = attitudeDeg();
      sums = { arm: 0, turning: 0, wheels: 0, n: 0, totalPeak: 0 };
    }
  }
  close();
  if (pilot.failure) console.log(`stopped: ${pilot.failure}`);
  return { pilot, legs: reports };
}

describe('training', () => {
  it('names keys that are all on screen, and brings the arm home on one card', () => {
    const { legs } = trainingRun(s, hooks);
    for (const leg of legs) {
      // Every key a step names glows on screen: none dropped in reading "W A S D · Q E" or "Shift + W".
      const named = leg.keys.split(/[\s·+]+/).filter(Boolean);
      expect(legCodes(leg.keys), leg.caption).toHaveLength(named.length);
    }
    // The way home is one card over three moves, and only the first waits for its words to be read.
    const home = legs.filter((l) => l.caption === 'Bring the arm home');
    expect(home).toHaveLength(3);
    expect(home[0].dwell).toBeGreaterThan(3);
    expect(home[1].dwell ?? 0).toBe(0);
    expect(home[2].dwell ?? 0).toBe(0);
  });

  it('shows the physics, then fits panel 1, in about three minutes, without touching anything', () => {
    s.reset();
    // The way a run can leave them (the training itself ends with the thrusters on): it sets its own.
    s.attitude.enabled = false;
    s.rcs.enabled = true;
    const L0 = measureMomentum(mj, model, data).angular;
    const run = trainingRun(s, hooks);
    const { pilot, legs } = fly(run.legs, 400);
    const st = s.mission.stats;
    if (LOG) console.log(`training: ${data.time.toFixed(0)} s; thrusters ${st.rcsImpulse.toFixed(1)} N·s; hardest contact ${st.hardestContact.toFixed(1)} N, fastest ${(st.fastestImpact * 100).toFixed(1)} cm/s`);
    expect(pilot.state).toBe('done');
    expect(s.assembly!.next).toBe(1);
    // Streamlined: the whole of it, reading time included, with the way home shown at 4×.
    const shown = legs.reduce((t, l, i) => t + l.seconds / (run.legs[i]?.fastForward ? 4 : 1), 0);
    if (LOG) console.log(`shown in ${shown.toFixed(0)} s`);
    expect(shown).toBeLessThan(170);
    // The physics comes first, and panel 1 straight after it.
    expect(run.legs[run.physicsSteps].caption).toMatch(/^Move over panel 1/);
    const peak = (caption: string) => legs.find((l) => l.caption === caption)!.peakDeg;
    // With the hold off, lifting the arm tips the spacecraft well over; with it on, lowering it barely does.
    expect(peak('Every push pushes back')).toBeGreaterThan(6);
    expect(peak('Now the wheels hold it')).toBeLessThan(3);
    // What the Momentum panel shows through it. Hold off: the spacecraft turns with as much momentum
    // as the arm's, and the wheels have none. Hold on: the wheels take most of it.
    const at = (caption: string) => legs.find((l) => l.caption === caption)!;
    const lift = at('Every push pushes back');
    expect(lift.arm).toBeGreaterThan(0.5);
    expect(Math.abs(lift.turning - lift.arm)).toBeLessThan(0.02 * lift.arm);
    expect(lift.wheels).toBeLessThan(0.01);
    const lower = at('Now the wheels hold it');
    expect(lower.wheels).toBeGreaterThan(2 * lower.turning);
    // Until a thruster fires, the total stays where it started, at nothing; the stuck valve changes it.
    const sticks = legs.findIndex((l) => l.caption === 'A thruster sticks');
    expect(sticks).toBeGreaterThan(2);
    for (const l of legs.slice(0, sticks)) expect(l.totalPeak).toBeLessThan(1e-6);
    expect(at('A thruster sticks').totalPeak).toBeGreaterThan(0.5);
    // The stuck valve sets it turning, and the thrusters stop it.
    expect(peak('Thrusters on')).toBeGreaterThan(5);
    expect(st.rcsImpulse).toBeGreaterThan(0);
    expect(st.fastestImpact).toBe(0);
    // The thrusters pushed from outside, so momentum changed, but only by what they put in (booked).
    expect(norm(sub(measureMomentum(mj, model, data).angular, L0))).toBeGreaterThan(0.1);
  }, 300_000);

  it('can go on to fit panel 2 as well', () => {
    const { pilot } = fly(paced(panelLegs(s, 1)), 300);
    expect(pilot.state).toBe('done');
    expect(s.assembly!.next).toBe(2);
    expect(s.mission.state).toBe('complete');
    expect(s.mission.stats.fastestImpact).toBe(0);
  }, 300_000);
});
