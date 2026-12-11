import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, sub } from '../src/sim/momentum';
import { Session } from '../src/sim/session';
import { LEVEL1 } from '../src/sim/level';
import { Autopilot, panelLegs, type Leg } from '../src/sim/autopilot';
import { paced, trainingLegs, type TrainingHooks } from '../src/tutor/training';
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
}

/** Flies `legs` to the end (or a failure), with each leg's length and the worst attitude during it. */
function fly(legs: Leg[], limit: number): { pilot: Autopilot; legs: LegReport[] } {
  const pilot = new Autopilot(s, legs);
  s.pilot = pilot;
  const reports: LegReport[] = [];
  let leg = 0;
  let start = data.time;
  let peak = 0;
  const close = () => {
    reports.push({ caption: legs[leg]?.caption ?? '', seconds: data.time - start, peakDeg: peak });
    if (LOG)
      console.log(
        `${String(leg).padStart(2)} ${(legs[leg]?.caption ?? '').padEnd(34)} ${(data.time - start).toFixed(1).padStart(5)} s  peak ${peak.toFixed(2).padStart(6)}°  ` +
          `rcs ${s.rcs.mode.padEnd(10)} hardest ${s.mission.stats.hardestContact.toFixed(1)} N, fastest ${(s.mission.stats.fastestImpact * 100).toFixed(1)} cm/s`,
      );
  };
  for (let i = 0; i < limit * 1000 && pilot.state === 'running'; i++) {
    s.step();
    if (i % 20) continue;
    peak = Math.max(peak, attitudeDeg());
    if (pilot.index !== leg) {
      close();
      leg = pilot.index;
      start = data.time;
      peak = attitudeDeg();
    }
  }
  close();
  if (pilot.failure) console.log(`stopped: ${pilot.failure}`);
  return { pilot, legs: reports };
}

describe('training', () => {
  it('shows the physics, then fits panel 1, without touching anything', () => {
    s.reset();
    // The way a run can leave them (the training itself ends with the thrusters on): it sets its own.
    s.attitude.enabled = false;
    s.rcs.enabled = true;
    const L0 = measureMomentum(mj, model, data).angular;
    const { pilot, legs } = fly(trainingLegs(s, hooks), 400);
    const st = s.mission.stats;
    if (LOG) console.log(`training: ${data.time.toFixed(0)} s; thrusters ${st.rcsImpulse.toFixed(1)} N·s; hardest contact ${st.hardestContact.toFixed(1)} N, fastest ${(st.fastestImpact * 100).toFixed(1)} cm/s`);
    expect(pilot.state).toBe('done');
    expect(s.assembly!.next).toBe(1);
    const peak = (caption: string) => legs.find((l) => l.caption === caption)!.peakDeg;
    // With the hold off, lifting the arm tips the spacecraft well over; with it on, lowering it barely does.
    expect(peak('Every push pushes back')).toBeGreaterThan(6);
    expect(peak('Now the wheels hold it')).toBeLessThan(3);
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
