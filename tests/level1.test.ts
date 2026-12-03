import { afterEach, beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, sub } from '../src/sim/momentum';
import { Session } from '../src/sim/session';
import { LEVEL1 } from '../src/sim/level';
import { weldStretch } from '../src/sim/grapple';
import { Autopilot, panelLegs, toolPose, type Leg } from '../src/sim/autopilot';
import { vadd, vnorm, vsub, type V3 } from '../src/math';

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

// The project doesn't pull in Node's types; this is all the test needs of them.
declare const process: { env: Record<string, string | undefined> };

/** LEVEL1_LOG=1 prints the autopilot's progress, leg by leg. */
const LOG = !!process.env.LEVEL1_LOG;
const deg = (rad: number) => (rad * 180) / Math.PI;
const attitudeDeg = () => deg(vnorm(s.attitude.error(data)));

/** Steps until `done()` (checked every 20 ms) or `seconds` pass. */
function runUntil(done: () => boolean, seconds: number): boolean {
  for (let i = 0; i < seconds * 1000; i++) {
    s.step();
    if (i % 20 === 0 && done()) return true;
  }
  return done();
}

/** Names of the bodies in contact right now. */
function contacts(): string[] {
  const names: string[] = [];
  const list = data.contact;
  for (let i = 0; i < list.size(); i++) {
    const c = list.get(i)!;
    names.push(`${mj.mj_id2name(model, 1, model.geom_bodyid[c.geom1])}|${mj.mj_id2name(model, 1, model.geom_bodyid[c.geom2])}`);
    c.delete();
  }
  list.delete();
  return names;
}

/** Flies `legs` with the autopilot until it finishes or fails, logging leg by leg with LEVEL1_LOG. */
function fly(legs: Leg[], tag = ''): Autopilot {
  const pilot = new Autopilot(s, legs);
  s.pilot = pilot;
  let leg = 0;
  let peak = attitudeDeg();
  let start = data.time;
  let hardest = s.mission.stats.hardestContact;
  const report = () => {
    if (!LOG) return;
    const st = s.mission.stats;
    const joints = s.servicer.armAngles(data).map((x) => Math.round(deg(x)));
    const tool = toolPose(s).pos;
    const off = vnorm(vsub(tool, s.target.pos));
    const touching = contacts();
    console.log(
      `${tag}${String(leg).padStart(2)} ${(legs[leg]?.caption ?? '').slice(0, 52).padEnd(52)} ${(data.time - start).toFixed(1).padStart(5)} s  ` +
        `peak ${peak.toFixed(2)}°  tool (${tool.map((x) => x.toFixed(2))}) off ${(off * 1000).toFixed(0)} mm  joints [${joints}]` +
        `${touching.length ? `  contacts ${touching}` : ''}${st.hardestContact > hardest ? `  HARDEST ${st.hardestContact.toFixed(1)} N ${st.hardestContactWhat}, fastest ${(st.fastestImpact * 100).toFixed(1)} cm/s ${st.fastestImpactWhat}` : ''}`,
    );
    hardest = st.hardestContact;
  };
  runUntil(() => {
    peak = Math.max(peak, attitudeDeg());
    if (pilot.index !== leg) {
      report();
      leg = pilot.index;
      start = data.time;
      peak = attitudeDeg();
    }
    return pilot.state !== 'running';
  }, 600);
  if (pilot.state !== 'done') {
    report();
    if (LOG) console.log(`${tag}stopped: ${pilot.failure}`);
  }
  s.pilot = null;
  return pilot;
}

/** Angular momentum now, less what the orbit and the thrusters put in since reset: constant if the physics adds up. */
function bookedMomentum(): V3 {
  const L = measureMomentum(mj, model, data).angular;
  return sub(sub(L, s.orbit.impulse().angular), s.rcs.impulse(data.time).angular) as V3;
}

describe('level 1: solar panel repair', () => {
  it('starts with two free panels, nothing touching, both bays empty', () => {
    s.reset();
    expect(s.assembly!.count).toBe(2);
    expect(s.assembly!.phase).toBe('assembling');
    measureMomentum(mj, model, data);
    expect(data.ncon).toBe(0);
    for (const k of [1, 2]) expect(data.eq_active[mj.mj_name2id(model, mj.mjtObj.mjOBJ_EQUALITY.value, `latch_panel${k}`)]).toBe(0);
  });

  /**
   * Flies the level start to finish and checks the outcome. In orbit, momentum isn't conserved but
   * balanced: whatever the spacecraft gains or loses has to be the orbital terms' doing.
   */
  function flyLevel(orbit: boolean): void {
    s.setOrbit(orbit);
    s.reset();
    const L0 = bookedMomentum();
    const latchedAt: number[] = [];
    for (let k = 0; k < s.assembly!.count; k++) {
      const pilot = fly(panelLegs(s, k), `[panel ${k + 1}] `);
      expect(pilot.failure, `panel ${k + 1}`).toBe(null);
      expect(pilot.state).toBe('done');
      latchedAt.push(data.time);
    }
    runUntil(() => false, 0.1);

    // Every latch holds its panel where it closed.
    for (const k of [1, 2]) {
      const weld = mj.mj_name2id(model, mj.mjtObj.mjOBJ_EQUALITY.value, `latch_panel${k}`);
      expect(data.eq_active[weld]).toBe(1);
      expect(weldStretch(mj, model, data, weld).position).toBeLessThan(0.001);
    }

    const st = s.mission.stats;
    const drift = norm(sub(bookedMomentum(), L0));
    console.log(
      `${orbit ? 'in orbit' : 'zero-g'}: panels in by ${latchedAt.map((t) => t.toFixed(0)).join(', ')} s; done at ${st.time.toFixed(0)} s; ` +
        `attitude rms ${st.rmsAttitudeDeg.toFixed(2)}° peak ${st.peakAttitudeDeg.toFixed(2)}°; energy ${st.energy.toFixed(0)} J; ` +
        `peak wheel ${(st.peakWheel * 100).toFixed(0)}%; hardest contact ${st.hardestContact.toFixed(1)} N, fastest ${(st.fastestImpact * 100).toFixed(1)} cm/s; score ${s.mission.score()}; ` +
        `angular momentum ${orbit ? `changed ${norm(s.orbit.impulse().angular).toExponential(1)} by the orbit, unaccounted` : 'drift'} ${drift.toExponential(1)} N·m·s`,
    );
    expect(s.mission.state).toBe('complete');
    expect(s.mission.failure).toBe(null);
    expect(st.peakAttitudeDeg).toBeLessThan(10);
    expect(drift).toBeLessThan(1e-5);
  }

  // A few simulated minutes each: half a minute or so here, longer on a CI runner.
  it('can be repaired end to end by the autopilot, conserving momentum, without a hard collision', () => flyLevel(false), 300_000);
  it('can be repaired in orbit too, with every change in momentum accounted for', () => {
    flyLevel(true);
    s.setOrbit(false);
  }, 300_000);
});

describe('level 1: mission rules', () => {
  // The hold and the RCS are the player's switches and a reset leaves them alone, so put them back.
  afterEach(() => {
    s.attitude.enabled = true;
    s.rcs.enabled = false;
    s.mission.mode = 'mission';
    s.reset();
  });

  /** Spins the bus at 6°/s about z, the wheel hold off. */
  function spinBus(): void {
    s.attitude.enabled = false;
    data.qvel[s.servicer.busDof + 5] = 0.1;
  }

  it('flags a tumble without failing the run, and the RCS thrusters bring the bus back, booked', () => {
    s.reset();
    spinBus();
    const L0 = bookedMomentum();
    runUntil(() => false, 5);
    expect(s.mission.tumbling).toBe(true);
    expect(s.mission.state).toBe('running');
    expect(attitudeDeg()).toBeGreaterThan(20);

    // RCS on: the thrusters take the bus, back to the held attitude, then hand back to the wheels.
    s.attitude.enabled = true;
    s.rcs.enabled = true;
    expect(runUntil(() => s.rcs.mode === 'recovering', 0.1)).toBe(true);
    const recovered = runUntil(() => s.rcs.mode === 'standby', 120);
    const st = s.mission.stats;
    console.log(
      `RCS recovery: back in ${st.time.toFixed(0)} s of mission time, ${st.tumbleTime.toFixed(0)} s tumbling; ` +
        `${st.rcsImpulse.toFixed(1)} N·s, ${st.propellant.toFixed(1)} g of propellant; attitude now ${attitudeDeg().toFixed(2)}°; ` +
        `momentum change ${norm(sub(measureMomentum(mj, model, data).angular, L0)).toFixed(2)}, unaccounted ${norm(sub(bookedMomentum(), L0)).toExponential(1)} N·m·s`,
    );
    expect(recovered).toBe(true);
    expect(attitudeDeg()).toBeLessThan(1);
    expect(s.mission.tumbling).toBe(false);
    expect(s.mission.state).toBe('running');
    expect(st.tumbleTime).toBeGreaterThan(5);
    expect(st.rcsImpulse).toBeGreaterThan(0);
    // The thrusters really took the spin out (the spacecraft's momentum changed), and every bit is booked.
    expect(norm(sub(measureMomentum(mj, model, data).angular, L0))).toBeGreaterThan(1);
    expect(norm(sub(bookedMomentum(), L0))).toBeLessThan(1e-5);
  }, 120_000);

  it('unloads full wheels with the thrusters while the wheels keep holding the attitude', () => {
    s.reset();
    // Load the wheels up as a long job would (70% of their speed limit), the bus holding still.
    for (const b of s.servicer.wheelBodies) data.qvel[model.jnt_dofadr[model.body_jntadr[b]]] = 420;
    const L0 = bookedMomentum();
    s.rcs.enabled = true;
    let worst = 0;
    const unloading = runUntil(() => s.rcs.mode === 'unloading', 1);
    const drained = runUntil(() => {
      worst = Math.max(worst, attitudeDeg());
      return s.rcs.mode === 'standby';
    }, 200);
    const fill = Math.max(...s.attitude.wheels.map((w) => w.fill));
    console.log(`RCS unload: wheels down to ${(fill * 100).toFixed(0)}% in ${data.time.toFixed(0)} s, worst attitude ${worst.toFixed(2)}°, ${s.rcs.totalImpulse.toFixed(1)} N·s`);
    expect(unloading).toBe(true);
    expect(drained).toBe(true);
    expect(fill).toBeLessThan(0.2);
    expect(worst).toBeLessThan(2);
    expect(norm(sub(bookedMomentum(), L0))).toBeLessThan(1e-5);
  }, 120_000);

  /**
   * Carries panel 1 to its bay with the autopilot, then drives it straight in at full jog speed, far
   * too fast for the latch, so it hits the bus's side flat.
   */
  function ramPanel1(): void {
    const legs = panelLegs(s, 0);
    const lineUp = legs.findIndex((l) => l.caption.startsWith('Line it up'));
    expect(fly(legs.slice(0, lineUp + 1), '[carry] ').state).toBe('done');
    const start = s.target;
    fly([{ caption: 'ram', keys: '', goal: () => ({ pos: vadd(start.pos, [0, -0.3, 0]), quat: start.quat }), speed: 0.08, timeout: 10 }], '[ram] ');
  }

  it('fails on a hard collision: a held panel driven into the bus', () => {
    s.reset();
    ramPanel1();
    expect(s.mission.state).toBe('failed');
    expect(s.mission.failure).toMatch(/collision/i);
    expect(s.mission.stats.fastestImpact).toBeGreaterThan(s.mission.rules.impactSpeed);
  }, 120_000);

  it('never fails in sandbox mode, but still keeps score', () => {
    s.reset();
    s.mission.mode = 'sandbox';
    ramPanel1();
    expect(s.mission.state).toBe('running');
    expect(s.mission.stats.fastestImpact).toBeGreaterThan(s.mission.rules.impactSpeed);
    expect(s.mission.stats.time).toBeGreaterThan(10);
  }, 120_000);
});
