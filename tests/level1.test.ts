import { afterEach, beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, refreshKinematics, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, sub } from '../src/sim/momentum';
import { Session, type Pose } from '../src/sim/session';
import { LEVEL1_WING } from '../src/sim/level';
import { weldStretch } from '../src/sim/grapple';
import { mat3ToQuat, qmul, qrotate, readV3, vadd, vnorm, vscale, vsub, type Quat, type V3 } from '../src/math';

let mj: Mujoco;
let model: MjModel;
let data: MjData;
let s: Session;

beforeAll(async () => {
  mj = await loadMujoco();
  model = loadModel(mj, modelFiles, 'level1.xml');
  data = new mj.MjData(model);
  s = new Session(mj, model, data, { wing: LEVEL1_WING });
});

// The project doesn't pull in Node's types; this is all the test needs of them.
declare const process: { env: Record<string, string | undefined> };

/** LEVEL1_LOG=1 prints the autopilot's progress, leg by leg. */
const LOG = !!process.env.LEVEL1_LOG;
const deg = (rad: number) => (rad * 180) / Math.PI;
const attitudeDeg = () => deg(vnorm(s.attitude.error(data)));

/** Worst attitude error seen, overall and on the current leg (°). */
let worstAttitude = 0;
let legWorst = 0;
let lastHardest = 0;
const energy = { arm: 0, wheels: 0, hinge: 0 };

/** Steps until `done()` or `seconds` pass, steering with `target()` if given. */
function runUntil(done: () => boolean, seconds: number, target?: () => Pose): boolean {
  for (let i = 0; i < seconds * 1000; i++) {
    if (target && s.armFree) s.target = target();
    s.step();
    if (LOG && i % 4 === 0) {
      const f = data.actuator_force;
      const v = data.actuator_velocity;
      for (const a of s.servicer.armActuators) energy.arm += Math.abs(f[a] * v[a]) * 0.004;
      for (const a of s.servicer.wheelActuators) energy.wheels += Math.abs(f[a] * v[a]) * 0.004;
      energy.hinge += Math.abs(f[model.nu - 1] * v[model.nu - 1]) * 0.004;
    }
    if (i % 20 === 0) {
      const a = attitudeDeg();
      worstAttitude = Math.max(worstAttitude, a);
      legWorst = Math.max(legWorst, a);
      if (done()) return true;
    }
  }
  return done();
}

function sitePose(site: number): Pose {
  refreshKinematics(mj, model, data);
  return { pos: readV3(data.site_xpos, 3 * site), quat: mat3ToQuat(data.site_xmat, 9 * site) };
}

function log(label: string): void {
  if (!LOG) return;
  const joints = s.servicer.armAngles(data).map((x) => Math.round(deg(x)));
  const names: string[] = [];
  const contacts = data.contact;
  for (let i = 0; i < contacts.size(); i++) {
    const c = contacts.get(i)!;
    names.push(`${mj.mj_id2name(model, 1, model.geom_bodyid[c.geom1])}|${mj.mj_id2name(model, 1, model.geom_bodyid[c.geom2])}`);
    c.delete();
  }
  contacts.delete();
  const err = vnorm(vsub(s.toolPose().pos, s.target.pos));
  const st = s.mission.stats;
  const hit = st.hardestContact > lastHardest ? `  HARDEST ${st.hardestContact.toFixed(1)} N ${st.hardestContactWhat}` : '';
  lastHardest = st.hardestContact;
  console.log(
    `${label.padEnd(28)} t=${data.time.toFixed(1).padStart(6)}  leg peak ${legWorst.toFixed(1)}°  tool off ${(err * 1000).toFixed(0)} mm  energy arm ${energy.arm.toFixed(0)} wheels ${energy.wheels.toFixed(0)} hinge ${energy.hinge.toFixed(0)} J  joints [${joints}]${names.length ? `  contacts ${names}` : ''}${hit}`,
  );
  legWorst = attitudeDeg();
}

/**
 * Flies the tool to `to()` like a player holding a jog key: the target slides there from where the
 * tool is now at `speed` (m/s), and the arm follows. Done when the tool is within 1 cm, or `until()`.
 */
function moveTo(label: string, to: () => Pose, speed = 0.05, until?: () => boolean, seconds = 90): boolean {
  const from = s.toolPose().pos;
  const t0 = data.time;
  const carrot = (): Pose => {
    const goal = to();
    const d = vsub(goal.pos, from);
    const length = vnorm(d);
    const f = length > 1e-9 ? Math.min(1, (speed * (data.time - t0)) / length) : 1;
    return { pos: vadd(from, vscale(d, f)), quat: goal.quat };
  };
  const ok = runUntil(until ?? (() => vnorm(vsub(s.toolPose().pos, to().pos)) < 0.01), seconds, carrot);
  log(`${label}${ok ? '' : ' (missed)'}`);
  return ok;
}

/** Holds still while the wheels bring the bus back to its attitude. */
function settle(): void {
  const here = s.target;
  runUntil(() => attitudeDeg() < 0.5, 20, () => here);
}

const fixed = (pos: V3, quat: Quat) => (): Pose => ({ pos, quat });

/**
 * Each panel's route, planned like an operator would: where to pass on the way to its pin
 * (`approachVia`), how high to lift it clear (`liftTo`, or `liftBy` above the pin), where to pass
 * carrying it (`carryVia`), and how far out in front of the wing (+x) to line it up before sliding it
 * in edge-on (`stage`). The IK only follows the tool; it doesn't plan around the bus or its own joint
 * limits, so the routes keep the arm swinging round the front of the bus.
 */
interface Route {
  approachVia: V3[];
  liftTo?: number;
  liftBy?: number;
  carryVia: V3[];
  stage: number;
}
const ROUTES: Route[] = [
  { approachVia: [], liftBy: 0.2, carryVia: [], stage: 0.65 },
  { approachVia: [], liftBy: 0.2, carryVia: [[0.95, 0, 0.5]], stage: 0.65 },
  { approachVia: [], liftBy: 0.15, carryVia: [[0.85, -0.6, 0.9]], stage: 0.7 },
  { approachVia: [[0.25, -0.8, 1.1]], liftTo: 1.1, carryVia: [[0.25, -0.8, 1.1], [0.8, -0.3, 1.15]], stage: 0.4 },
];

/**
 * Grabs the panel the wing wants next: lines the tool up 15 cm out along the pin's axis, already at the
 * keyed roll, closes in at 2 cm/s until the capture envelope lets it grab, then waits for the latch.
 */
function grabNext(p = ''): void {
  const target = s.grapple.targets[s.wing!.nextTarget];
  let standoff = 0.15;
  const approach = (): Pose => {
    const pin = sitePose(target.fixture);
    return { pos: vadd(pin.pos, vscale(qrotate(pin.quat, [0, 0, 1]), standoff)), quat: qmul(pin.quat, target.key!) };
  };
  moveTo(`${p} line up`, approach);
  settle();
  let grabbed = false;
  for (let i = 0; i < 600 && !grabbed; i++) {
    standoff = Math.max(0, standoff - 0.02 * 0.025);
    runUntil(() => false, 0.025, approach);
    grabbed = s.grab() === 'drawing';
  }
  log(`${p} grab${grabbed ? '' : ' (missed)'}`);
  expect(grabbed, `grab ${target.name}`).toBe(true);
  expect(runUntil(() => s.grapple.state === 'latched', 15), `grip ${target.name}`).toBe(true);
  log(`${p} gripped`);
}

/**
 * Flies the whole level like a careful player: for each panel in order, approach its pin along its
 * axis, grab it, lift it clear, carry it round to a point out in front of its slot, then slide it in
 * edge-on, in its own plane, until the latch takes it; back off and go home. Pauses at each waypoint
 * for the bus to settle. Then waits out the stow and the deploy.
 */
function assembleWing(): { latchedAt: number[] } {
  const wing = s.wing!;
  const latchedAt: number[] = [];
  // Home: in front of the bus, above the ready pose.
  const ready = s.toolPose();
  const home: Pose = { pos: vadd(ready.pos, [0, 0, 0.35]), quat: ready.quat };
  for (let k = 0; k < wing.count; k++) {
    const route = ROUTES[k];
    const p = `[panel ${k + 1}]`;
    moveTo(`${p} home`, () => home);
    settle();
    for (const via of route.approachVia) {
      moveTo(`${p} approach via`, fixed(via, home.quat));
      settle();
    }

    // 1. Approach the pin along its axis and grab it.
    grabNext(p);

    // 2. Lift it clear and carry it round, turning it upright as in the wing on the way.
    const seat = (offset: V3) => (): Pose => {
      refreshKinematics(mj, model, data);
      const pose = wing.seatTarget(data, s.servicer.toolSite);
      return { pos: vadd(pose.pos, offset), quat: pose.quat };
    };
    const grip = s.toolPose();
    const liftZ = route.liftTo ?? grip.pos[2] + route.liftBy!;
    moveTo(`${p} lift`, fixed([grip.pos[0], grip.pos[1], liftZ], grip.quat));
    for (const via of route.carryVia) {
      moveTo(`${p} carry via`, () => ({ pos: via, quat: seat([0, 0, 0])().quat }));
      settle();
    }
    // Over the staging point out in front of the slot, then down level with it.
    const stage = seat([route.stage, 0, 0.01]);
    const overZ = Math.max(s.toolPose().pos[2], stage().pos[2]);
    moveTo(`${p} over the stage`, () => {
      const at = stage();
      return { pos: [at.pos[0], at.pos[1], overZ], quat: at.quat };
    });
    moveTo(`${p} staged`, stage);
    settle();

    // 3. Slide it in edge-on until the latch draws it in and closes.
    const latched = moveTo(`${p} slid in`, seat([0.01, 0, 0.01]), 0.03, () => wing.next > k, 60);
    expect(latched, `latch panel ${k + 1}`).toBe(true);
    latchedAt.push(data.time);

    // 4. Back off: up off the pin, out in front of the wing, then up level with home so the wrist
    //    clears the bus's top edge on the way back. Unless that was the last panel (the arm stows).
    if (k < wing.count - 1) {
      const here = s.toolPose();
      const out = vadd(here.pos, [0.4, 0, 0.12]);
      moveTo(`${p} off the pin`, fixed(vadd(here.pos, [0, 0, 0.12]), here.quat));
      moveTo(`${p} backed off`, fixed(out, here.quat));
      moveTo(`${p} climbed`, fixed([out[0], out[1], Math.max(out[2], home.pos[2])], here.quat));
    }
  }
  return { latchedAt };
}

describe('level 1: solar wing assembly', () => {
  it('starts with four free panels, nothing touching, the wing folded and empty', () => {
    expect(s.wing!.count).toBe(4);
    expect(s.wing!.phase).toBe('assembling');
    measureMomentum(mj, model, data);
    expect(data.ncon).toBe(0);
  });

  /**
   * Flies the level start to finish and checks the outcome. In orbit, momentum isn't conserved but
   * balanced: whatever the spacecraft gains or loses has to be the orbital terms' doing.
   */
  function flyLevel(orbit: boolean): void {
    s.setOrbit(orbit);
    s.reset();
    worstAttitude = 0;
    const L0 = measureMomentum(mj, model, data).angular;
    const { latchedAt } = assembleWing();

    // Every latch holds its panel where it closed.
    for (let k = 1; k <= 4; k++) {
      const weld = mj.mj_name2id(model, mj.mjtObj.mjOBJ_EQUALITY.value, `latch_seg${k}`);
      expect(data.eq_active[weld]).toBe(1);
      expect(weldStretch(mj, model, data, weld).position).toBeLessThan(0.001);
    }

    // The arm stows itself, then the hinge swings the wing out.
    expect(s.wing!.phase === 'stowing' || s.wing!.phase === 'deploying').toBe(true);
    legWorst = attitudeDeg();
    expect(runUntil(() => s.wing!.phase === 'deploying', 60)).toBe(true);
    log('stowed');
    expect(runUntil(() => s.wing!.phase === 'deployed', 60)).toBe(true);
    log('deployed');
    const hinge = model.jnt_qposadr[mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT.value, 'wing_hinge')];
    expect(deg(data.qpos[hinge])).toBeCloseTo(-90, 0);
    runUntil(() => s.mission.state !== 'running', 1);

    const st = s.mission.stats;
    const drift = norm(sub(sub(measureMomentum(mj, model, data).angular, L0), s.orbit.impulse().angular));
    console.log(
      `${orbit ? 'in orbit' : 'zero-g'}: latched at ${latchedAt.map((t) => t.toFixed(0)).join(', ')} s; done at ${st.time.toFixed(0)} s; ` +
        `attitude rms ${st.rmsAttitudeDeg.toFixed(2)}° peak ${st.peakAttitudeDeg.toFixed(2)}° (seen ${worstAttitude.toFixed(2)}°); ` +
        `energy ${st.energy.toFixed(0)} J; peak wheel ${(st.peakWheel * 100).toFixed(0)}%; hardest contact ${st.hardestContact.toFixed(1)} N (${st.hardestContactWhat}); score ${s.mission.score()}; ` +
        `angular momentum ${orbit ? `changed ${norm(s.orbit.impulse().angular).toExponential(1)} by the orbit, unaccounted` : 'drift'} ${drift.toExponential(1)} N·m·s` +
        `${s.mission.failure ? `; ${s.mission.failure}` : ''}`,
    );
    expect(s.mission.state).toBe('complete');
    expect(s.mission.failure).toBe(null);
    expect(st.peakAttitudeDeg).toBeLessThan(10);
    expect(drift).toBeLessThan(1e-5);
  }

  // Nine simulated minutes each: about half a minute here, longer on a CI runner.
  it('can be assembled and deployed end to end, conserving momentum, without a hard collision', () => flyLevel(false), 300_000);
  it('can be assembled in orbit too, with every change in momentum accounted for', () => {
    flyLevel(true);
    s.setOrbit(false);
  }, 300_000);
});

describe('level 1: mission rules', () => {
  // The hold is the player's toggle and a reset leaves it alone, so put things back between tests.
  afterEach(() => {
    s.attitude.enabled = true;
    s.mission.mode = 'mission';
  });

  /** Spins the bus at 6°/s with the attitude hold off. */
  function spinBus(): void {
    s.attitude.enabled = false;
    data.qvel[s.servicer.busDof + 5] = 0.1;
  }

  it('fails once the attitude has been more than 10° off for 3 s', () => {
    s.reset();
    spinBus();
    let countdown: number | null = null;
    runUntil(() => (countdown = s.mission.abortCountdown) !== null, 5);
    expect(countdown).toBeGreaterThan(2.9);
    expect(s.mission.state).toBe('running');
    expect(runUntil(() => s.mission.state === 'failed', 4)).toBe(true);
    expect(s.mission.failure).toMatch(/attitude/i);
    expect(attitudeDeg()).toBeGreaterThan(25);
  });

  it('fails on a hard collision: a held panel driven into the bus', () => {
    s.reset();
    grabNext();
    expect(s.mission.state).toBe('running');
    const here = s.toolPose();
    moveTo('up', fixed([here.pos[0], 0.2, here.pos[2] + 0.2], here.quat), 0.08);
    const now = s.toolPose();
    runUntil(() => s.mission.state === 'failed', 25, fixed([0.2, now.pos[1], now.pos[2]], now.quat));
    expect(s.mission.failure).toMatch(/collision/i);
    expect(s.mission.stats.hardestContact).toBeGreaterThan(s.mission.rules.collisionForce);
  });

  it('never fails in sandbox mode, but still keeps score', () => {
    s.reset();
    s.mission.mode = 'sandbox';
    spinBus();
    runUntil(() => false, 8);
    expect(s.mission.state).toBe('running');
    expect(s.mission.stats.peakAttitudeDeg).toBeGreaterThan(40);
  });
});
