import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, refreshKinematics, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, sub } from '../src/sim/momentum';
import { Session, type Pose } from '../src/sim/session';
import { mat3ToQuat, qangle, qexp, qmul, qrotate, readV3, vadd, vnorm, vscale, vsub, type Quat } from '../src/math';
import { GRIPS } from '../src/sim/grapple';

let mj: Mujoco;
let model: MjModel;
let data: MjData;
let s: Session;

/** The tool square on a handle, facing it, with the bar across the fingers (along the tool's y). */
const SQUARE: Quat = GRIPS[0];
/** Facing the handle but rolled a quarter turn: the bar lies along the fingers, not across them. */
const ALONG: Quat = [0, 1, 0, 0];
const deg = (rad: number) => (rad * 180) / Math.PI;

beforeAll(async () => {
  mj = await loadMujoco();
  model = loadModel(mj, modelFiles, 'scene.xml');
  data = new mj.MjData(model);
  s = new Session(mj, model, data);
});

/** Steps `seconds` of sim time; if given, `target()` sets the tool target before every step. */
function run(seconds: number, target?: () => Pose) {
  const steps = Math.round(seconds / model.opt.timestep);
  for (let i = 0; i < steps; i++) {
    if (target) s.target = target();
    s.step();
  }
}

/** Grapple pin pose in the world. */
function pin(): Pose {
  refreshKinematics(mj, model, data);
  const id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE.value, 'grapple');
  return { pos: readV3(data.site_xpos, 3 * id), quat: mat3ToQuat(data.site_xmat, 9 * id) };
}

const angularMomentum = () => measureMomentum(mj, model, data).angular;

describe('end-effector control on a free-floating base', () => {
  it('brings the tool onto a target pose 25 cm and 20° away, in inertial space', () => {
    s.reset();
    const L0 = angularMomentum();
    const start = s.toolPose();
    const goal = { pos: vadd(start.pos, [0.15, -0.12, -0.15]), quat: qmul(qexp([0.2, -0.25, 0.1]), start.quat) };
    run(8, () => goal);
    const end = s.toolPose();
    expect(vnorm(vsub(end.pos, goal.pos))).toBeLessThan(0.002); // m
    expect(deg(qangle(end.quat, goal.quat))).toBeLessThan(0.5);
    expect(norm(sub(angularMomentum(), L0))).toBeLessThan(1e-6);
  });

  it('follows a jog: 5 cm/s for 2 s moves the target and the tool 10 cm', () => {
    s.reset();
    const start = s.toolPose();
    s.jog = { linear: [0, 0.05, 0], angular: [0, 0, 0] };
    run(2);
    s.jog = { linear: [0, 0, 0], angular: [0, 0, 0] };
    expect(vnorm(vsub(s.target.pos, vadd(start.pos, [0, 0.1, 0])))).toBeLessThan(1e-9);
    run(2);
    expect(vnorm(vsub(s.toolPose().pos, s.target.pos))).toBeLessThan(0.002);
  });

  it('stays inside the joint limits when asked for an unreachable target', () => {
    s.reset();
    const start = s.toolPose();
    run(6, () => ({ pos: vadd(start.pos, [3, 0, 0]), quat: start.quat }));
    const angles = s.servicer.armAngles(data);
    s.servicer.armRange.forEach(([lo, hi], j) => {
      expect(angles[j]).toBeGreaterThan(lo);
      expect(angles[j]).toBeLessThan(hi);
    });
  });

  it('takes over smoothly when a scripted move ends', () => {
    s.reset();
    s.play('sweep');
    run(42.2); // the sweep takes 42 s
    expect(s.script).toBe(null);
    const handoff = s.toolPose();
    run(1);
    expect(vnorm(vsub(s.toolPose().pos, handoff.pos))).toBeLessThan(0.005);
  });
});

describe('latching end effector', () => {
  it('refuses to capture from outside the envelope', () => {
    s.reset();
    expect(s.grab()).toBe('not-ready');
    expect(s.grapple.state).toBe('open');
  });

  /**
   * Flies the tool along the payload's pin axis at `quat` (relative to the pin), from 15 cm out, closing
   * at 2 cm/s and pressing grab every 25 ms; returns the first answer that isn't 'not-ready', or
   * 'not-ready' once the grab point has reached the bar.
   */
  function closeAndGrab(quat: Quat): string {
    let standoff = 0.15;
    const approach = () => {
      const p = pin();
      return { pos: vadd(p.pos, vscale(qrotate(p.quat, [0, 0, 1]), standoff)), quat: qmul(p.quat, quat) };
    };
    run(6, approach); // line up at the standoff
    let result = 'not-ready';
    for (let k = 0; k < 400 && result === 'not-ready' && standoff > 0; k++) {
      standoff = Math.max(0, standoff - 0.02 * 0.025);
      run(0.025, approach);
      result = s.grab();
    }
    return result;
  }

  it('refuses a bar that lies along the fingers, or a tool tilted off the handle, however close', () => {
    s.reset();
    expect(closeAndGrab(ALONG)).toBe('not-ready');
    expect(s.grapple.state).toBe('open');
    s.reset();
    expect(closeAndGrab(qmul(SQUARE, qexp([0, (15 * Math.PI) / 180, 0])))).toBe('not-ready'); // tilted 15° about the bar
    expect(s.grapple.state).toBe('open');
  });

  it('captures the floating payload, draws it in, latches, carries it and lets it go, conserving momentum', () => {
    s.reset();
    const L0 = angularMomentum();

    // Square on the handle, closing along the pin's axis at 2 cm/s from 15 cm out: it takes the bar within 2 cm.
    expect(closeAndGrab(SQUARE)).toBe('drawing');
    refreshKinematics(mj, model, data);
    expect(s.grapple.approach(data)!.distance).toBeLessThan(0.021);

    // The arm draws the bar onto the grab point, between the fingers, then the weld closes. The session holds the tool there.
    run(4);
    expect(s.grapple.state).toBe('latched');
    refreshKinematics(mj, model, data);
    const seated = s.grapple.weldError(data);
    expect(seated.position).toBeLessThan(0.0005);
    expect(seated.angle).toBeLessThan(0.005);
    measureMomentum(mj, model, data);
    expect(data.ncon).toBe(0); // the bar sits between the fingers, clear of the palm

    // Carry it 20 cm sideways: it stays seated.
    const hold = s.toolPose();
    run(5, () => ({ pos: vadd(hold.pos, [0, 0.2, 0]), quat: hold.quat }));
    refreshKinematics(mj, model, data);
    expect(s.grapple.weldError(data).position).toBeLessThan(0.001);
    expect(vnorm(vsub(pin().pos, s.toolPose().pos))).toBeLessThan(0.003); // the bar on the grab point

    // Let go and back off: the payload floats free.
    expect(s.grab()).toBe('released');
    run(6, () => ({ pos: vadd(hold.pos, [-0.15, 0.2, 0.15]), quat: hold.quat })); // ~5 s at the profile's pace
    expect(vnorm(vsub(pin().pos, s.toolPose().pos))).toBeGreaterThan(0.1);

    expect(norm(sub(angularMomentum(), L0))).toBeLessThan(1e-6);
  });
});
