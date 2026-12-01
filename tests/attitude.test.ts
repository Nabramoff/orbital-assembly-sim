import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, sub, subtreeAngularMomentum } from '../src/sim/momentum';
import { Session } from '../src/sim/session';
import { DEFAULT_ATTITUDE } from '../src/control/attitude';
import { qexp, qmul, vnorm, vdot, type V3 } from '../src/math';

let mj: Mujoco;
let model: MjModel;
let data: MjData;
let s: Session;

beforeAll(async () => {
  mj = await loadMujoco();
  model = loadModel(mj, modelFiles, 'scene.xml');
  data = new mj.MjData(model);
  s = new Session(mj, model, data);
});

const deg = (rad: number) => (rad * 180) / Math.PI;
const attitudeError = () => deg(vnorm(s.attitude.error(data)));

/** Runs `seconds`, calling `each(t)` before every step; returns the largest attitude error seen (°). */
function run(seconds: number, each?: (t: number) => void): number {
  let worst = 0;
  for (let i = 0; i < seconds * 1000; i++) {
    each?.(i / 1000);
    s.step();
    if (i % 10 === 0) worst = Math.max(worst, attitudeError());
  }
  return worst;
}

function wheelMomentum(): number {
  measureMomentum(mj, model, data);
  return norm(s.servicer.wheelBodies.map((b) => subtreeAngularMomentum(model, data, b)).reduce((a, l) => [a[0] + l[0], a[1] + l[1], a[2] + l[2]]));
}

describe('reaction-wheel attitude hold', () => {
  it('keeps the bus within 2.5° through the shoulder sweep that turns a free bus 25°', () => {
    s.reset();
    s.attitude.enabled = false;
    s.play('sweep');
    expect(run(45)).toBeGreaterThan(20);

    s.reset();
    s.attitude.enabled = true;
    const L0 = measureMomentum(mj, model, data).angular;
    s.play('sweep');
    let wheels = 0;
    const worst = run(55, (t) => {
      if (Math.round(t * 1000) % 500 === 0) wheels = Math.max(wheels, wheelMomentum());
    });
    expect(worst).toBeLessThan(2.5);
    expect(attitudeError()).toBeLessThan(0.2);
    expect(wheels).toBeGreaterThan(0.5); // the wheels took the arm's momentum instead of the bus (N·m·s)
    expect(norm(sub(measureMomentum(mj, model, data).angular, L0))).toBeLessThan(1e-6);
  });

  it('keeps a 30 cm teleop move within 2.5°, where a free bus turns 8° or more', () => {
    const jogOutAndBack = (t: number) => {
      s.jog = { linear: t < 3.75 ? [0, 0.08, 0] : t > 15 && t < 18.75 ? [0, -0.08, 0] : [0, 0, 0], angular: [0, 0, 0] };
    };
    s.reset();
    s.attitude.enabled = false;
    expect(run(30, jogOutAndBack)).toBeGreaterThan(8);
    s.reset();
    s.attitude.enabled = true;
    expect(run(30, jogOutAndBack)).toBeLessThan(2.5);
    s.jog = { linear: [0, 0, 0], angular: [0, 0, 0] };
  });

  it('brings the bus back from a 10° error without overshooting', () => {
    s.reset();
    s.attitude.enabled = true;
    const axis: V3 = [0.3, -0.5, 0.81];
    const n = vnorm(axis);
    s.attitude.reference = qmul(s.attitude.reference, qexp(axis.map((a) => (a / n) * ((10 * Math.PI) / 180)) as V3));
    const initial = s.attitude.error(data);
    let crossed = 0;
    run(40, () => {
      crossed = Math.min(crossed, vdot(s.attitude.error(data), initial) / vnorm(initial));
    });
    expect(attitudeError()).toBeLessThan(0.05);
    expect(deg(-crossed)).toBeLessThan(0.1); // never swings past the reference by more than 0.1°
  });

  it('never asks a wheel for more than its torque, or to spin past its speed limit', () => {
    s.reset();
    s.attitude.enabled = true;
    // A 90° error makes the controller want far more than the wheels can give.
    s.attitude.reference = qmul(s.attitude.reference, qexp([Math.PI / 2, 0, 0]));
    // And start the x wheel right at its speed limit, spinning the way the correction would push it.
    s.step();
    const xWheel = s.servicer.wheelActuators[0];
    const xDof = model.jnt_dofadr[model.body_jntadr[s.servicer.wheelBodies[0]]];
    const push = Math.sign(data.ctrl[xWheel]) || 1;
    data.qvel[xDof] = push * DEFAULT_ATTITUDE.maxSpeed;
    let fastest = 0;
    run(5, () => {
      for (const a of s.servicer.wheelActuators) expect(Math.abs(data.ctrl[a])).toBeLessThanOrEqual(DEFAULT_ATTITUDE.maxTorque + 1e-12);
      fastest = Math.max(fastest, Math.abs(data.qvel[xDof]));
    });
    expect(s.attitude.wheels[0].speedLimited).toBe(true);
    expect(fastest).toBeLessThan(DEFAULT_ATTITUDE.maxSpeed * 1.001);
  });

  it('leaves the wheels idle when switched off', () => {
    s.reset();
    s.attitude.enabled = false;
    s.attitude.reference = qmul(s.attitude.reference, qexp([0.3, 0, 0]));
    run(0.1);
    for (const a of s.servicer.wheelActuators) expect(data.ctrl[a]).toBe(0);
  });
});
