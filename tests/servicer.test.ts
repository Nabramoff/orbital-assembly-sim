import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, resetToKey, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, relDrift, sub, subtreeAngularMomentum } from '../src/sim/momentum';
import { Servicer } from '../src/sim/servicer';
import { JointScript } from '../src/sim/jointScript';
import { DEMOS } from '../src/sim/demos';
import { quatAngleDeg } from '../src/sim/attitude';

let mj: Mujoco;
let model: MjModel;
let data: MjData;
let sv: Servicer;

beforeAll(async () => {
  mj = await loadMujoco();
  model = loadModel(mj, modelFiles, 'scene.xml');
  data = new mj.MjData(model);
  sv = new Servicer(mj, model);
});

const deg = (rad: number) => (rad * 180) / Math.PI;

/** Bus quaternion (w, x, y, z) right now. */
const busQuat = () => Array.from(data.xquat.slice(4 * sv.bus, 4 * sv.bus + 4) as Float64Array);

/** Plays a demo from the ready pose to the end, sampling the bus and the momentum every 20 steps. */
function runDemo(id: string) {
  resetToKey(mj, model, data, 'ready');
  const L0 = measureMomentum(mj, model, data).angular;
  const q0 = busQuat();
  const start = sv.armTargets(data);
  const demo = DEMOS.find((d) => d.id === id)!;
  const script = new JointScript(start, demo.build(start), data.time);
  const targets = [...start];

  let maxAngle = 0;
  let maxDriftL = 0;
  let maxArmL = 0; // how much angular momentum the arm itself carries (N·m·s)
  let maxContacts = 0;
  let minYaw = 0; // signed rotation of the bus about world z, degrees
  for (let i = 0; script.sample(data.time, targets); i++) {
    sv.setArmTargets(data.ctrl, targets);
    mj.mj_step(model, data);
    if (i % 20 !== 0) continue;
    const m = measureMomentum(mj, model, data);
    maxArmL = Math.max(maxArmL, norm(subtreeAngularMomentum(model, data, sv.armRoot)));
    maxDriftL = Math.max(maxDriftL, norm(sub(m.angular, L0)));
    maxContacts = Math.max(maxContacts, data.ncon);
    const q = busQuat();
    maxAngle = Math.max(maxAngle, quatAngleDeg(q0, 0, q, 0));
    minYaw = Math.min(minYaw, deg(2 * Math.atan2(q[3], q[0])));
  }
  measureMomentum(mj, model, data);
  const armError = Math.max(...sv.armAngles(data).map((q, j) => Math.abs(deg(q - start[j]))));
  return { maxAngle, finalAngle: quatAngleDeg(q0, 0, busQuat(), 0), maxDriftL, maxArmL, maxContacts, minYaw, armError };
}

describe('servicer model', () => {
  it('is a 150 kg bus with a 16.5 kg seven-joint arm and three wheels, plus a free payload, in zero-g at 1 kHz with RK4', () => {
    // qpos: bus 7 + wheels 3 + arm 7 + wing hinge 1 + payload 7; qvel: 6 + 3 + 7 + 1 + 6;
    // actuators: 7 arm servos + 3 wheels + the wing hinge servo
    expect([model.nq, model.nv, model.nu]).toEqual([25, 23, 11]);
    const payload = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, 'payload');
    expect(model.body_mass[payload]).toBeCloseTo(6.35, 9);
    expect(model.body_mass[sv.bus]).toBe(150);
    expect(model.body_subtreemass[sv.armRoot]).toBeCloseTo(16.5, 9);
    expect(Array.from(model.opt.gravity as ArrayLike<number>)).toEqual([0, 0, 0]);
    expect(model.opt.timestep).toBe(0.001);
    expect(model.opt.integrator).toBe(mj.mjtIntegrator.mjINT_RK4.value);
  });

  it('starts at rest in the ready pose with nothing touching', () => {
    resetToKey(mj, model, data, 'ready');
    expect(data.ncon).toBe(0);
    const angles = sv.armAngles(data);
    sv.armTargets(data).forEach((target, j) => expect(angles[j]).toBeCloseTo(target, 12));
  });
});

describe('momentum conservation', () => {
  it('holds total momentum with no input while the bus tumbles and the wheels spin (10 s)', () => {
    resetToKey(mj, model, data, 'tumble');
    const start = measureMomentum(mj, model, data);
    const q0 = busQuat();
    for (let i = 0; i < 10_000; i++) mj.mj_step(model, data);
    const end = measureMomentum(mj, model, data);

    expect(quatAngleDeg(q0, 0, busQuat(), 0)).toBeGreaterThan(5); // the scenario isn't trivial
    expect(relDrift(end.angular, start.angular)).toBeLessThan(1e-12);
    expect(norm(sub(end.linear, start.linear))).toBeLessThan(1e-12);
  });
});

describe('arm–bus coupling with no attitude control', () => {
  it('sweeping the shoulder 90° turns the bus the other way, then back, with momentum unchanged', () => {
    const r = runDemo('sweep');
    expect(r.maxAngle).toBeGreaterThan(20); // visibly rotates the bus
    expect(r.minYaw).toBeLessThan(-20); // arm turns +z, so the bus turns −z
    expect(r.finalAngle).toBeLessThan(0.5); // a single-joint move undoes itself
    expect(r.maxArmL).toBeGreaterThan(0.5); // the arm carries real momentum (N·m·s)...
    expect(r.maxDriftL).toBeLessThan(1e-6); // ...yet the total doesn't move (N·m·s)
    expect(r.maxContacts).toBe(0);
    expect(r.armError).toBeLessThan(0.5);
  });

  it('a closed loop of arm motions leaves the bus rotated, though the arm ends where it began', () => {
    const r = runDemo('loop');
    expect(r.armError).toBeLessThan(0.5);
    expect(r.finalAngle).toBeGreaterThan(10); // non-holonomic: no net momentum, net rotation
    expect(r.maxDriftL).toBeLessThan(1e-6);
    expect(r.maxContacts).toBe(0);
  });
});
