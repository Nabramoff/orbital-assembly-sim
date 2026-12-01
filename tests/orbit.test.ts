import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, type ModelFiles, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum } from '../src/sim/momentum';
import { Session } from '../src/sim/session';
import {
  EARTH,
  LEO_400,
  OrbitalCoupling,
  clohessyWiltshire,
  enckeRelativeAccel,
  fromLvlh,
  gravityGradientTorque,
  j2Accel,
  orbitRadius,
  pointMassAccel,
  propagateRk4,
  tidalAccel,
  toLvlh,
} from '../src/sim/orbit';
import { vadd, vcross, vdot, vnorm, vscale, vsub, type V3 } from '../src/math';

const fixtures: ModelFiles = Object.fromEntries(
  Object.entries(import.meta.glob<string>('./fixtures/*.xml', { query: '?raw', import: 'default', eager: true })).map(([path, text]) => [
    path.replace('./fixtures/', ''),
    text,
  ]),
);

let mj: Mujoco;
beforeAll(async () => {
  mj = await loadMujoco();
});

const rel = (a: V3, b: V3) => vnorm(vsub(a, b)) / vnorm(b);
const unit = (v: V3): V3 => vscale(v, 1 / vnorm(v));
/** A chief somewhere on a 400 km orbit, not along any axis. */
const R: V3 = vscale(unit([0.31, -0.52, 0.79]), orbitRadius(LEO_400));

describe("orbital terms (ported from mjorbit)", () => {
  it("Encke's formula matches the literal difference where that's accurate, and the linear tidal field up close", () => {
    // 20 km apart the literal difference of two gravity vectors still has ~13 good digits.
    const far: V3 = [12, -20, 5];
    const literal = vsub(pointMassAccel(vadd(R, far)), pointMassAccel(R));
    expect(rel(enckeRelativeAccel(far, R), literal)).toBeLessThan(1e-11);

    // A metre and a millimetre apart, the literal difference has lost 7 and 10 digits; Encke hasn't.
    // The linear (Clohessy–Wiltshire) field differs from the exact one by about |ρ|/|R|.
    for (const rho of [[1e-3, 0.5e-3, -0.7e-3], [1e-6, -2e-6, 0.5e-6]] as V3[]) {
      const ratio = vnorm(rho) / vnorm(R);
      expect(rel(enckeRelativeAccel(rho, R), tidalAccel(rho, R))).toBeLessThan(5 * ratio);
    }
  });

  it('J2 is the gradient of its potential, about any spin axis', () => {
    const potential = (r: V3, pole: V3) => {
      const d = vnorm(r);
      const s = vdot(r, pole) / d;
      return (-EARTH.gm * EARTH.j2 * EARTH.radius ** 2 * (3 * s * s - 1)) / (2 * d ** 3);
    };
    const gradient = (r: V3, pole: V3): V3 => {
      const h = 1e-3; // km
      return [0, 1, 2].map((i) => {
        const e: V3 = [0, 0, 0];
        e[i] = h;
        return (potential(vadd(r, e), pole) - potential(vsub(r, e), pole)) / (2 * h);
      }) as V3;
    };
    for (const pole of [[0, 0, 1], unit([0.3, -0.5, 0.8])] as V3[]) {
      expect(rel(j2Accel(R, pole), gradient(R, pole))).toBeLessThan(1e-7);
    }
  });

  it('keeps the chief on a circular orbit for a whole revolution (RK4, 1 s steps)', () => {
    const r = orbitRadius(LEO_400);
    let state = { R: [0, 0, r] as V3, V: [Math.sqrt(EARTH.gm / r), 0, 0] as V3 };
    const energy = (s: typeof state) => vdot(s.V, s.V) / 2 - EARTH.gm / vnorm(s.R);
    const e0 = energy(state);
    const period = 2 * Math.PI * Math.sqrt(r ** 3 / EARTH.gm);
    const steps = Math.round(period);
    let worst = 0;
    for (let i = 0; i < steps; i++) {
      state = propagateRk4(state.R, state.V, period / steps, false, [0, 0, 1]);
      worst = Math.max(worst, Math.abs(vnorm(state.R) - r));
    }
    expect(worst).toBeLessThan(1e-6); // km: a millimetre
    expect(vnorm(vsub(state.R, [0, 0, r]))).toBeLessThan(1e-6);
    expect(Math.abs(energy(state) - e0) / Math.abs(e0)).toBeLessThan(1e-12);
  });

  it('turns gravity varying across a body into the gravity-gradient torque', () => {
    // A dumbbell: two 5 kg masses 0.4 m either side of the chief, tilted from the radial direction.
    // The torque the differential gravity exerts on the two masses about their centre ...
    const m = 5;
    const d = 0.4;
    const u = unit([0.6, 0.2, 0.75]);
    let direct: V3 = [0, 0, 0];
    for (const side of [1, -1]) {
      const arm = vscale(u, side * d); // m
      const force = vscale(enckeRelativeAccel(vscale(arm, 1e-3), R), m * 1e3); // N
      direct = vadd(direct, vcross(arm, force));
    }
    // ... is 3μ/r³ r̂ × J r̂, with the dumbbell's inertia J = 2 m d² (I − u uᵀ).
    const J = [0, 1, 2].flatMap((i) => [0, 1, 2].map((j) => 2 * m * d * d * ((i === j ? 1 : 0) - u[i] * u[j])));
    const formula = gravityGradientTorque(R, J);
    expect(rel(direct, formula)).toBeLessThan(1e-5);
    // It turns the dumbbell toward the radial direction (a torque τ swings u along τ × u): the
    // reason a long spacecraft left alone ends up pointing at Earth.
    expect(vdot(vcross(formula, u), unit(R)) * vdot(u, unit(R))).toBeGreaterThan(0);
  });

  it('makes a free body drift the way Clohessy–Wiltshire predicts', () => {
    // mjorbit's free-drift check: 10 m out radially, 5 m off the orbit plane, drifting 5 cm/s along-track.
    const model = loadModel(mj, fixtures, 'tumbling_box.xml');
    const data = new mj.MjData(model);
    try {
      const orbit = new OrbitalCoupling(mj, model, LEO_400, { useJ2: false, useGravityGradient: true });
      orbit.reset(data, [0, 0, 0]);
      orbit.setEnabled(data, true);
      const r0: V3 = [10, 0, 5];
      const v0: V3 = [0, 0.05, 0];
      const start = fromLvlh(orbit.frame(), r0, v0);
      data.qpos.set([...start.rho, 1, 0, 0, 0]);
      data.qvel.set([...start.velocity, 0, 0, 0]);

      const dt = model.opt.timestep;
      const lvlh = () => toLvlh(orbit.frame(), [data.qpos[0], data.qpos[1], data.qpos[2]], [data.qvel[0], data.qvel[1], data.qvel[2]]);
      const errors: number[] = [];
      for (const seconds of [60, 600]) {
        while (orbit.t < seconds - dt / 2) {
          orbit.update(data);
          mj.mj_step(model, data);
          orbit.afterStep(dt);
        }
        const cw = clohessyWiltshire(r0, v0, orbit.n, orbit.t);
        const sim = lvlh();
        errors.push(vnorm(vsub(sim.r, cw.r)));
        // The linear model and the exact one part ways by about |ρ|/|R| of the motion: micrometres here.
        expect(vnorm(vsub(sim.r, cw.r)) / vnorm(cw.r)).toBeLessThan(1e-5);
        expect(vnorm(vsub(sim.v, cw.v))).toBeLessThan(1e-6);
      }
      console.log(`free drift vs Clohessy–Wiltshire: ${errors.map((e) => `${(e * 1e6).toFixed(1)} µm`).join(', ')} after 60 s and 600 s`);
    } finally {
      data.delete();
      model.delete();
    }
  });
});

describe('orbit in the session', () => {
  it("keeps the momentum books: with the arm moving, every change is the orbital terms' doing", () => {
    const model = loadModel(mj, modelFiles, 'scene.xml');
    const data = new mj.MjData(model);
    const s = new Session(mj, model, data);
    try {
      s.setOrbit(true);
      s.reset();
      const start = measureMomentum(mj, model, data);
      s.play('sweep'); // the shoulder turns 90° and back: 42 s
      for (let i = 0; i < 42_500; i++) s.step();
      const end = measureMomentum(mj, model, data);
      const dL = vsub(end.angular, start.angular);
      const dP = vsub(end.linear, start.linear);
      const { angular, linear } = s.orbit.impulse();
      console.log(
        `sweep in orbit: angular momentum changed ${vnorm(dL).toExponential(2)} N·m·s, orbital terms added ` +
          `${vnorm(angular).toExponential(2)}, unaccounted ${vnorm(vsub(dL, angular)).toExponential(1)}; ` +
          `linear changed ${vnorm(dP).toExponential(2)} N·s, unaccounted ${vnorm(vsub(dP, linear)).toExponential(1)}`,
      );
      // The orbit really does push, and nothing else does: what's left over is the ~1e-8 that the
      // arm's dry friction leaves in zero-g for the same sweep (both measured at 1.0e-8 N·m·s and
      // 9.0e-9 N·s), so the orbital bookkeeping adds nothing measurable.
      expect(vnorm(angular)).toBeGreaterThan(1e-5);
      expect(vnorm(vsub(dL, angular))).toBeLessThan(2e-8);
      expect(vnorm(vsub(dP, linear))).toBeLessThan(2e-8);
    } finally {
      data.delete();
      model.delete();
    }
  });
});
