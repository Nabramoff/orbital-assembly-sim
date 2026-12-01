import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, resetToKey, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { measureMomentum, norm, relDrift } from '../src/sim/momentum';
import { planSteps } from '../src/sim/loop';

let mj: Mujoco;

beforeAll(async () => {
  mj = await loadMujoco();
});

describe('milestone 1 scene', () => {
  it('compiles with zero gravity and a 1 kHz timestep', () => {
    const model = loadModel(mj, modelFiles, 'scene.xml');
    try {
      expect(model.opt.timestep).toBe(0.001);
      expect(Array.from(model.opt.gravity as ArrayLike<number>)).toEqual([0, 0, 0]);
    } finally {
      model.delete();
    }
  });

  it('conserves momentum and energy through a tennis-racket flip (20 s, no input)', () => {
    const model = loadModel(mj, modelFiles, 'scene.xml');
    const data = new mj.MjData(model);
    try {
      resetToKey(mj, model, data, 'spin');
      const start = measureMomentum(mj, model, data);
      const axis = start.angular.map((x) => x / norm(start.angular));
      const bus = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, 'bus');

      // Track how far the body y axis (the spin axis) turns away from the angular momentum vector.
      let minAlignment = 1;
      for (let i = 1; i <= 20_000; i++) {
        mj.mj_step(model, data);
        if (i % 50 === 0) {
          mj.mj_kinematics(model, data);
          const R = data.xmat; // row-major body-to-world rotation; column 1 is the body y axis
          const alignment = R[9 * bus + 1] * axis[0] + R[9 * bus + 4] * axis[1] + R[9 * bus + 7] * axis[2];
          minAlignment = Math.min(minAlignment, alignment);
        }
      }
      const end = measureMomentum(mj, model, data);

      expect(minAlignment).toBeLessThan(-0.9); // it really flipped
      expect(relDrift(end.angular, start.angular)).toBeLessThan(1e-12);
      expect(norm(end.linear)).toBeLessThan(1e-12);
      expect(Math.abs(end.kinetic - start.kinetic) / start.kinetic).toBeLessThan(1e-12);
    } finally {
      data.delete();
      model.delete();
    }
  });

  it('reports a missing model file clearly', () => {
    expect(() => loadModel(mj, modelFiles, 'nope.xml')).toThrow(/models\/nope\.xml/);
  });
});

describe('fixed-step planner', () => {
  it('runs 1000 steps per simulated second at 60 fps', () => {
    let carry = 0;
    let total = 0;
    for (let frame = 0; frame < 600; frame++) {
      const plan = planSteps(carry, 1 / 60, 0.001, 50);
      carry = plan.carry;
      total += plan.steps;
    }
    expect(Math.abs(total - 10_000)).toBeLessThanOrEqual(1);
  });

  it('drops the backlog instead of spiralling when a frame is too slow', () => {
    expect(planSteps(0, 0.25, 0.001, 50)).toEqual({ steps: 50, carry: 0, dropped: true });
  });
});
