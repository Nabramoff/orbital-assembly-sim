import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, resetToKey, type ModelFiles, type Mujoco } from '../src/sim/mujoco';
import { measureMomentum, norm, relDrift } from '../src/sim/momentum';

const fixtures: ModelFiles = Object.fromEntries(
  Object.entries(
    import.meta.glob<string>('./fixtures/*.xml', { query: '?raw', import: 'default', eager: true }),
  ).map(([path, text]) => [path.replace('./fixtures/', ''), text]),
);

let mj: Mujoco;

beforeAll(async () => {
  mj = await loadMujoco();
});

describe('integrator regression: a lone tumbling box', () => {
  it('conserves momentum and energy through a tennis-racket flip (20 s, no input)', () => {
    const model = loadModel(mj, fixtures, 'tumbling_box.xml');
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
    expect(() => loadModel(mj, fixtures, 'nope.xml')).toThrow(/models\/nope\.xml/);
  });
});
