import { describe, expect, it } from 'vitest';
import { planSteps } from '../src/sim/loop';
import { JointScript, minJerk } from '../src/sim/jointScript';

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

describe('joint scripts', () => {
  it('blends with minimum jerk: 0 → ½ → 1, flat at both ends', () => {
    expect(minJerk(0)).toBe(0);
    expect(minJerk(0.5)).toBeCloseTo(0.5, 12);
    expect(minJerk(1)).toBe(1);
    expect(minJerk(1e-3)).toBeLessThan(1e-8);
  });

  it('passes through each waypoint on time, then reports it has finished', () => {
    const script = new JointScript([0, 0], [{ q: [1, 2], seconds: 2 }, { q: [1, 2], seconds: 1 }, { q: [0, 0], seconds: 2 }], 10);
    const out = [0, 0];
    expect(script.sample(10, out)).toBe(true);
    expect(out).toEqual([0, 0]);
    script.sample(11, out);
    expect(out[0]).toBeCloseTo(0.5, 12);
    script.sample(12.5, out);
    expect(out).toEqual([1, 2]); // holding
    expect(script.progress(12.5)).toBeCloseTo(0.5, 12);
    expect(script.sample(15, out)).toBe(false);
    expect(out).toEqual([0, 0]);
  });
});
