export interface StepPlan {
  /** Physics steps to run this frame. */
  steps: number;
  /** Simulated time left over, carried into the next frame (s). */
  carry: number;
  /** True when the frame needed more than `maxSteps` and the backlog was dropped. */
  dropped: boolean;
}

/**
 * Fixed-timestep accumulator: turns elapsed wall time into a whole number of physics steps and
 * carries the remainder. If a frame would need more than `maxSteps`, the backlog is dropped, so a
 * slow device runs the sim in slow motion instead of falling further and further behind.
 */
export function planSteps(carry: number, elapsed: number, dt: number, maxSteps: number): StepPlan {
  const total = carry + elapsed;
  const steps = Math.floor(total / dt + 1e-9);
  if (steps > maxSteps) return { steps: maxSteps, carry: 0, dropped: true };
  return { steps, carry: Math.max(0, total - steps * dt), dropped: false };
}
