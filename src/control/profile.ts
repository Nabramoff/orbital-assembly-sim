import { qexp, qlog, qmul, qconj, qnormalize, vadd, vclamp, vnorm, vscale, vsub, type Quat, type V3 } from '../math';

export interface ProfileLimits {
  /** Top speed (m/s) and acceleration (m/s²) of the tool reference. */
  speed: number;
  accel: number;
  /** Top turn rate (rad/s) and angular acceleration (rad/s²). */
  turnRate: number;
  turnAccel: number;
  /** Gain for the last few millimetres / milliradians, where the braking curve flattens (1/s). */
  finalGain: number;
}

/**
 * Gentle enough that the arm's push-back on the bus stays near what small-sat reaction wheels can
 * absorb (0.2 N·m): the tool takes about 2.7 s to reach its top speed of 8 cm/s.
 */
export const DEFAULT_PROFILE: ProfileLimits = {
  speed: 0.08,
  accel: 0.03,
  turnRate: (20 * Math.PI) / 180,
  turnAccel: (15 * Math.PI) / 180,
  finalGain: 4,
};

/** A motion profile's state: where the reference is, and how it's moving (world frame). */
export interface ProfileState {
  pos: V3;
  quat: Quat;
  velocity: V3;
  spin: V3;
}

/**
 * Moves a reference pose toward a target with limited speed and acceleration, braking so it arrives
 * without overshoot. The IK tracks the reference, so the arm starts and stops gently however
 * abruptly the target moves (a key press, a drag of the gizmo).
 */
export class MotionProfile {
  pos: V3 = [0, 0, 0];
  quat: Quat = [1, 0, 0, 0];
  private velocity: V3 = [0, 0, 0];
  private spin: V3 = [0, 0, 0]; // world frame, rad/s

  constructor(private readonly limits: ProfileLimits = DEFAULT_PROFILE) {}

  /** Jumps to a pose, at rest. */
  reset(pos: V3, quat: Quat): void {
    this.pos = [...pos];
    this.quat = [...quat];
    this.velocity = [0, 0, 0];
    this.spin = [0, 0, 0];
  }

  /** Everything it carries from one update to the next, to save a moment of a run. */
  state(): ProfileState {
    return { pos: [...this.pos], quat: [...this.quat], velocity: [...this.velocity], spin: [...this.spin] };
  }

  /** Picks up exactly where `state()` left off. */
  restore(s: ProfileState): void {
    this.pos = [...s.pos];
    this.quat = [...s.quat];
    this.velocity = [...s.velocity];
    this.spin = [...s.spin];
  }

  /** How fast the reference is moving (m/s) and turning (rad/s). */
  get speed(): number {
    return vnorm(this.velocity);
  }

  get turnRate(): number {
    return vnorm(this.spin);
  }

  /**
   * Where the reference would come to rest braking at its limits from now, without turning back: a
   * target there brings it to a stop as smoothly as it can.
   */
  stopPose(): { pos: V3; quat: Quat } {
    const L = this.limits;
    const brake = vscale(this.velocity, this.speed / (2 * L.accel));
    const turn = vscale(this.spin, this.turnRate / (2 * L.turnAccel));
    return { pos: vadd(this.pos, brake), quat: qnormalize(qmul(qexp(turn), this.quat)) };
  }

  /** A copy to run ahead on its own, to see where this one is headed; this one doesn't change. */
  clone(): MotionProfile {
    const copy = new MotionProfile(this.limits);
    copy.restore(this.state());
    return copy;
  }

  /** Advances by `dt` toward the target. */
  advance(target: { pos: V3; quat: Quat }, dt: number): void {
    const L = this.limits;
    // Position: the fastest speed that can still stop in the remaining distance, capped.
    const gap = vsub(target.pos, this.pos);
    const dist = vnorm(gap);
    const speed = Math.min(L.speed, Math.sqrt(2 * L.accel * dist), L.finalGain * dist);
    const wantV = dist > 1e-12 ? vscale(gap, speed / dist) : ([0, 0, 0] as V3);
    this.velocity = vadd(this.velocity, vclamp(vsub(wantV, this.velocity), L.accel * dt));
    this.pos = vadd(this.pos, vscale(this.velocity, dt));

    // Orientation: the same braking curve on the angle, about the axis that leads to the target.
    const turn = qlog(qmul(target.quat, qconj(this.quat))); // world frame
    const angle = vnorm(turn);
    const rate = Math.min(L.turnRate, Math.sqrt(2 * L.turnAccel * angle), L.finalGain * angle);
    const wantW = angle > 1e-12 ? vscale(turn, rate / angle) : ([0, 0, 0] as V3);
    this.spin = vadd(this.spin, vclamp(vsub(wantW, this.spin), L.turnAccel * dt));
    this.quat = qnormalize(qmul(qexp(vscale(this.spin, dt)), this.quat));
  }
}
