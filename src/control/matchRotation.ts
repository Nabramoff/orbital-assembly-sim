import type { Jog } from '../sim/session';
import { compose, invert, type Pose } from '../sim/assembly';
import { predictPose, type PoseMotion } from '../sim/grapple';
import { DEFAULT_PROFILE } from './profile';
import { qangle, qconj, qexp, qmul, qnormalize, qrotate, qslerp, vadd, vclamp, vcross, vnorm, vscale, vsub, type V3 } from '../math';

/** What the player sees: Manual (off), Acquiring, Tracking, or At limit. */
export type MatchState = 'off' | 'acquiring' | 'tracking' | 'limit';
/** Why it's at a limit: the edge of the arm's reach, the arm not keeping up (a joint limit), or the target moving faster than the arm may. */
export type MatchLimit = 'reach' | 'arm' | 'speed';

export const MATCH = {
  /** How far ahead the pin's motion is carried (s): about how far the arm trails its target, as in the grapple's draw-in. */
  lead: 0.3,
  /** After engaging, the lead comes in over this long (s), so the target doesn't jump ahead. */
  blendIn: 1,
  /** After cancelling, the following fades out over this long (s), so the arm eases to a stop. */
  fadeOut: 0.5,
  /** Engages within this distance of the pin (m). */
  range: 0.6,
  /** Tracking: the tool within this of where it should be relative to the pin (m, °); it stops counting past `loose`. */
  tight: { pos: 0.015, angleDeg: 2.5 },
  loose: { pos: 0.03, angleDeg: 5 },
  /** At a limit, the command is kept within this of the arm (m, rad), so it can't run off without it. */
  bound: { pos: 0.03, angle: (8 * Math.PI) / 180 },
  /** The arm is keeping up with its reference within this (m, rad): past it, something is stopping it (as for the stop estimate). */
  keepingUp: { pos: 0.02, angle: (6 * Math.PI) / 180 },
  /** A new state shows once it has held this long (s); a limit shows at once and for at least `limitHold` (s). */
  settle: 0.25,
  limitHold: 0.75,
};

const DEG = 180 / Math.PI;

/** The tool target moved by a jog for `dt`: the move in the world frame, the turn about the tool's own axes. */
export function jogPose(target: Pose, jog: Jog, dt: number): Pose {
  return { pos: vadd(target.pos, vscale(jog.linear, dt)), quat: qnormalize(qmul(target.quat, qexp(vscale(jog.angular, dt)))) };
}

/** `p`, brought within `b` of `anchor` (position and angle separately). */
function within(anchor: Pose, p: Pose, b: { pos: number; angle: number }): Pose {
  const pos = vadd(anchor.pos, vclamp(vsub(p.pos, anchor.pos), b.pos));
  const angle = qangle(anchor.quat, p.quat);
  return { pos, quat: angle > b.angle ? qslerp(anchor.quat, p.quat, b.angle / angle) : p.quat };
}

/** What the assist needs each control update. */
export interface MatchInputs {
  /** The pin, measured now: pose, velocity, its body's spin (world). */
  pin: PoseMotion;
  /** The player's jog this update. */
  jog: Jog;
  /** The tool target as it stands (before this update). */
  target: Pose;
  /** The tool, measured, and the motion profile's reference (what the arm is told to follow). */
  tool: Pose;
  reference: Pose;
  /** Brings a point within the arm's reach. */
  clampReach(pos: V3): V3;
  dt: number;
  time: number;
}

/**
 * Match Rotation: the tool target rides along with a moving pin, so a spinning target holds still as
 * the tool sees it, and the player lines up and closes in as on a pin at rest.
 *
 * Engaging keeps the commanded tool pose where it is relative to the pin:
 *   relativePose = inverse(pinPose at engagement) × toolCommand at engagement
 *   toolReference(t) = pinPose(t) × relativePose
 * The player's jog changes the relative pose, once, in whatever frame they steer by; so an offset
 * left at engagement stays until the player takes it out. The target is led a little (`lead`) along
 * the desired point's own motion (the pin's velocity, plus its spin crossed with the arm from the pin
 * to that point, all three axes, world frame), because the arm trails its target by about that much;
 * the lead is the only prediction, so the pin's motion is counted once. The lead comes in gently
 * after engaging; cancelling fades the following out. Either way the target never jumps, and the
 * arm still moves only through the motion profile, the IK and the servos.
 *
 * Nothing here touches the target body. If the arm can't follow (the edge of its reach, a joint
 * limit, a pin moving faster than the arm may), the command is held near the arm and the state
 * says At limit; the relative pose becomes what was actually commanded, so nothing lurches later.
 */
export class MatchRotation {
  /** The player's switch. */
  engaged = false;
  /** The grapple target being followed (−1 for none). */
  target = -1;
  state: MatchState = 'off';
  /** Why it's at a limit, while it is. */
  limit: MatchLimit | null = null;
  /** The commanded tool pose in the pin's frame, while engaged. */
  relative: Pose | null = null;
  /** Measured: where the tool is against where it should be now, relative to the pin (m, °). */
  error = { pos: 0, angleDeg: 0 };
  /** Engaged at all since the run started (a fully manual match never did). */
  used = false;
  /** While the grapple draws the pin in, it has the arm: the match waits, and picks up again if the grab fails. */
  suspended = false;
  /** 0..1: how much of the lead is in. */
  private lead = 0;
  /** 1..0 after a cancel: how much of the pin's motion the target still follows. */
  private fade = 0;
  private limitedAt = -Infinity;
  private want: MatchState = 'off';
  private wantSince = 0;

  /** Off, and forgotten: a new run. */
  reset(): void {
    this.stop();
    this.used = false;
  }

  /** Starts following target `index`: `pin` is its pose now, `command` the tool target now. */
  engage(index: number, pin: Pose, command: Pose, time: number): void {
    this.engaged = true;
    this.suspended = false;
    this.target = index;
    this.relative = compose(invert(pin), command);
    this.lead = 0;
    this.fade = 0;
    this.used = true;
    this.limit = null;
    this.limitedAt = -Infinity;
    this.want = 'acquiring';
    this.wantSince = time;
    this.state = 'acquiring';
  }

  /** The player switches it off: Manual at once, the following fading out over `fadeOut`. */
  cancel(): void {
    if (!this.engaged) return;
    const fading = !this.suspended;
    const target = this.target;
    this.stop();
    if (fading) {
      // Still following that pin for the fade, a shrinking share of it.
      this.fade = 1;
      this.target = target;
    }
  }

  /** Off at once, nothing fading: the arm is someone else's now (the grip closed), or the run restarts. */
  stop(): void {
    this.engaged = false;
    this.suspended = false;
    this.relative = null;
    this.fade = 0;
    this.limit = null;
    this.state = 'off';
    this.want = 'off';
    this.target = -1;
  }

  /** The grapple is drawing the pin in: it has the arm until it latches or lets go. */
  suspend(): void {
    if (!this.engaged) return;
    this.suspended = true;
    this.relative = null;
  }

  /** The grab let go: follow again, from where the tool target is now. */
  resume(pin: Pose, command: Pose, time: number): void {
    if (!this.engaged || !this.suspended) return;
    this.engage(this.target, pin, command, time);
  }

  /** The lead is all in: it has had its moment to pick up the pin's motion. */
  get settled(): boolean {
    return this.lead >= 1;
  }

  /** Steering the target this update: following, or fading out after a cancel. */
  get active(): boolean {
    return (this.engaged && !this.suspended) || this.fade > 0;
  }

  /** The new tool target. Call once per control update while `active`. */
  update(m: MatchInputs): Pose {
    if (this.engaged && this.relative) return this.follow(m);
    // Fading out: a shrinking share of the pin's motion, so the arm eases to a stop instead of stopping dead.
    const jogged = jogPose(m.target, m.jog, m.dt);
    if (this.fade <= 0) return jogged;
    this.fade = Math.max(0, this.fade - m.dt / MATCH.fadeOut);
    if (this.fade === 0) this.target = -1;
    const v = vadd(m.pin.velocity, vcross(m.pin.spin, vsub(jogged.pos, m.pin.pos)));
    const k = this.fade * m.dt;
    return { pos: m.clampReach(vadd(jogged.pos, vscale(v, k))), quat: qnormalize(qmul(qexp(vscale(m.pin.spin, k)), jogged.quat)) };
  }

  private follow(m: MatchInputs): Pose {
    const { pin, jog, dt } = m;
    const pinNow: Pose = { pos: pin.pos, quat: pin.quat };
    // The jog, once, on the pose relative to the pin: the move (world) turned into the pin's frame, the turn about the tool's own axes.
    const r = this.relative!;
    let relative: Pose = {
      pos: vadd(r.pos, qrotate(qconj(pin.quat), vscale(jog.linear, dt))),
      quat: qnormalize(qmul(r.quat, qexp(vscale(jog.angular, dt)))),
    };
    const desired = compose(pinNow, relative);

    // Led by the arm's lag along the desired point's own motion, the lead brought in gradually.
    this.lead = Math.min(1, this.lead + dt / MATCH.blendIn);
    const leadTime = this.lead * MATCH.lead;
    const motion: PoseMotion = { pos: desired.pos, quat: desired.quat, velocity: vadd(pin.velocity, vcross(pin.spin, vsub(desired.pos, pin.pos))), spin: pin.spin };
    let target: Pose = predictPose(motion, leadTime);

    // What would stop the arm following, if anything; the command is held near the arm if so.
    let limit: MatchLimit | null = null;
    const L = DEFAULT_PROFILE;
    const swing = vnorm(vcross(pin.spin, motion.velocity)); // the point's acceleration, going round
    if (vnorm(motion.velocity) > 0.9 * L.speed || vnorm(pin.spin) > 0.9 * L.turnRate || swing > 0.9 * L.accel) {
      limit = 'speed';
      target = within(m.reference, target, MATCH.bound);
    }
    const lagging = vnorm(vsub(m.tool.pos, m.reference.pos)) > MATCH.keepingUp.pos || qangle(m.tool.quat, m.reference.quat) > MATCH.keepingUp.angle;
    if (lagging) {
      limit = 'arm';
      target = within(m.tool, target, MATCH.bound);
    }
    const reached = m.clampReach(target.pos);
    if (vnorm(vsub(reached, target.pos)) > 1e-9) {
      limit = 'reach';
      target = { pos: reached, quat: target.quat };
    }
    if (limit) {
      // The pose relative to the pin becomes what was actually commanded (relative to the pin as led).
      relative = compose(invert(predictPose(pin, leadTime)), target);
      this.limitedAt = m.time;
      this.limit = limit;
    } else if (m.time - this.limitedAt >= MATCH.limitHold) this.limit = null;
    this.relative = relative;

    // Measured: the tool against where it should be now (the pin now, the relative pose, no lead).
    const now = compose(pinNow, relative);
    this.error = { pos: vnorm(vsub(m.tool.pos, now.pos)), angleDeg: qangle(m.tool.quat, now.quat) * DEG };
    this.updateState(m.time);
    return target;
  }

  private updateState(time: number): void {
    let want: MatchState;
    if (time - this.limitedAt < MATCH.limitHold) want = 'limit';
    else if (this.lead < 1) want = 'acquiring';
    else {
      const e = this.state === 'tracking' ? MATCH.loose : MATCH.tight;
      want = this.error.pos <= e.pos && this.error.angleDeg <= e.angleDeg ? 'tracking' : 'acquiring';
    }
    if (want === this.state) {
      this.want = want;
      return;
    }
    if (want !== this.want) {
      this.want = want;
      this.wantSince = time;
    }
    if (want === 'limit' || time - this.wantSince >= MATCH.settle) this.state = want;
  }
}
