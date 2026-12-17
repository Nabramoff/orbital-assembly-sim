import type { MjData, MjModel, Mujoco } from './mujoco';
import { requireId } from './servicer';
import { mat3ToQuat, qangle, qconj, qexp, qmul, qnormalize, qrotate, readQuat, readV3, vadd, vclamp, vdot, vnorm, vscale, vsub, type Quat, type V3 } from '../math';

/** How close, how square and how slow the approach must be for a grab (or a bay's latch) to take. */
export interface CaptureEnvelope {
  /** Tool point to grapple point (m). */
  distance: number;
  /** Between the tool's axis and the pin's axis, pointing at each other (degrees). */
  angleDeg: number;
  /** How far the claw is rolled from the bar lying across its fingers (degrees); unchecked if absent (a bay's latch has no bar). */
  rollDeg?: number;
  /** Closing speed (m/s). */
  speed: number;
  /** Relative turn rate (degrees/s). */
  rateDeg: number;
}

/**
 * A grab takes only with the bar already in the claw: its middle within 2 cm of the grab point
 * (between the fingers), the claw square to the handle and rolled so the bar lies across the
 * fingers, and both nearly still against each other. Closing, the fingers centre the bar and square
 * it up, no more than that.
 */
export const CAPTURE_ENVELOPE: CaptureEnvelope = { distance: 0.02, angleDeg: 8, rollDeg: 10, speed: 0.03, rateDeg: 3 };

/**
 * How the tool lines up with a pin, measured: the envelope's four numbers (`speed` is the full
 * relative speed, whichever way), whether they're all inside it, and the geometry behind them. The
 * coach, the readouts and the message for a grab that can't happen all read this one snapshot.
 */
export interface Approach extends CaptureEnvelope {
  /**
   * The roll that would lay the bar across the fingers (degrees, about the tool's axis; positive is
   * clockwise as the tool camera sees it, O's way). Either way round will do, so it's never over 90°.
   */
  rollDeg: number;
  ready: boolean;
  /** Which grapple target this is (index into `Grapple.targets`). */
  target: number;
  /** The tool point and the middle of the handle's bar, and their frames (world). The tool's z is its axis; the pin's z points out along it. */
  toolPos: V3;
  toolQuat: Quat;
  pinPos: V3;
  pinQuat: Quat;
  /** Tool point to pin (m, world frame). */
  offset: V3;
  /** How far the pin is ahead of the tool point, along the tool's axis (m); negative once it's behind. */
  along: number;
  /** Where the pin sits off the line of the tool's axis (m, world frame, square to the axis), and how far. A tool lined up parallel can still miss by this much. */
  lateral: V3;
  lateralMiss: number;
  /** The tool's velocity relative to the pin's (m/s, world): vTool − vPin. */
  relVelocity: V3;
  /** The pin's own motion (world): its velocity (m/s) and its body's spin (rad/s), to say where it will be. */
  pinVelocity: V3;
  pinSpin: V3;
  /** The tool's spin relative to the pin's (rad/s, world): ωTool − ωPin. `rateDeg` is its size. */
  relSpin: V3;
  /** How fast the gap is closing (m/s): the relative velocity along the line to the pin, positive when closing. A fast pass sideways barely counts here, though it does in `speed`. */
  closing: number;
}

/** open: free · drawing: the claw is closing, the arm drawing the bar onto the grab point · latched: welded. */
export type LatchState = 'open' | 'drawing' | 'latched';

/** Something the end effector can grab: a grapple pin (site) and the weld that holds its body. */
export interface GrappleTarget {
  name: string;
  weld: number;
  fixture: number;
  /** The body the weld holds (the payload or panel). */
  body: number;
  /**
   * The way the autopilot takes hold of it, of the two (`GRIPS`): the tool's orientation in the
   * pin's frame. Null for no preference. A grab takes either way.
   */
  key: Quat | null;
}

/**
 * The tool square on a handle, pointing down it with the bar lying across the fingers (along the
 * tool's y): its orientation in the pin's frame. Tool x is −pin y, tool y −pin x, tool z −pin z. The
 * claw holds a bar just as well the other way round, half a turn about its axis: the second.
 */
export const GRIPS: readonly [Quat, Quat] = [
  [0, Math.SQRT1_2, -Math.SQRT1_2, 0],
  [0, -Math.SQRT1_2, -Math.SQRT1_2, 0],
];

export interface GrappleSettings {
  /** Seated within this distance (m) and angle (rad), the weld closes. */
  seatTolerance: number;
  seatAngle: number;
  /** Give up drawing in after this long (s), or if the pin wanders this far outside the envelope. */
  drawTimeout: number;
  abortFactor: number;
  /**
   * While drawing in, the arm heads for where the pin will be this far ahead (s): about how far the
   * arm trails its target (the motion profile's last stretch, gain 4, is a quarter of a second
   * behind; the servos a little more). A pin that's turning or drifting is met where it is, not
   * chased. A pin at rest is unaffected.
   */
  drawLead: number;
}

/** The draw-in is 2 cm and a few degrees at most, well under a second: the timeout is for a bar that gets away. */
export const DEFAULT_GRAPPLE: GrappleSettings = { seatTolerance: 0.0015, seatAngle: 0.01, drawTimeout: 5, abortFactor: 1.6, drawLead: 0.3 };

/** A prediction never moves a pose further than this (m, rad), however fast the measured motion. */
export const PREDICTION_BOUND = { pos: 0.02, angle: (6 * Math.PI) / 180 };

/** A pose on a rigid body, and how the body is moving there (world frame). */
export interface PoseMotion {
  pos: V3;
  quat: Quat;
  /** That point's velocity (m/s). */
  velocity: V3;
  /** The body's angular velocity (rad/s). */
  spin: V3;
}

/**
 * Where a point on a rigid body will be `t` seconds on, if the body keeps moving as it is: the point
 * along its velocity, the frame turned by the spin. Bounded (PREDICTION_BOUND), so a wild measurement
 * can't throw it far. Only ever a target for the arm: nothing is moved by it.
 */
export function predictPose(p: PoseMotion, t: number, bound = PREDICTION_BOUND): { pos: V3; quat: Quat } {
  if (t <= 0) return { pos: [...p.pos], quat: [...p.quat] };
  return {
    pos: vadd(p.pos, vclamp(vscale(p.velocity, t), bound.pos)),
    quat: qnormalize(qmul(qexp(vclamp(vscale(p.spin, t), bound.angle)), p.quat)),
  };
}

/**
 * Finds the model's grapple targets by name: each weld called `grasp` or `grasp_<thing>` holds what
 * the end effector grabs by the site `grapple` or `<thing>_grapple`.
 */
export function findGrappleTargets(mj: Mujoco, model: MjModel): GrappleTarget[] {
  const targets: GrappleTarget[] = [];
  const eqObj = mj.mjtObj.mjOBJ_EQUALITY.value;
  for (let e = 0; e < model.neq; e++) {
    const name = mj.mj_id2name(model, eqObj, e);
    if (name !== 'grasp' && !name.startsWith('grasp_')) continue;
    const thing = name === 'grasp' ? '' : name.slice('grasp_'.length);
    const fixture = requireId(mj, model, 'mjOBJ_SITE', thing ? `${thing}_grapple` : 'grapple');
    targets.push({ name: thing || 'payload', weld: e, fixture, body: model.eq_obj2id[e], key: null });
  }
  return targets;
}

/**
 * The claw end effector. With a handle's bar inside the capture envelope, `capture` closes the
 * fingers: the arm draws the tool onto the bar (its middle at the grab point, the claw square to it,
 * the bar exactly across the fingers, whichever way round was nearer), following the handle as it
 * drifts. That's a centimetre or two and a few degrees: the bar has to be in the claw already.
 *
 * The code still calls a target's grab handle its pin, after the fixture it replaced: the pin frame
 * is the handle's capture site, at the middle of its bar, z pointing up out of the handle and x along
 * the bar. Once the bar is on the grab point, that target's weld switches on at the pose the bodies
 * are actually in, so it never has to drag anything into place.
 *
 * That ordering matters. MuJoCo's weld pushes its two bodies at two slightly different points whenever
 * it's stretched, which adds a small torque to the whole system; easing the weld's target pose to pull
 * the pin in stretched it for a second and leaked ~1e-3 N·m·s. Closing it unstretched keeps the
 * momentum check clean.
 */
export class Grapple {
  state: LatchState = 'open';
  readonly targets: GrappleTarget[];
  /** The target being drawn in or held, or −1. */
  active = -1;
  /** Targets that can't be grabbed right now (say, a panel that isn't next, or one already latched). */
  readonly disabled = new Set<number>();
  /** The approach as it was measured when the last grab started: how gently it was taken. */
  captured: Approach | null = null;
  private readonly tool: number;
  private readonly vel;
  /** The tool's orientation in the pin's frame once the bar is held: one of `GRIPS`. */
  private grip: Quat = GRIPS[0];
  private drawStart = 0;

  /** `tool` is the grab point's site. */
  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    tool: string,
    private readonly envelope: CaptureEnvelope = CAPTURE_ENVELOPE,
    private readonly settings: GrappleSettings = DEFAULT_GRAPPLE,
  ) {
    this.targets = findGrappleTargets(mj, model);
    this.tool = requireId(mj, model, 'mjOBJ_SITE', tool);
    this.vel = new mj.DoubleBuffer(6);
  }

  /** The body being held, or −1. */
  get heldBody(): number {
    return this.state === 'latched' ? this.targets[this.active].body : -1;
  }

  /**
   * How the tool lines up with the nearest grabbable target, or null if there is none. Needs current
   * positions and velocities (`measureMomentum`, or mj_kinematics + mj_comPos + mj_comVel).
   */
  approach(data: MjData): Approach | null {
    let best: Approach | null = null;
    this.targets.forEach((_, i) => {
      if (this.disabled.has(i)) return;
      const a = this.approachTo(data, i);
      if (!best || a.distance < best.distance) best = a;
    });
    return best;
  }

  /** Closes the claw on the nearest handle, if its bar is inside the envelope. */
  capture(data: MjData): boolean {
    if (this.state !== 'open') return false;
    const a = this.approach(data);
    if (!a?.ready) return false;
    // Whichever way round the claw is nearer: the fingers close on the bar as it lies.
    const inPin = qmul(qconj(a.pinQuat), a.toolQuat);
    this.grip = qangle(inPin, GRIPS[0]) <= qangle(inPin, GRIPS[1]) ? GRIPS[0] : GRIPS[1];
    this.active = a.target;
    this.captured = a;
    this.drawStart = data.time;
    this.state = 'drawing';
    return true;
  }

  /**
   * Where the tool should head, while drawing in: holding the bar as the pin will be `drawLead`
   * seconds on, so the arm, which trails its target by about that much, meets it there rather than
   * chasing it. This is the only thing steering the arm while the grapple draws in. Needs current
   * positions and velocities.
   */
  drawTarget(data: MjData): { pos: V3; quat: Quat } {
    return this.seatedOn(predictPose(this.motion(data, this.active), this.settings.drawLead));
  }

  /** The tool's pose holding the bar of a pin at `pin`: its middle at the grab point, lying across the fingers. */
  private seatedOn(pin: { pos: V3; quat: Quat }): { pos: V3; quat: Quat } {
    return { pos: pin.pos, quat: qmul(pin.quat, this.grip) };
  }

  /**
   * A target's pin as measured now: its pose, its velocity and its body's spin (world). Needs current
   * positions and velocities.
   */
  motion(data: MjData, index: number): PoseMotion {
    const fixture = this.targets[index].fixture;
    const pin = this.sitePose(data, fixture);
    this.mj.mj_objectVelocity(this.model, data, this.mj.mjtObj.mjOBJ_SITE.value, fixture, this.vel, 0);
    const p = this.vel.GetView() as Float64Array; // angular, then linear
    return { pos: pin.pos, quat: pin.quat, velocity: [p[3], p[4], p[5]], spin: [p[0], p[1], p[2]] };
  }

  /**
   * While drawing in: latches once the bar is on the grab point where it is now (not where it's predicted to
   * be: the weld closes at the pose the bodies are actually in), or gives up after the timeout or if
   * the pin gets away. Needs current positions (velocities too, for the abort check).
   */
  update(data: MjData): void {
    if (this.state !== 'drawing') return;
    const target = this.seatedOn(this.sitePose(data, this.targets[this.active].fixture));
    const tool = this.sitePose(data, this.tool);
    if (vnorm(vsub(target.pos, tool.pos)) <= this.settings.seatTolerance && qangle(target.quat, tool.quat) <= this.settings.seatAngle) {
      this.closeWeld(data, this.targets[this.active].weld);
      this.state = 'latched';
      return;
    }
    const a = this.approachTo(data, this.active);
    const loose = this.settings.abortFactor;
    const lost = a.distance > this.envelope.distance * loose || a.angleDeg > this.envelope.angleDeg * loose;
    if (lost || data.time - this.drawStart > this.settings.drawTimeout) this.reset();
  }

  release(data: MjData): void {
    if (this.active >= 0) data.eq_active[this.targets[this.active].weld] = 0;
    this.reset();
  }

  /** How far the held body sits from where the weld holds it (m, rad). Zero the moment it latches. */
  weldError(data: MjData): { position: number; angle: number } {
    return weldStretch(this.mj, this.model, data, this.targets[this.active].weld);
  }

  /** Welds an equality's two bodies at their current relative pose: nothing is stretched, nothing jumps. */
  closeWeld(data: MjData, weld: number): void {
    closeWeldHere(this.mj, this.model, data, weld);
  }

  /** The pose of a site in the world. */
  sitePose(data: MjData, site: number): { pos: V3; quat: Quat } {
    return { pos: readV3(data.site_xpos, 3 * site), quat: mat3ToQuat(data.site_xmat, 9 * site) };
  }

  private reset(): void {
    this.state = 'open';
    this.active = -1;
  }

  private approachTo(data: MjData, index: number): Approach {
    const fixture = this.targets[index].fixture;
    const tool = this.sitePose(data, this.tool);
    const pin = this.sitePose(data, fixture);
    const offset = vsub(pin.pos, tool.pos);
    const distance = vnorm(offset);
    const axis = qrotate(tool.quat, [0, 0, 1]);
    const facing = -vdot(axis, qrotate(pin.quat, [0, 0, 1]));
    const angleDeg = (Math.acos(Math.min(1, Math.max(-1, facing))) * 180) / Math.PI;
    const along = vdot(offset, axis);
    const lateral = vsub(offset, vscale(axis, along));
    // The bar in the tool's frame, and the roll that would lay it along the tool's y, folded to ±90°.
    const bar = qrotate(qconj(tool.quat), qrotate(pin.quat, [1, 0, 0]));
    let roll = Math.atan2(-bar[0], bar[1]);
    if (roll > Math.PI / 2) roll -= Math.PI;
    else if (roll <= -Math.PI / 2) roll += Math.PI;
    const rollDeg = (roll * 180) / Math.PI;

    // Velocities of the two points (angular, then linear; world frame).
    const site = this.mj.mjtObj.mjOBJ_SITE.value;
    this.mj.mj_objectVelocity(this.model, data, site, this.tool, this.vel, 0);
    const t = Array.from(this.vel.GetView() as Float64Array);
    this.mj.mj_objectVelocity(this.model, data, site, fixture, this.vel, 0);
    const p = Array.from(this.vel.GetView() as Float64Array);
    const relSpin: V3 = [t[0] - p[0], t[1] - p[1], t[2] - p[2]];
    const rateDeg = (vnorm(relSpin) * 180) / Math.PI;
    const relVelocity: V3 = [t[3] - p[3], t[4] - p[4], t[5] - p[5]];
    const speed = vnorm(relVelocity);
    // Right on top of the pin the line to it has no direction: use the tool's axis.
    const toward = distance > 1e-4 ? vscale(offset, 1 / distance) : axis;
    const closing = vdot(relVelocity, toward);

    const e = this.envelope;
    const ready = distance <= e.distance && angleDeg <= e.angleDeg && (e.rollDeg === undefined || Math.abs(rollDeg) <= e.rollDeg) && speed <= e.speed && rateDeg <= e.rateDeg;
    return {
      distance,
      angleDeg,
      rollDeg,
      speed,
      rateDeg,
      ready,
      target: index,
      toolPos: tool.pos,
      toolQuat: tool.quat,
      pinPos: pin.pos,
      pinQuat: pin.quat,
      offset,
      along,
      lateral,
      lateralMiss: vnorm(lateral),
      relVelocity,
      closing,
      pinVelocity: [p[3], p[4], p[5]],
      pinSpin: [p[0], p[1], p[2]],
      relSpin,
    };
  }

  /** The capture envelope this grapple checks against. */
  get limits(): CaptureEnvelope {
    return this.envelope;
  }

  dispose(): void {
    this.vel.delete();
  }
}

/** Pose of an equality's body2 in its body1 frame. */
export function relativePose(model: MjModel, data: MjData, weld: number): { pos: V3; quat: Quat } {
  const b1 = model.eq_obj1id[weld];
  const b2 = model.eq_obj2id[weld];
  const q1 = readQuat(data.xquat, 4 * b1);
  const rel = vsub(readV3(data.xpos, 3 * b2), readV3(data.xpos, 3 * b1));
  return { pos: qrotate(qconj(q1), rel), quat: qnormalize(qmul(qconj(q1), readQuat(data.xquat, 4 * b2))) };
}

/** Switches a weld on at its bodies' current relative pose. Weld data: anchor (3), position (3), quaternion (4), torque scale (1). */
export function closeWeldHere(mj: Mujoco, model: MjModel, data: MjData, weld: number): void {
  const { pos, quat } = relativePose(model, data, weld);
  model.eq_data.set([0, 0, 0, pos[0], pos[1], pos[2], quat[0], quat[1], quat[2], quat[3]], weld * mj.mjNEQDATA);
  data.eq_active[weld] = 1;
}

/** How far a weld's bodies sit from the pose it holds them at (m, rad). */
export function weldStretch(mj: Mujoco, model: MjModel, data: MjData, weld: number): { position: number; angle: number } {
  const d = model.eq_data;
  const i = weld * mj.mjNEQDATA;
  const now = relativePose(model, data, weld);
  return { position: vnorm(vsub(now.pos, readV3(d, i + 3))), angle: qangle(now.quat, readQuat(d, i + 6)) };
}
