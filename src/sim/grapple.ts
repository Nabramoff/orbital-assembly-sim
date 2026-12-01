import type { MjData, MjModel, Mujoco } from './mujoco';
import { requireId } from './servicer';
import { mat3ToQuat, qangle, qconj, qmul, qnormalize, qrotate, readQuat, readV3, vdot, vnorm, vscale, vsub, type Quat, type V3 } from '../math';

/** How close, how square and how slow the approach must be for the latch to start closing. */
export interface CaptureEnvelope {
  /** Tool point to grapple point (m). */
  distance: number;
  /** Between the tool's axis and the pin's axis, pointing at each other (degrees). */
  angleDeg: number;
  /** Closing speed (m/s). */
  speed: number;
  /** Relative turn rate (degrees/s). */
  rateDeg: number;
}

export const CAPTURE_ENVELOPE: CaptureEnvelope = { distance: 0.04, angleDeg: 12, speed: 0.03, rateDeg: 3 };

export interface Approach extends CaptureEnvelope {
  ready: boolean;
}

/** open: free · drawing: the arm is drawing the pin into the seat · latched: welded. */
export type LatchState = 'open' | 'drawing' | 'latched';

/** Turns a frame half a turn about x, flipping z: the tool facing the pin. */
const FLIP: Quat = [0, 1, 0, 0];

export interface GrappleSettings {
  /** Seated within this distance (m) and angle (rad), the weld closes. */
  seatTolerance: number;
  seatAngle: number;
  /** Give up drawing in after this long (s), or if the pin wanders this far outside the envelope. */
  drawTimeout: number;
  abortFactor: number;
}

export const DEFAULT_GRAPPLE: GrappleSettings = { seatTolerance: 0.0015, seatAngle: 0.01, drawTimeout: 4, abortFactor: 1.6 };

/**
 * The latching end effector. Inside the capture envelope, `capture` starts drawing in: the arm steers
 * the tool to the seated pose (pin knob at the seat, axes lined up, roll kept as captured), following
 * the pin as it drifts. Once seated, the weld between the last link and the payload switches on at the
 * pose they are actually in, so it never has to drag anything into place.
 *
 * That ordering matters. MuJoCo's weld pushes its two bodies at two slightly different points whenever
 * it's stretched, which adds a small torque to the whole system; easing the weld's target pose to pull
 * the pin in stretched it for a second and leaked ~1e-3 N·m·s. Closing it unstretched keeps the
 * momentum check clean.
 */
export class Grapple {
  state: LatchState = 'open';
  private readonly weld: number;
  private readonly tool: number;
  private readonly fixture: number;
  /** Tool point to seat, along the tool axis (m). */
  private readonly seatDepth: number;
  private readonly vel;
  private roll: Quat = [1, 0, 0, 0];
  private drawStart = 0;

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    names: { weld: string; tool: string; seat: string; fixture: string },
    private readonly envelope: CaptureEnvelope = CAPTURE_ENVELOPE,
    private readonly settings: GrappleSettings = DEFAULT_GRAPPLE,
  ) {
    this.weld = requireId(mj, model, 'mjOBJ_EQUALITY', names.weld);
    this.tool = requireId(mj, model, 'mjOBJ_SITE', names.tool);
    this.fixture = requireId(mj, model, 'mjOBJ_SITE', names.fixture);
    const seat = requireId(mj, model, 'mjOBJ_SITE', names.seat);
    this.seatDepth = vnorm(vsub(readV3(model.site_pos, 3 * this.tool), readV3(model.site_pos, 3 * seat)));
    this.vel = new mj.DoubleBuffer(6);
  }

  /** Body ids the weld joins: the end link (body1) and the payload (body2). */
  get bodies(): [number, number] {
    return [this.model.eq_obj1id[this.weld], this.model.eq_obj2id[this.weld]];
  }

  /**
   * How the tool lines up with the grapple fixture. Needs current positions and velocities
   * (`measureMomentum`, or mj_kinematics + mj_comPos + mj_comVel).
   */
  approach(data: MjData): Approach {
    const tool = this.sitePose(data, this.tool);
    const pin = this.sitePose(data, this.fixture);
    const distance = vnorm(vsub(pin.pos, tool.pos));
    const facing = -vdot(qrotate(tool.quat, [0, 0, 1]), qrotate(pin.quat, [0, 0, 1]));
    const angleDeg = (Math.acos(Math.min(1, Math.max(-1, facing))) * 180) / Math.PI;

    const site = this.mj.mjtObj.mjOBJ_SITE.value;
    this.mj.mj_objectVelocity(this.model, data, site, this.tool, this.vel, 0);
    const t = Array.from(this.vel.GetView() as Float64Array);
    this.mj.mj_objectVelocity(this.model, data, site, this.fixture, this.vel, 0);
    const p = Array.from(this.vel.GetView() as Float64Array);
    const rateDeg = (vnorm([p[0] - t[0], p[1] - t[1], p[2] - t[2]]) * 180) / Math.PI;
    const speed = vnorm([p[3] - t[3], p[4] - t[4], p[5] - t[5]]);

    const e = this.envelope;
    const ready = distance <= e.distance && angleDeg <= e.angleDeg && speed <= e.speed && rateDeg <= e.rateDeg;
    return { distance, angleDeg, speed, rateDeg, ready };
  }

  /** Starts drawing the pin in, if the approach is inside the envelope. Returns whether it started. */
  capture(data: MjData): boolean {
    if (this.state !== 'open' || !this.approach(data).ready) return false;
    // Keep the roll the pin was captured at, so the tool doesn't have to turn about its own axis.
    const tool = this.sitePose(data, this.tool);
    const pin = this.sitePose(data, this.fixture);
    const pinInTool = qmul(qconj(qmul(tool.quat, FLIP)), pin.quat);
    this.roll = qnormalize([pinInTool[0], 0, 0, pinInTool[3]]); // twist about the tool axis
    this.drawStart = data.time;
    this.state = 'drawing';
    return true;
  }

  /** Where the tool should be, while drawing in, for the pin to sit in the seat. */
  drawTarget(data: MjData): { pos: V3; quat: Quat } {
    const pin = this.sitePose(data, this.fixture);
    const quat = qmul(qmul(pin.quat, qconj(this.roll)), FLIP);
    const pos = vsub(pin.pos, vscale(qrotate(pin.quat, [0, 0, 1]), this.seatDepth));
    return { pos, quat };
  }

  /**
   * While drawing in: latches once seated, or gives up after the timeout or if the pin gets away.
   * Needs current positions (velocities too, for the abort check).
   */
  update(data: MjData): void {
    if (this.state !== 'drawing') return;
    const target = this.drawTarget(data);
    const tool = this.sitePose(data, this.tool);
    const offset = vnorm(vsub(target.pos, tool.pos));
    const angle = qangle(target.quat, tool.quat);
    if (offset <= this.settings.seatTolerance && angle <= this.settings.seatAngle) {
      this.closeWeld(data);
      return;
    }
    const a = this.approach(data);
    const loose = this.settings.abortFactor;
    const lost = a.distance > this.envelope.distance * loose + this.seatDepth || a.angleDeg > this.envelope.angleDeg * loose;
    if (lost || data.time - this.drawStart > this.settings.drawTimeout) this.state = 'open';
  }

  release(data: MjData): void {
    data.eq_active[this.weld] = 0;
    this.state = 'open';
  }

  /** How far the payload sits from where the weld holds it (m, rad). Zero the moment it latches. */
  weldError(data: MjData): { position: number; angle: number } {
    const d = this.model.eq_data;
    const i = this.weld * this.mj.mjNEQDATA;
    const now = this.relativePose(data);
    return {
      position: vnorm(vsub(now.pos, readV3(d, i + 3))),
      angle: qangle(now.quat, readQuat(d, i + 6)),
    };
  }

  /** Welds at the current relative pose: nothing is stretched, so nothing jumps. */
  private closeWeld(data: MjData): void {
    const { pos, quat } = this.relativePose(data);
    const d = this.model.eq_data;
    const i = this.weld * this.mj.mjNEQDATA;
    // Weld data: anchor (3), relative position (3), relative quaternion (4), torque scale (1).
    d.set([0, 0, 0, pos[0], pos[1], pos[2], quat[0], quat[1], quat[2], quat[3]], i);
    data.eq_active[this.weld] = 1;
    this.state = 'latched';
  }

  /** Pose of the payload (body2) in the end link's (body1) frame. */
  private relativePose(data: MjData): { pos: V3; quat: Quat } {
    const [b1, b2] = this.bodies;
    const q1 = readQuat(data.xquat, 4 * b1);
    const rel = vsub(readV3(data.xpos, 3 * b2), readV3(data.xpos, 3 * b1));
    return { pos: qrotate(qconj(q1), rel), quat: qnormalize(qmul(qconj(q1), readQuat(data.xquat, 4 * b2))) };
  }

  private sitePose(data: MjData, site: number): { pos: V3; quat: Quat } {
    return { pos: readV3(data.site_xpos, 3 * site), quat: mat3ToQuat(data.site_xmat, 9 * site) };
  }

  dispose(): void {
    this.vel.delete();
  }
}
