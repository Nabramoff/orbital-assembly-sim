import type { MjData, MjModel, Mujoco } from './mujoco';
import { requireId } from './servicer';
import { closeWeldHere, type Grapple } from './grapple';
import { minJerk } from './jointScript';
import type { WingConfig } from './level';
import { mat3ToQuat, qangle, qconj, qmul, qrotate, readQuat, readV3, vadd, vnorm, vsub, type Quat, type V3 } from '../math';

export interface Pose {
  pos: V3;
  quat: Quat;
}

const compose = (a: Pose, b: Pose): Pose => ({ pos: vadd(a.pos, qrotate(a.quat, b.pos)), quat: qmul(a.quat, b.quat) });
const invert = (a: Pose): Pose => {
  const q = qconj(a.quat);
  return { pos: qrotate(q, [-a.pos[0], -a.pos[1], -a.pos[2]]), quat: q };
};

/**
 * assembling: waiting for the next panel to be brought to its slot · seating: drawing it in ·
 * stowing: arm folding away · deploying: hinge swinging the wing out · deployed: done.
 */
export type WingPhase = 'assembling' | 'seating' | 'stowing' | 'deploying' | 'deployed';

export interface SlotAlignment {
  /** Between the held panel's bottom edge and the slot (m), and between their orientations (°). */
  distance: number;
  angleDeg: number;
  /** Relative speed (m/s) and turn rate (°/s). */
  speed: number;
  rateDeg: number;
  ready: boolean;
}

/** Seated within this distance (m) and angle (rad), the latch closes. */
const SEAT_TOLERANCE = 0.0015;
const SEAT_ANGLE = 0.01;
const SEAT_TIMEOUT = 10;

/**
 * The wing's assembly sequence. Bring the next panel, held by the arm, so its bottom edge lines up with
 * its slot; inside the latch envelope the arm draws it in, and the latch weld closes at the exact pose
 * the two are in (unstretched, so momentum stays clean, as with the grapple). The grip lets go and the
 * next slot opens. After the last panel the arm stows and the hinge swings the wing out.
 */
export class WingAssembly {
  phase: WingPhase = 'assembling';
  /** The slot to fill next (0-based); equals the slot count once all are filled. */
  next = 0;
  private readonly slots: { panel: number; latch: number; slotSite: number; bottomSite: number; target: number }[];
  private readonly hinge: number;
  private readonly vel;
  private seatStart = 0;
  private deployStart = 0;

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    private readonly grapple: Grapple,
    readonly config: WingConfig,
  ) {
    this.slots = config.slots.map((s) => {
      const panel = requireId(mj, model, 'mjOBJ_BODY', s.panel);
      const target = grapple.targets.findIndex((t) => t.body === panel);
      if (target < 0) throw new Error(`Panel "${s.panel}" has no grapple pin`);
      grapple.targets[target].key = config.panelKey;
      return {
        panel,
        latch: requireId(mj, model, 'mjOBJ_EQUALITY', s.latch),
        slotSite: requireId(mj, model, 'mjOBJ_SITE', s.slotSite),
        bottomSite: requireId(mj, model, 'mjOBJ_SITE', s.bottomSite),
        target,
      };
    });
    this.hinge = requireId(mj, model, 'mjOBJ_ACTUATOR', config.hingeActuator);
    this.vel = new mj.DoubleBuffer(6);
  }

  get count(): number {
    return this.slots.length;
  }

  /** The slots in order: each one's panel (its grapple target) and what to call it. */
  get order(): readonly { target: number; label: string }[] {
    return this.slots.map((s, k) => ({ target: s.target, label: this.config.slots[k].label }));
  }

  /** Body id of the panel the next slot wants, or −1 when all are in. */
  get nextPanel(): number {
    return this.next < this.slots.length ? this.slots[this.next].panel : -1;
  }

  /** Grapple target index of the panel the next slot wants, or −1. */
  get nextTarget(): number {
    return this.next < this.slots.length ? this.slots[this.next].target : -1;
  }

  /** Whether the arm is holding the panel the next slot wants. */
  holdingNext(): boolean {
    return this.next < this.slots.length && this.grapple.heldBody === this.slots[this.next].panel;
  }

  reset(): void {
    this.phase = 'assembling';
    this.next = 0;
    this.onlyNextGrabbable();
  }

  /** The panels go on in order, so only the one the next slot wants can be grabbed. */
  private onlyNextGrabbable(): void {
    this.slots.forEach((s, k) => (k === this.next ? this.grapple.disabled.delete(s.target) : this.grapple.disabled.add(s.target)));
  }

  /** The next slot's frame in the world, and the pose the panel's body takes once latched there. */
  slotPose(data: MjData): { slot: Pose; panel: Pose } | null {
    if (this.next >= this.slots.length) return null;
    const s = this.slots[this.next];
    const slot = this.sitePose(data, s.slotSite);
    const bottom: Pose = { pos: readV3(this.model.site_pos, 3 * s.bottomSite), quat: readQuat(this.model.site_quat, 4 * s.bottomSite) };
    return { slot, panel: compose(slot, invert(bottom)) };
  }

  /** Where the next panel's bottom edge is, and where it has to go; null once all are in. */
  slotPoints(data: MjData): { edge: V3; slot: V3 } | null {
    if (this.next >= this.slots.length) return null;
    const s = this.slots[this.next];
    return { edge: readV3(data.site_xpos, 3 * s.bottomSite), slot: readV3(data.site_xpos, 3 * s.slotSite) };
  }

  /** How the held panel's bottom edge lines up with its slot; null unless holding the right panel. */
  alignment(data: MjData): SlotAlignment | null {
    if (!this.holdingNext()) return null;
    const s = this.slots[this.next];
    const edge = this.sitePose(data, s.bottomSite);
    const slot = this.sitePose(data, s.slotSite);
    const distance = vnorm(vsub(edge.pos, slot.pos));
    const angleDeg = (qangle(edge.quat, slot.quat) * 180) / Math.PI;
    const site = this.mj.mjtObj.mjOBJ_SITE.value;
    this.mj.mj_objectVelocity(this.model, data, site, s.bottomSite, this.vel, 0);
    const a = Array.from(this.vel.GetView() as Float64Array);
    this.mj.mj_objectVelocity(this.model, data, site, s.slotSite, this.vel, 0);
    const b = Array.from(this.vel.GetView() as Float64Array);
    const rateDeg = (vnorm([a[0] - b[0], a[1] - b[1], a[2] - b[2]]) * 180) / Math.PI;
    const speed = vnorm([a[3] - b[3], a[4] - b[4], a[5] - b[5]]);
    const e = this.config.latch;
    return { distance, angleDeg, speed, rateDeg, ready: distance <= e.distance && angleDeg <= e.angleDeg && speed <= e.speed && rateDeg <= e.rateDeg };
  }

  /** Tool pose that puts the held panel exactly in its slot, given how the tool holds it now. */
  seatTarget(data: MjData, toolSite: number): Pose {
    const s = this.slots[this.next];
    const tool = this.sitePose(data, toolSite);
    const panel: Pose = { pos: readV3(data.xpos, 3 * s.panel), quat: readQuat(data.xquat, 4 * s.panel) };
    const grip = compose(invert(tool), panel); // the panel in the tool's frame
    return compose(this.slotPose(data)!.panel, invert(grip));
  }

  /**
   * Advances the sequence. Needs current positions and velocities. Returns 'latched' on the update
   * a panel latches, 'stow' when the arm should fold away, otherwise nothing.
   */
  update(data: MjData, ctrl: Float64Array): 'latched' | 'stow' | null {
    if (this.phase === 'assembling') {
      if (this.alignment(data)?.ready) {
        this.phase = 'seating';
        this.seatStart = data.time;
      }
      return null;
    }
    if (this.phase === 'seating') {
      if (!this.holdingNext()) {
        this.phase = 'assembling';
        return null;
      }
      const s = this.slots[this.next];
      const edge = this.sitePose(data, s.bottomSite);
      const slot = this.sitePose(data, s.slotSite);
      if (vnorm(vsub(edge.pos, slot.pos)) <= SEAT_TOLERANCE && qangle(edge.quat, slot.quat) <= SEAT_ANGLE) {
        closeWeldHere(this.mj, this.model, data, s.latch);
        this.grapple.release(data);
        this.next++;
        this.onlyNextGrabbable();
        this.phase = this.next === this.slots.length ? 'stowing' : 'assembling';
        return this.phase === 'stowing' ? 'stow' : 'latched';
      }
      const a = this.alignment(data);
      if (!a || a.distance > this.config.latch.distance * 2 || data.time - this.seatStart > SEAT_TIMEOUT) this.phase = 'assembling';
      return null;
    }
    if (this.phase === 'deploying') {
      const s = minJerk((data.time - this.deployStart) / this.config.deploySeconds);
      ctrl[this.hinge] = this.config.deployAngle * s;
      if (s >= 1) this.phase = 'deployed';
    }
    return null;
  }

  /** The arm has stowed: swing the wing out. */
  startDeploy(time: number): void {
    if (this.phase !== 'stowing') return;
    this.phase = 'deploying';
    this.deployStart = time;
  }

  /** Fraction of the deploy swing done (0..1). */
  deployProgress(time: number): number {
    if (this.phase === 'deployed') return 1;
    if (this.phase !== 'deploying') return 0;
    return Math.min(1, Math.max(0, (time - this.deployStart) / this.config.deploySeconds));
  }

  /** Bodies that make up the wing so far: the root bracket's panels that have latched. */
  latchedPanels(): number[] {
    return this.slots.slice(0, this.next).map((s) => s.panel);
  }

  /** Whether a body is one of the wing's panels already latched in. */
  isLatched(body: number): boolean {
    const k = this.slots.findIndex((s) => s.panel === body);
    return k >= 0 && k < this.next;
  }

  private sitePose(data: MjData, site: number): Pose {
    return { pos: readV3(data.site_xpos, 3 * site), quat: mat3ToQuat(data.site_xmat, 9 * site) };
  }

  dispose(): void {
    this.vel.delete();
  }
}
