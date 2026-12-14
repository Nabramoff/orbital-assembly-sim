import type { MjData, MjModel, Mujoco } from './mujoco';
import { requireId } from './servicer';
import { closeWeldHere, type Grapple } from './grapple';
import type { AssemblyConfig } from './level';
import { mat3ToQuat, qangle, qconj, qmul, qrotate, readQuat, readV3, vadd, vdot, vnorm, vsub, type Quat, type V3 } from '../math';

export interface Pose {
  pos: V3;
  quat: Quat;
}

export const compose = (a: Pose, b: Pose): Pose => ({ pos: vadd(a.pos, qrotate(a.quat, b.pos)), quat: qmul(a.quat, b.quat) });
export const invert = (a: Pose): Pose => {
  const q = qconj(a.quat);
  return { pos: qrotate(q, [-a.pos[0], -a.pos[1], -a.pos[2]]), quat: q };
};

/** assembling: waiting for the next panel to be brought to its bay · seating: drawing it in · complete: all in. */
export type AssemblyPhase = 'assembling' | 'seating' | 'complete';

export interface BayAlignment {
  /** Between the held panel's centre and its bay (m), and between their orientations (°). */
  distance: number;
  angleDeg: number;
  /** Relative speed (m/s) and turn rate (°/s). */
  speed: number;
  rateDeg: number;
  ready: boolean;
  /** The held panel's mount and its bay (world): they have to meet, position and orientation both. */
  mount: Pose;
  bay: Pose;
  /** Mount to bay (m, world frame). */
  offset: V3;
  /** The mount's velocity relative to the bay's (m/s, world). */
  relVelocity: V3;
  /** How fast the gap is closing (m/s), positive when closing. */
  closing: number;
  /** The bay's own motion (world): its velocity (m/s) and the bus's spin (rad/s). */
  bayVelocity: V3;
  baySpin: V3;
}

/** Seated within this distance (m) and angle (rad), the latch closes. */
const SEAT_TOLERANCE = 0.0015;
const SEAT_ANGLE = 0.01;
const SEAT_TIMEOUT = 10;

/**
 * Putting panels into bays, in order. Bring the next panel, held by the arm, so it lines up with its
 * bay; inside the latch envelope the arm draws it in, and the latch weld closes at the exact pose the
 * two are in (unstretched, so momentum stays clean, as with the grapple). The grip lets go and the
 * next bay opens. Once the last panel is in, the level is complete.
 */
export class Assembly {
  phase: AssemblyPhase = 'assembling';
  /** The bay to fill next (0-based); equals the bay count once all are filled. */
  next = 0;
  private readonly bays: { panel: number; latch: number; baySite: number; mountSite: number; target: number }[];
  private readonly vel;
  private seatStart = 0;

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    private readonly grapple: Grapple,
    readonly config: AssemblyConfig,
  ) {
    this.bays = config.bays.map((s) => {
      const panel = requireId(mj, model, 'mjOBJ_BODY', s.panel);
      const target = grapple.targets.findIndex((t) => t.body === panel);
      if (target < 0) throw new Error(`Panel "${s.panel}" has no grapple pin`);
      grapple.targets[target].key = config.panelKey;
      return {
        panel,
        latch: requireId(mj, model, 'mjOBJ_EQUALITY', s.latch),
        baySite: requireId(mj, model, 'mjOBJ_SITE', s.baySite),
        mountSite: requireId(mj, model, 'mjOBJ_SITE', s.mountSite),
        target,
      };
    });
    this.vel = new mj.DoubleBuffer(6);
  }

  get count(): number {
    return this.bays.length;
  }

  /** The bays in order: each one's panel (its grapple target), what to call the panel, and the bay. */
  get order(): readonly { target: number; label: string; bay: string; panel: number; baySite: number }[] {
    return this.bays.map((s, k) => ({ target: s.target, label: this.config.bays[k].label, bay: this.config.bays[k].bay, panel: s.panel, baySite: s.baySite }));
  }

  /** Body id of the panel the next bay wants, or −1 when all are in. */
  get nextPanel(): number {
    return this.next < this.bays.length ? this.bays[this.next].panel : -1;
  }

  /** Grapple target index of the panel the next bay wants, or −1. */
  get nextTarget(): number {
    return this.next < this.bays.length ? this.bays[this.next].target : -1;
  }

  /** Whether the arm is holding the panel the next bay wants. */
  holdingNext(): boolean {
    return this.next < this.bays.length && this.grapple.heldBody === this.bays[this.next].panel;
  }

  reset(): void {
    this.phase = 'assembling';
    this.next = 0;
    this.onlyNextGrabbable();
  }

  /** The panels go in in order, so only the one the next bay wants can be grabbed. */
  private onlyNextGrabbable(): void {
    this.bays.forEach((s, k) => (k === this.next ? this.grapple.disabled.delete(s.target) : this.grapple.disabled.add(s.target)));
  }

  /** The next bay's frame in the world, and the pose the panel's body takes once latched there. */
  bayPose(data: MjData): { bay: Pose; panel: Pose } | null {
    if (this.next >= this.bays.length) return null;
    const s = this.bays[this.next];
    const bay = this.sitePose(data, s.baySite);
    const mount: Pose = { pos: readV3(this.model.site_pos, 3 * s.mountSite), quat: readQuat(this.model.site_quat, 4 * s.mountSite) };
    return { bay, panel: compose(bay, invert(mount)) };
  }

  /** The next panel's centre and its bay's, in the world; null once all are in. */
  bayPoints(data: MjData): { mount: V3; bay: V3 } | null {
    if (this.next >= this.bays.length) return null;
    const s = this.bays[this.next];
    return { mount: readV3(data.site_xpos, 3 * s.mountSite), bay: readV3(data.site_xpos, 3 * s.baySite) };
  }

  /** The held panel's centre and its bay, as poses (for the alignment readout); null unless holding the right panel. */
  bayFrames(data: MjData): { mount: Pose; bay: Pose } | null {
    if (!this.holdingNext()) return null;
    const s = this.bays[this.next];
    return { mount: this.sitePose(data, s.mountSite), bay: this.sitePose(data, s.baySite) };
  }

  /** How the held panel lines up with its bay; null unless holding the right panel. */
  alignment(data: MjData): BayAlignment | null {
    if (!this.holdingNext()) return null;
    const s = this.bays[this.next];
    const mount = this.sitePose(data, s.mountSite);
    const bay = this.sitePose(data, s.baySite);
    const offset = vsub(bay.pos, mount.pos);
    const distance = vnorm(offset);
    const angleDeg = (qangle(mount.quat, bay.quat) * 180) / Math.PI;
    const site = this.mj.mjtObj.mjOBJ_SITE.value;
    this.mj.mj_objectVelocity(this.model, data, site, s.mountSite, this.vel, 0);
    const a = Array.from(this.vel.GetView() as Float64Array);
    this.mj.mj_objectVelocity(this.model, data, site, s.baySite, this.vel, 0);
    const b = Array.from(this.vel.GetView() as Float64Array);
    const rateDeg = (vnorm([a[0] - b[0], a[1] - b[1], a[2] - b[2]]) * 180) / Math.PI;
    const relVelocity: V3 = [a[3] - b[3], a[4] - b[4], a[5] - b[5]];
    const speed = vnorm(relVelocity);
    const closing = distance > 1e-4 ? vdot(relVelocity, offset) / distance : 0;
    const e = this.config.latch;
    return {
      distance,
      angleDeg,
      speed,
      rateDeg,
      ready: distance <= e.distance && angleDeg <= e.angleDeg && speed <= e.speed && rateDeg <= e.rateDeg,
      mount,
      bay,
      offset,
      relVelocity,
      closing,
      bayVelocity: [b[3], b[4], b[5]],
      baySpin: [b[0], b[1], b[2]],
    };
  }

  /** Tool pose that puts the held panel exactly in its bay, given how the tool holds it now. */
  seatTarget(data: MjData, toolSite: number): Pose {
    const s = this.bays[this.next];
    const tool = this.sitePose(data, toolSite);
    const panel: Pose = { pos: readV3(data.xpos, 3 * s.panel), quat: readQuat(data.xquat, 4 * s.panel) };
    const grip = compose(invert(tool), panel); // the panel in the tool's frame
    return compose(this.bayPose(data)!.panel, invert(grip));
  }

  /**
   * Advances the sequence. Needs current positions and velocities. Returns 'latched' on the update
   * a panel latches (and 'complete' if it was the last), otherwise nothing.
   */
  update(data: MjData): 'latched' | 'complete' | null {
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
      const s = this.bays[this.next];
      const mount = this.sitePose(data, s.mountSite);
      const bay = this.sitePose(data, s.baySite);
      if (vnorm(vsub(mount.pos, bay.pos)) <= SEAT_TOLERANCE && qangle(mount.quat, bay.quat) <= SEAT_ANGLE) {
        closeWeldHere(this.mj, this.model, data, s.latch);
        this.grapple.release(data);
        this.next++;
        this.onlyNextGrabbable();
        this.phase = this.next === this.bays.length ? 'complete' : 'assembling';
        return this.phase === 'complete' ? 'complete' : 'latched';
      }
      const a = this.alignment(data);
      if (!a || a.distance > this.config.latch.distance * 2 || data.time - this.seatStart > SEAT_TIMEOUT) this.phase = 'assembling';
    }
    return null;
  }

  /** Bodies already latched into their bays. */
  latchedPanels(): number[] {
    return this.bays.slice(0, this.next).map((s) => s.panel);
  }

  /** Whether a body is one of the panels already latched in. */
  isLatched(body: number): boolean {
    const k = this.bays.findIndex((s) => s.panel === body);
    return k >= 0 && k < this.next;
  }

  private sitePose(data: MjData, site: number): Pose {
    return { pos: readV3(data.site_xpos, 3 * site), quat: mat3ToQuat(data.site_xmat, 9 * site) };
  }

  dispose(): void {
    this.vel.delete();
  }
}
