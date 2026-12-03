import type { MjData, MjModel, Mujoco } from '../sim/mujoco';
import type { Servicer } from '../sim/servicer';
import type { AttitudeHold } from './attitude';
import { qrotate, readQuat, readV3, solveSpd, vadd, vclamp, vcross, vnorm, vscale, vsub, type V3 } from '../math';

export interface RcsSettings {
  /** Thrust of one nozzle (N), and its specific impulse (s), for the propellant it burns. */
  thrust: number;
  isp: number;
  /** Inertia the controller assumes for the bus with the arm attached (kg·m², bus axes). */
  inertia: V3;
  /** Commanded turn rate per radian of attitude error (1/s), its cap (rad/s), and how hard the thrusters chase it (1/s). */
  attitudeGain: number;
  maxRate: number;
  rateGain: number;
  /** Recovery starts past either of these (rad, rad/s) and ends once back inside both of the release values. */
  engageAngle: number;
  engageRate: number;
  releaseAngle: number;
  releaseRate: number;
  /** Unloading the wheels starts above this fill (fraction of their speed limit) and stops below the second. */
  unloadAbove: number;
  unloadBelow: number;
  /** Unloading torque per N·m·s of stored wheel momentum (1/s), and its cap (N·m): gentle enough for the wheels to follow. */
  unloadGain: number;
  unloadTorque: number;
}

export const DEFAULT_RCS: RcsSettings = {
  thrust: 1,
  isp: 220,
  inertia: [21, 26, 15],
  attitudeGain: 0.5,
  maxRate: (5 * Math.PI) / 180,
  rateGain: 2,
  engageAngle: (4 * Math.PI) / 180,
  engageRate: (1.5 * Math.PI) / 180,
  releaseAngle: (0.8 * Math.PI) / 180,
  releaseRate: (0.15 * Math.PI) / 180,
  unloadAbove: 0.6,
  unloadBelow: 0.15,
  unloadGain: 0.05,
  unloadTorque: 0.12,
};

/** off · standby (on, quiet) · recovering (the thrusters have the bus) · unloading (draining the wheels) · fault (a misfire). */
export type RcsMode = 'off' | 'standby' | 'recovering' | 'unloading' | 'fault';

/** One nozzle: where its exhaust leaves and which way it goes (bus frame), and how hard it's firing now (0..1). */
export interface Nozzle {
  exit: V3;
  exhaust: V3;
  throttle: number;
}

const G0 = 9.80665;
/** How far each nozzle's exit sits from its pod's centre along its axis (m): see servicer.xml. */
const EXIT = { side: 0.05, vertical: 0.054 };

/**
 * Reaction control: four pods of four 1 N thrusters on the bus's vertical edges (sites `rcs_1`…
 * in the MJCF). Unlike the reaction wheels, which only move momentum around inside the spacecraft,
 * thrusters push on it from outside, so they can stop a tumble the wheels can't and drain wheels that
 * have filled up.
 *
 * Each pod's opposing nozzles act as one two-way thruster: four sideways (about the bus's z axis) and
 * four up/down. For a wanted torque the eight are set by the least-squares (pseudo-inverse) solution
 * with zero net force, which for this layout is a set of pure couples; if any would need more than
 * full thrust, all are scaled back together so the torque keeps its direction. Throttles are averages
 * over each 4 ms control update, as pulse-width-modulated thrusters would deliver.
 *
 * Switched on, it stays quiet while the bus is near its attitude (the wheels do the fine work), takes
 * over to recover once the error or the turn rate passes the engage limits, hands back once both are
 * small again, and unloads the wheels when they get full. Everything it pushes is booked, so the
 * momentum check can still balance.
 */
export class ReactionControl {
  enabled = false;
  mode: RcsMode = 'off';
  readonly nozzles: Nozzle[] = [];
  /** Total impulse the nozzles have delivered since reset (N·s), and the propellant that took (kg). */
  totalImpulse = 0;
  get propellant(): number {
    return this.totalImpulse / (this.settings.isp * G0);
  }
  /** Torque the thrusters put on the bus this update (bus frame, N·m). */
  torque: V3 = [0, 0, 0];

  /** Two-way thrusters: force direction for positive throttle (bus frame), the point it acts through, and its two nozzles. */
  private readonly thrusters: { dir: V3; at: V3; plus: number; minus: number }[] = [];
  /** Pseudo-inverse of the 6 × n wrench map: throttles for a wanted (torque, force). Row-major n × 6. */
  private readonly pinv: Float64Array;
  private readonly busQpos: number;
  private fault: { torque: V3; until: number } | null = null;
  /** Wrench on the bus (world frame, at its centre of mass) held until the next update. */
  private force: V3 = [0, 0, 0];
  private pureTorque: V3 = [0, 0, 0];
  private closed = { linear: [0, 0, 0] as V3, angular: [0, 0, 0] as V3 };
  private open: { start: number; force: V3; leverTorque: V3; pureTorque: V3 } | null = null;

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    private readonly sv: Servicer,
    private readonly attitude: AttitudeHold,
    readonly settings: RcsSettings = DEFAULT_RCS,
  ) {
    const siteObj = mj.mjtObj.mjOBJ_SITE.value;
    const com = readV3(model.body_ipos, 3 * sv.bus);
    for (let s = 0; s < model.nsite; s++) {
      if (!/^rcs_\d+$/.test(mj.mj_id2name(model, siteObj, s)) || model.site_bodyid[s] !== sv.bus) continue;
      const at = vsub(readV3(model.site_pos, 3 * s), com);
      const q = readQuat(model.site_quat, 4 * s);
      for (const [axis, exit] of [
        [qrotate(q, [0, 1, 0]), EXIT.side],
        [qrotate(q, [0, 0, 1]), EXIT.vertical],
      ] as [V3, number][]) {
        // Positive throttle pushes the bus along +axis: the nozzle on the −axis side fires.
        const plus = this.nozzles.push({ exit: vadd(at, vscale(axis, -exit)), exhaust: vscale(axis, -1), throttle: 0 }) - 1;
        const minus = this.nozzles.push({ exit: vadd(at, vscale(axis, exit)), exhaust: axis, throttle: 0 }) - 1;
        this.thrusters.push({ dir: axis, at, plus, minus });
      }
    }
    if (this.thrusters.length < 6) throw new Error('The model needs RCS pods (sites rcs_1, rcs_2, …) on the bus');
    this.busQpos = model.jnt_qposadr[model.body_jntadr[sv.bus]];
    this.pinv = this.pseudoInverse();
  }

  /** B⁺ = Bᵀ (B Bᵀ)⁻¹ for the wrench map B (rows: torque x y z, force x y z; one column per thruster at full thrust). */
  private pseudoInverse(): Float64Array {
    const n = this.thrusters.length;
    const T = this.settings.thrust;
    const B = new Float64Array(6 * n);
    this.thrusters.forEach((t, j) => {
      const tau = vcross(t.at, t.dir);
      for (let k = 0; k < 3; k++) {
        B[k * n + j] = tau[k] * T;
        B[(k + 3) * n + j] = t.dir[k] * T;
      }
    });
    const pinv = new Float64Array(n * 6);
    for (let col = 0; col < 6; col++) {
      const BBt = new Float64Array(36);
      for (let r = 0; r < 6; r++) for (let c = 0; c < 6; c++) for (let j = 0; j < n; j++) BBt[r * 6 + c] += B[r * n + j] * B[c * n + j];
      const e = new Float64Array(6);
      e[col] = 1;
      const y = solveSpd(BBt, e, 6); // column `col` of (B Bᵀ)⁻¹
      for (let j = 0; j < n; j++) {
        let s = 0;
        for (let r = 0; r < 6; r++) s += B[r * n + j] * y[r];
        pinv[j * 6 + col] = s;
      }
    }
    return pinv;
  }

  reset(): void {
    this.mode = this.enabled ? 'standby' : 'off';
    this.totalImpulse = 0;
    this.torque = [0, 0, 0];
    this.force = [0, 0, 0];
    this.pureTorque = [0, 0, 0];
    this.fault = null;
    this.closed = { linear: [0, 0, 0], angular: [0, 0, 0] };
    this.open = null;
    for (const n of this.nozzles) n.throttle = 0;
    this.attitude.suspended = false;
  }

  /** A stuck valve: fires whatever makes `torque` (bus frame, N·m) for `seconds`, on or off. For the training. */
  misfire(torque: V3, seconds: number, now: number): void {
    this.fault = { torque, until: now + seconds };
  }

  /** Whether any nozzle is firing. */
  get firing(): boolean {
    return this.nozzles.some((n) => n.throttle > 0.005);
  }

  /**
   * Decides what the thrusters do over the next control update and sets their throttles. Runs before
   * the wheels' update (it tells them to stand down while it recovers the bus); needs only qpos/qvel.
   */
  update(data: MjData, dt: number): void {
    const s = this.settings;
    const att = this.attitude;
    let torque: V3 = [0, 0, 0];
    att.suspended = false;
    if (!this.enabled) {
      this.mode = 'off';
    } else {
      const error = att.error(data);
      const w = att.busRate(data);
      if (this.mode === 'recovering') {
        if (vnorm(error) < s.releaseAngle && vnorm(w) < s.releaseRate) this.mode = 'standby';
      } else if (vnorm(error) > s.engageAngle || vnorm(w) > s.engageRate) {
        this.mode = 'recovering';
      }
      if (this.mode === 'recovering') {
        // Same cascade as the wheels, but quicker and with far more torque.
        const wantRate = vclamp(vscale(error, s.attitudeGain), s.maxRate);
        const rateError = vsub(wantRate, w);
        const I = s.inertia;
        torque = [0, 1, 2].map((k) => I[k] * s.rateGain * rateError[k]) as V3;
        torque = vadd(torque, vcross(w, vadd([I[0] * w[0], I[1] * w[1], I[2] * w[2]], att.wheelMomentum(data))));
        att.suspended = true; // the thrusters have the bus; the wheels coast
      } else {
        const fill = Math.max(...att.wheels.map((wh) => wh.fill));
        const unload = att.enabled && (this.mode === 'unloading' ? fill > s.unloadBelow : fill > s.unloadAbove);
        this.mode = unload ? 'unloading' : 'standby';
        // A gentle push against the wheels' stored momentum: the wheels hold the attitude against it,
        // and in doing so slow down.
        if (unload) torque = vclamp(vscale(att.wheelMomentum(data), -s.unloadGain), s.unloadTorque);
      }
    }
    if (this.fault) {
      if (data.time < this.fault.until) {
        torque = vadd(torque, this.fault.torque);
        if (!this.enabled) this.mode = 'fault';
      } else this.fault = null;
    }
    this.allocate(torque, dt);
  }

  /** Throttles for `torque` (bus frame) with no net force; sets the nozzles and the wrench to apply. */
  private allocate(torque: V3, dt: number): void {
    const n = this.thrusters.length;
    const u = new Float64Array(n);
    let worst = 0;
    if (vnorm(torque) > 1e-9) {
      for (let j = 0; j < n; j++) {
        let x = 0;
        for (let k = 0; k < 3; k++) x += this.pinv[j * 6 + k] * torque[k];
        u[j] = x;
        worst = Math.max(worst, Math.abs(x));
      }
    }
    const scale = worst > 1 ? 1 / worst : 1;
    const T = this.settings.thrust;
    let force: V3 = [0, 0, 0];
    let tau: V3 = [0, 0, 0];
    for (const nz of this.nozzles) nz.throttle = 0;
    this.thrusters.forEach((t, j) => {
      const x = u[j] * scale;
      if (x === 0) return;
      this.nozzles[x > 0 ? t.plus : t.minus].throttle = Math.abs(x);
      const f = vscale(t.dir, x * T);
      force = vadd(force, f);
      tau = vadd(tau, vcross(t.at, f));
      this.totalImpulse += Math.abs(x) * T * dt;
    });
    this.torque = tau;
    // Kept in the bus frame until apply(), which turns them into the world frame.
    this.force = force;
    this.pureTorque = tau;
  }

  /**
   * Adds the thrusters' wrench to the bus in `xfrc_applied` (world frame, at the bus's centre of mass),
   * to hold until the next update, and closes the books on the previous update's: its wrench was
   * constant, but the lever arm from the system's centre of mass to the bus moved, so the momentum it
   * added is taken with the lever at both ends (the trapezoid rule). Call after anything else that
   * writes `xfrc_applied` this update.
   */
  apply(data: MjData): void {
    const idle = vnorm(this.force) === 0 && vnorm(this.pureTorque) === 0;
    if (idle && !this.open) return;
    const { mj, model } = this;
    mj.mj_kinematics(model, data);
    mj.mj_comPos(model, data);
    const b = this.sv.bus;
    const lever: V3 = vsub(readV3(data.xipos, 3 * b), readV3(data.subtree_com, 0));
    const q = readQuat(data.qpos, this.busQpos + 3);
    const force = qrotate(q, this.force);
    const pure = qrotate(q, this.pureTorque);
    const now = data.time;
    if (this.open) {
      const length = now - this.open.start;
      const end = vcross(lever, this.open.force);
      this.closed = {
        linear: vadd(this.closed.linear, vscale(this.open.force, length)),
        angular: vadd(this.closed.angular, vadd(vscale(vadd(this.open.leverTorque, end), length / 2), vscale(this.open.pureTorque, length))),
      };
    }
    this.open = idle ? null : { start: now, force, leverTorque: vcross(lever, force), pureTorque: pure };
    if (idle) return;
    const x = data.xfrc_applied;
    for (let k = 0; k < 3; k++) {
      x[6 * b + k] += force[k];
      x[6 * b + 3 + k] += pure[k];
    }
  }

  /**
   * Momentum the thrusters have added since reset, as of `now`: N·s, and N·m·s about the system's
   * centre of mass. The update in progress counts pro rata.
   */
  impulse(now: number): { linear: V3; angular: V3 } {
    if (!this.open) return { linear: [...this.closed.linear], angular: [...this.closed.angular] };
    const elapsed = Math.max(0, now - this.open.start);
    return {
      linear: vadd(this.closed.linear, vscale(this.open.force, elapsed)),
      angular: vadd(this.closed.angular, vscale(vadd(this.open.leverTorque, this.open.pureTorque), elapsed)),
    };
  }
}
