import type { MjData, MjModel } from '../sim/mujoco';
import type { Servicer } from '../sim/servicer';
import { qconj, qlog, qmul, qnormalize, qrotate, readQuat, readV3, vadd, vclamp, vcross, vscale, vsub, type Quat, type V3 } from '../math';

export interface AttitudeSettings {
  /** Inertia the controller assumes for the bus with the arm attached (kg·m², bus axes). */
  inertia: V3;
  /** Commanded turn rate per radian of attitude error (1/s). */
  attitudeGain: number;
  /** How hard the wheels chase the commanded rate (1/s). */
  rateGain: number;
  /** Fastest the controller will slew the bus back (rad/s). */
  maxSlew: number;
  /** Wheel limits: motor torque (N·m) and spin speed relative to the bus (rad/s). */
  maxTorque: number;
  maxSpeed: number;
}

/**
 * Critically damped (attitude gain × rate gain = 0.25 /s², rate gain 1 /s: natural frequency 0.5 rad/s).
 * The inertia is the bus plus the arm in its ready pose, about the bus's centre.
 */
export const DEFAULT_ATTITUDE: AttitudeSettings = {
  inertia: [21, 26, 15],
  attitudeGain: 0.25,
  rateGain: 1.0,
  maxSlew: (2 * Math.PI) / 180,
  maxTorque: 0.2,
  maxSpeed: 600,
};

export interface WheelState {
  /** Motor torque commanded this update (N·m). */
  torque: number;
  /** Spin speed relative to the bus (rad/s), and as a fraction of the limit. */
  speed: number;
  fill: number;
  /** The command was cut back: by the torque limit, or because the wheel is at its speed limit. */
  torqueLimited: boolean;
  speedLimited: boolean;
}

/**
 * Reaction-wheel attitude hold. A cascade: the attitude error (bus frame) sets a desired turn rate,
 * capped at `maxSlew`; the wheels then torque the bus toward that rate. Capping the rate keeps the
 * loop well-behaved when the wheels saturate, instead of winding up and overshooting.
 *
 * Each wheel's motor torque acts on its rotor and, equal and opposite, on the bus, so to push the bus
 * with torque τ the wheels spin the other way. Limits follow mjorbit's wheel model: torque clamped
 * to ±maxTorque, and no torque that would spin a wheel past maxSpeed. (Adapted from mjorbit,
 * Copyright 2026 The mjorbit contributors, Apache License 2.0; see THIRD_PARTY_NOTICES.md.)
 */
export class AttitudeHold {
  enabled = true;
  /** Set by the RCS while its thrusters have the bus: the wheels coast (no torque) until it hands back. */
  suspended = false;
  /** Attitude to hold (w, x, y, z), world frame. */
  reference: Quat = [1, 0, 0, 0];
  readonly wheels: WheelState[];
  private readonly axes: V3[];
  private readonly wheelDofs: number[];
  private readonly rotorInertia: number[];
  private readonly busQpos: number;

  constructor(
    model: MjModel,
    private readonly sv: Servicer,
    private readonly settings: AttitudeSettings = DEFAULT_ATTITUDE,
  ) {
    const jointOf = (body: number) => model.body_jntadr[body];
    this.axes = sv.wheelBodies.map((b) => qrotate(readQuat(model.body_quat, 4 * b), readV3(model.jnt_axis, 3 * jointOf(b))));
    this.wheelDofs = sv.wheelBodies.map((b) => model.jnt_dofadr[jointOf(b)]);
    // Rotor inertia about its spin axis: the largest principal moment of the wheel body.
    this.rotorInertia = sv.wheelBodies.map((b) => Math.max(...readV3(model.body_inertia, 3 * b)));
    this.busQpos = model.jnt_qposadr[model.body_jntadr[sv.bus]];
    this.wheels = sv.wheelBodies.map(() => ({ torque: 0, speed: 0, fill: 0, torqueLimited: false, speedLimited: false }));
  }

  /** Bus attitude right now (w, x, y, z): straight from qpos, no kinematics needed. */
  busQuat(data: MjData): Quat {
    return qnormalize(readQuat(data.qpos, this.busQpos + 3));
  }

  /** Rotation from the bus's attitude to the reference, as a rotation vector in the bus frame (rad). */
  error(data: MjData): V3 {
    return qlog(qmul(qconj(this.busQuat(data)), this.reference));
  }

  /** Bus angular velocity in the bus frame (rad/s). */
  busRate(data: MjData): V3 {
    return readV3(data.qvel, this.sv.busDof + 3);
  }

  /** Total angular momentum stored in the wheels' spin, in the bus frame (N·m·s). */
  wheelMomentum(data: MjData): V3 {
    let h: V3 = [0, 0, 0];
    this.wheelDofs.forEach((d, i) => (h = vadd(h, vscale(this.axes[i], this.rotorInertia[i] * data.qvel[d]))));
    return h;
  }

  /** Computes wheel torques and writes them into `ctrl` (zero while disabled). */
  update(data: MjData, ctrl: Float64Array): void {
    const s = this.settings;
    const qvel = data.qvel;
    let busTorque: V3 = [0, 0, 0];
    if (this.enabled && !this.suspended) {
      const w = this.busRate(data);
      const wantRate = vclamp(vscale(this.error(data), s.attitudeGain), s.maxSlew);
      const rateError = vsub(wantRate, w);
      busTorque = [0, 1, 2].map((k) => s.inertia[k] * s.rateGain * rateError[k]) as V3;
      // Cancel the gyroscopic coupling from the bus's own spin and the wheels' stored momentum.
      const I = s.inertia;
      busTorque = vadd(busTorque, vcross(w, vadd([I[0] * w[0], I[1] * w[1], I[2] * w[2]], this.wheelMomentum(data))));
    }
    // The rotor feels the motor torque; the bus feels the opposite.
    const wanted = this.axes.map((a) => -(busTorque[0] * a[0] + busTorque[1] * a[1] + busTorque[2] * a[2]));
    // Over the limit, scale all three down together so the bus is still pushed in the right direction.
    const worst = Math.max(...wanted.map(Math.abs));
    const scale = worst > s.maxTorque ? s.maxTorque / worst : 1;
    this.sv.wheelActuators.forEach((actuator, i) => {
      const speed = qvel[this.wheelDofs[i]];
      let torque = wanted[i] * scale;
      const speedLimited = (speed >= s.maxSpeed && torque > 0) || (speed <= -s.maxSpeed && torque < 0);
      if (speedLimited) torque = 0;
      ctrl[actuator] = torque || 0; // no negative zero
      this.wheels[i] = { torque, speed, fill: Math.min(1, Math.abs(speed) / s.maxSpeed), torqueLimited: scale < 1, speedLimited };
    });
  }
}
