import type { MjData, MjModel, Mujoco } from './mujoco';
import { refreshKinematics, resetToKey } from './mujoco';
import { Servicer } from './servicer';
import { Grapple } from './grapple';
import { JointScript } from './jointScript';
import { DEMOS, type Demo } from './demos';
import { ArmIk } from '../control/ik';
import { AttitudeHold } from '../control/attitude';
import { MotionProfile } from '../control/profile';
import { mat3ToQuat, qexp, qmul, qnormalize, readV3, vadd, vnorm, vscale, vsub, type Quat, type V3 } from '../math';

export interface Pose {
  pos: V3;
  quat: Quat;
}

/** How the player is jogging the tool target right now. */
export interface Jog {
  /** Velocity in the world frame (m/s). */
  linear: V3;
  /** Angular velocity about the tool's own axes (rad/s). */
  angular: V3;
}

/** Physics steps per control update: 4 at 1 kHz is 250 Hz. */
export const IK_EVERY = 4;
/** The tool target is kept within this distance of the shoulder (m): about the arm's reach. */
export const REACH = 1.5;

export type GrabResult = 'drawing' | 'released' | 'not-ready' | 'busy';

/**
 * One run of the simulation, independent of rendering and input. Every control update (250 Hz):
 * the reaction wheels hold the bus's attitude (if enabled); the tool target moves with the player's
 * jog; a motion profile eases a reference toward the target; the IK steers the arm onto the
 * reference. Scripted arm moves bypass the IK. The app and the tests both drive it, one physics step
 * at a time.
 */
export class Session {
  readonly servicer: Servicer;
  readonly ik: ArmIk;
  readonly grapple: Grapple;
  readonly attitude: AttitudeHold;
  /** What the arm actually tracks: the target, approached with limited speed and acceleration. */
  readonly profile = new MotionProfile();
  /** Where the player wants the tool, in the world frame. */
  target: Pose = { pos: [0, 0, 0], quat: [1, 0, 0, 0] };
  jog: Jog = { linear: [0, 0, 0], angular: [0, 0, 0] };
  script: { demo: Demo; run: JointScript } | null = null;
  /** Play a demo once sim time reaches `at`. */
  autoplay: { demo: string; at: number } | null = null;
  private tick = 0;
  private readonly armTargets: number[];

  constructor(
    readonly mj: Mujoco,
    readonly model: MjModel,
    readonly data: MjData,
    readonly startKey = 'ready',
  ) {
    this.servicer = new Servicer(mj, model);
    resetToKey(mj, model, data, startKey);
    this.ik = new ArmIk(mj, model, this.servicer, this.servicer.armTargets(data));
    this.grapple = new Grapple(mj, model, { weld: 'grasp', tool: 'tool', seat: 'seat', fixture: 'grapple' });
    this.attitude = new AttitudeHold(model, this.servicer);
    this.armTargets = new Array(this.servicer.armActuators.length).fill(0);
    this.reset();
  }

  /** Back to the starting keyframe: latch open, target on the tool, hold the starting attitude. */
  reset(): void {
    resetToKey(this.mj, this.model, this.data, this.startKey);
    this.grapple.release(this.data);
    this.ik.sync(this.data);
    this.target = this.toolPose();
    this.profile.reset(this.target.pos, this.target.quat);
    this.attitude.reference = this.attitude.busQuat(this.data);
    this.script = null;
    this.autoplay = null;
    this.tick = 0;
  }

  /** Measured tool pose, from fresh kinematics. */
  toolPose(): Pose {
    refreshKinematics(this.mj, this.model, this.data);
    const s = this.servicer.toolSite;
    return { pos: readV3(this.data.site_xpos, 3 * s), quat: mat3ToQuat(this.data.site_xmat, 9 * s) };
  }

  play(id: string): void {
    const demo = DEMOS.find((d) => d.id === id);
    if (!demo || this.grapple.state === 'drawing') return;
    const start = this.servicer.armTargets(this.data);
    this.script = { demo, run: new JointScript(start, demo.build(start), this.data.time) };
    this.autoplay = null;
  }

  /** Stops a scripted move where it is and hands the arm back to the IK, holding still. */
  cancelScript(): void {
    if (!this.script) return;
    this.script = null;
    this.ik.sync(this.data);
    this.target = this.ik.commandedTool(this.data);
    this.profile.reset(this.target.pos, this.target.quat);
    this.tick = 0;
  }

  /** Capture if the approach is good, or release if holding. */
  grab(): GrabResult {
    const g = this.grapple;
    if (g.state === 'drawing') return 'busy';
    if (g.state === 'latched') {
      g.release(this.data);
      return 'released';
    }
    refreshKinematics(this.mj, this.model, this.data);
    if (!g.capture(this.data)) return 'not-ready';
    this.cancelScript();
    return 'drawing';
  }

  /** Advances one physics step: control first, then MuJoCo. */
  step(): void {
    const { data, mj, model } = this;
    if (this.autoplay && data.time >= this.autoplay.at) this.play(this.autoplay.demo);

    if (this.script) {
      // Scripted moves update the servo targets every step, for smoothness.
      const running = this.script.run.sample(data.time, this.armTargets);
      this.servicer.setArmTargets(data.ctrl, this.armTargets);
      if (!running) this.cancelScript(); // hand back to the IK, holding wherever the script left the tool
    }
    if (this.tick % IK_EVERY === 0) this.controlTick(IK_EVERY * model.opt.timestep);
    this.tick++;
    mj.mj_step(model, data);
  }

  private controlTick(dt: number): void {
    const { data, mj, model, grapple } = this;
    this.attitude.update(data, data.ctrl);
    if (this.script) return;

    refreshKinematics(mj, model, data);
    grapple.update(data);
    if (grapple.state === 'drawing') {
      // The latch is drawing a pin in: head for the seated pose.
      this.target = grapple.drawTarget(data);
    } else {
      const { linear, angular } = this.jog;
      let pos = vadd(this.target.pos, vscale(linear, dt));
      const quat = qnormalize(qmul(this.target.quat, qexp(vscale(angular, dt))));
      // Keep the target within reach of the shoulder.
      const shoulder = readV3(data.xpos, 3 * this.servicer.shoulder);
      const fromShoulder = vsub(pos, shoulder);
      const r = vnorm(fromShoulder);
      if (r > REACH) pos = vadd(shoulder, vscale(fromShoulder, REACH / r));
      this.target = { pos, quat };
    }
    this.profile.advance(this.target, dt);
    this.ik.update(data, this.profile.pos, this.profile.quat);
    this.servicer.setArmTargets(data.ctrl, this.ik.command);
  }
}
