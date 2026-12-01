import type { MjData, MjModel, Mujoco } from './mujoco';
import { refreshKinematics, resetToKey } from './mujoco';
import { Servicer } from './servicer';
import { Grapple } from './grapple';
import { JointScript, type Waypoint } from './jointScript';
import { DEMOS } from './demos';
import { WingAssembly, type Pose } from './wing';
import { Mission } from './mission';
import type { WingConfig } from './level';
import { LEO_400, OrbitalCoupling, type OrbitSpec } from './orbit';
import { ArmIk } from '../control/ik';
import { AttitudeHold } from '../control/attitude';
import { MotionProfile } from '../control/profile';
import { mat3ToQuat, qexp, qmul, qnormalize, readV3, vadd, vnorm, vscale, vsub, type V3 } from '../math';

export type { Pose };

/** How the player is jogging the tool target right now. */
export interface Jog {
  /** Velocity in the world frame (m/s). */
  linear: V3;
  /** Angular velocity about the tool's own axes (rad/s). */
  angular: V3;
}

/** A scripted arm move. Locked ones (the arm stowing itself) ignore the player until they finish. */
export interface ScriptRun {
  id: string;
  label: string;
  run: JointScript;
  locked: boolean;
}

/** Physics steps per control update: 4 at 1 kHz is 250 Hz. */
export const IK_EVERY = 4;
/** The tool target is kept within this distance of the shoulder (m): about the arm's reach. */
export const REACH = 1.5;

export type GrabResult = 'drawing' | 'released' | 'not-ready' | 'busy';

/**
 * One run of the simulation, independent of rendering and input. Every control update (250 Hz):
 * the reaction wheels hold the bus's attitude (if enabled); the mission rules are checked; the tool
 * target moves with the player's jog; a motion profile eases a reference toward the target; the IK
 * steers the arm onto the reference. The grapple and, in a level with a wing, the wing's assembly
 * sequence take over the target when they're drawing something in. Scripted arm moves bypass the IK.
 * With the orbital terms on, every body also feels the differential gravity and gravity-gradient
 * torque of a 400 km orbit (see orbit.ts). The app and the tests both drive it, one physics step at a time.
 */
export class Session {
  readonly servicer: Servicer;
  readonly ik: ArmIk;
  readonly grapple: Grapple;
  readonly attitude: AttitudeHold;
  readonly wing: WingAssembly | null;
  readonly mission: Mission;
  /** Orbital mechanics: off is plain zero-g. */
  readonly orbit: OrbitalCoupling;
  /** What the arm actually tracks: the target, approached with limited speed and acceleration. */
  readonly profile = new MotionProfile();
  /** Where the player wants the tool, in the world frame. */
  target: Pose = { pos: [0, 0, 0], quat: [1, 0, 0, 0] };
  jog: Jog = { linear: [0, 0, 0], angular: [0, 0, 0] };
  script: ScriptRun | null = null;
  /** Play a demo once sim time reaches `at`. */
  autoplay: { demo: string; at: number } | null = null;
  readonly startKey: string;
  /** Stowed for the wing's deploy: the servos hold the stow pose and the IK stays off until reset. */
  private parked = false;
  private tick = 0;
  private readonly armTargets: number[];

  constructor(
    readonly mj: Mujoco,
    readonly model: MjModel,
    readonly data: MjData,
    options: { startKey?: string; wing?: WingConfig; orbit?: OrbitSpec } = {},
  ) {
    this.startKey = options.startKey ?? 'ready';
    this.servicer = new Servicer(mj, model);
    resetToKey(mj, model, data, this.startKey);
    this.ik = new ArmIk(mj, model, this.servicer, this.servicer.armTargets(data));
    this.grapple = new Grapple(mj, model, { tool: 'tool', seat: 'seat' });
    this.attitude = new AttitudeHold(model, this.servicer);
    this.wing = options.wing ? new WingAssembly(mj, model, this.grapple, options.wing) : null;
    this.mission = new Mission(mj, model);
    this.orbit = new OrbitalCoupling(mj, model, options.orbit ?? LEO_400);
    this.armTargets = new Array(this.servicer.armActuators.length).fill(0);
    this.reset();
  }

  /**
   * Back to the starting keyframe: latches open, target on the tool, hold the starting attitude. In
   * orbit, the chief starts over at the system's centre of mass, with Earth straight down (−z).
   */
  reset(): void {
    resetToKey(this.mj, this.model, this.data, this.startKey);
    this.orbit.reset(this.data);
    this.grapple.release(this.data);
    this.grapple.disabled.clear();
    this.wing?.reset();
    this.mission.reset();
    this.ik.sync(this.data);
    this.target = this.toolPose();
    this.profile.reset(this.target.pos, this.target.quat);
    this.attitude.reference = this.attitude.busQuat(this.data);
    this.script = null;
    this.autoplay = null;
    this.parked = false;
    this.tick = 0;
  }

  /** Measured tool pose, from fresh kinematics. */
  toolPose(): Pose {
    refreshKinematics(this.mj, this.model, this.data);
    const s = this.servicer.toolSite;
    return { pos: readV3(this.data.site_xpos, 3 * s), quat: mat3ToQuat(this.data.site_xmat, 9 * s) };
  }

  /** Folded away for the wing's deploy: the servos hold the stow pose until reset. */
  get stowed(): boolean {
    return this.parked;
  }

  /** Whether the player can steer the arm right now (not while the wing sequence or a locked script has it). */
  get armFree(): boolean {
    const phase = this.wing?.phase;
    return !this.parked && !this.script?.locked && phase !== 'seating' && phase !== 'stowing' && this.grapple.state !== 'drawing';
  }

  play(id: string): void {
    const demo = DEMOS.find((d) => d.id === id);
    if (!demo || !this.armFree) return;
    const start = this.servicer.armTargets(this.data);
    this.runScript({ id: demo.id, label: demo.label, waypoints: demo.build(start), locked: false });
    this.autoplay = null;
  }

  /** Stops an unlocked scripted move where it is and hands the arm back to the IK, holding still. */
  cancelScript(): void {
    if (!this.script || this.script.locked) return;
    this.endScript();
  }

  /** Capture if the approach is good, or release if holding. */
  grab(): GrabResult {
    const g = this.grapple;
    if (!this.armFree || this.script) return 'busy';
    if (g.state === 'latched') {
      g.release(this.data);
      return 'released';
    }
    refreshKinematics(this.mj, this.model, this.data);
    if (!g.capture(this.data)) return 'not-ready';
    return 'drawing';
  }

  /** Turns the orbital terms on or off, from the next step. (The app restarts the run when it does.) */
  setOrbit(on: boolean): void {
    this.orbit.setEnabled(this.data, on);
  }

  /**
   * Advances one physics step: control first (and, every fourth step, the orbital forces), then
   * MuJoCo, then the chief's orbit.
   */
  step(): void {
    const { data, mj, model } = this;
    if (this.autoplay && data.time >= this.autoplay.at) this.play(this.autoplay.demo);

    if (this.script) {
      // Scripted moves update the servo targets every step, for smoothness.
      const running = this.script.run.sample(data.time, this.armTargets);
      this.servicer.setArmTargets(data.ctrl, this.armTargets);
      if (!running) this.endScript();
    }
    if (this.tick % IK_EVERY === 0) {
      this.controlTick(IK_EVERY * model.opt.timestep);
      this.orbit.update(data);
    }
    this.tick++;
    mj.mj_step(model, data);
    this.orbit.afterStep(model.opt.timestep);
  }

  private runScript(spec: { id: string; label: string; waypoints: Waypoint[]; locked: boolean }): void {
    const start = this.servicer.armTargets(this.data);
    // A continuous joint (the tool roll) takes the shorter way round to each waypoint, rather than
    // unwinding every turn it has made since the start.
    let prev = start;
    const waypoints = spec.waypoints.map((w) => {
      const q = w.q.map((x, j) => {
        if (Number.isFinite(this.servicer.armRange[j][0])) return x;
        return x + 2 * Math.PI * Math.round((prev[j] - x) / (2 * Math.PI));
      });
      prev = q;
      return { ...w, q };
    });
    this.script = { id: spec.id, label: spec.label, run: new JointScript(start, waypoints, this.data.time), locked: spec.locked };
  }

  private endScript(): void {
    const wasStow = this.script?.id === 'stow';
    this.script = null;
    this.ik.sync(this.data);
    this.target = this.ik.commandedTool(this.data);
    this.profile.reset(this.target.pos, this.target.quat);
    this.tick = 0;
    if (wasStow) {
      this.parked = true;
      this.wing?.startDeploy(this.data.time);
    }
  }

  private controlTick(dt: number): void {
    const { data, mj, model, grapple, wing } = this;
    this.attitude.update(data, data.ctrl);
    this.mission.update(
      data,
      {
        attitudeErrorDeg: (vnorm(this.attitude.error(data)) * 180) / Math.PI,
        wheelFill: Math.max(...this.attitude.wheels.map((w) => w.fill)),
        complete: wing?.phase === 'deployed',
        ignoreContact: (b1, b2) => this.floating(b1) && this.floating(b2),
      },
      dt,
    );
    if (this.script) return;

    refreshKinematics(mj, model, data);
    grapple.update(data);
    if (wing && wing.update(data, data.ctrl) === 'stow') {
      const { stowPose, stowSeconds } = wing.config;
      this.runScript({ id: 'stow', label: 'Stow', waypoints: [{ q: stowPose, seconds: stowSeconds }], locked: true });
      return;
    }
    if (this.parked) return;
    if (grapple.state === 'drawing') {
      // The latch is drawing a pin in: head for the seated pose.
      this.target = grapple.drawTarget(data);
    } else if (wing?.phase === 'seating') {
      // A panel is being drawn into its slot: steer the tool so the panel sits exactly there.
      this.target = wing.seatTarget(data, this.servicer.toolSite);
    } else if (this.armFree) {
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

  /** A grapple target's body drifting free: not held and not yet latched into the wing. */
  private floating(body: number): boolean {
    return this.grapple.targets.some((g) => g.body === body) && this.grapple.heldBody !== body && !this.wing?.isLatched(body);
  }
}
