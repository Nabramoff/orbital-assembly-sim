import type { MjData, MjModel, Mujoco } from './mujoco';
import { refreshKinematics, resetToKey } from './mujoco';
import { Servicer } from './servicer';
import { Grapple, type LatchState } from './grapple';
import { JointScript, type Waypoint } from './jointScript';
import { DEMOS } from './demos';
import { Assembly, compose, invert, type Pose } from './assembly';
import { Mission } from './mission';
import type { AssemblyConfig } from './level';
import { LEO_400, OrbitalCoupling, type OrbitSpec } from './orbit';
import { ArmIk } from '../control/ik';
import { AttitudeHold } from '../control/attitude';
import { ReactionControl } from '../control/rcs';
import { MotionProfile, type ProfileState } from '../control/profile';
import { jogPose, MATCH, MatchRotation } from '../control/matchRotation';
import { mat3ToQuat, readQuat, readV3, vadd, vnorm, vscale, vsub, type Quat, type V3 } from '../math';

export type { Pose };

/**
 * A moment of a run, saved whole: the physics (every body's pose and velocity, the wheels, the
 * drifting panels, the servo targets) and what the controllers carry from one update to the next
 * (the tool target, the motion profile, the attitude to hold). Restored, the run carries on exactly
 * as if it had been flown there.
 */
export interface SessionSnapshot {
  time: number;
  qpos: number[];
  qvel: number[];
  ctrl: number[];
  act: number[];
  /** Physics steps since the last control update (0 when the next step runs one). */
  phase: number;
  target: Pose;
  home: Pose;
  profile: ProfileState;
  attitudeReference: Quat;
}

const clonePose = (p: Pose): Pose => ({ pos: [...p.pos], quat: [...p.quat] });

/** How the player is jogging the tool target right now. */
export interface Jog {
  /** Velocity in the world frame (m/s). */
  linear: V3;
  /** Angular velocity about the tool's own axes (rad/s). */
  angular: V3;
}

/** A scripted arm move. Locked ones ignore the player until they finish. */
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
/** on, off: Match Rotation switched · far: too far from the pin to start · busy: the grip is closed or closing · none: nothing to match. */
export type MatchResult = 'on' | 'off' | 'far' | 'busy' | 'none';

/**
 * What a run is for, checked every control update after the latches: Mission 1's bays all filled,
 * or Mission 2's satellite caught and brought to rest. Done once `complete` is true.
 */
export interface Objective {
  readonly complete: boolean;
  /** Back to the start of a run. */
  reset(): void;
  /** One control update of `dt` seconds. */
  update(dt: number): void;
}

/** Mission 1's objective: every bay has its panel. */
const bayObjective = (assembly: Assembly): Objective => ({
  get complete() {
    return assembly.phase === 'complete';
  },
  reset() {},
  update() {},
});

export interface SessionOptions {
  startKey?: string;
  /** Bays to fill (Mission 1). With no `objective`, filling them all is the objective. */
  assembly?: AssemblyConfig;
  /** The run's objective, if it isn't filling bays (made once the session's parts exist). */
  objective?: (session: Session) => Objective;
  /** Match Rotation (Y): the tool target can ride along with a moving pin. */
  matchRotation?: boolean;
  /**
   * Holding a target that flew free before it was caught, the arm holds it still relative to the
   * bus, rather than at a place in space: the two become one spacecraft (Mission 2).
   */
  holdInBusFrame?: boolean;
  orbit?: OrbitSpec;
}

/**
 * One run of the simulation, independent of rendering and input. Every control update (250 Hz):
 * the RCS decides whether its thrusters take the bus; the reaction wheels hold the bus's attitude (if
 * enabled, and unless the thrusters have it); the mission rules are checked; the tool target moves
 * with the player's jog; a motion profile eases a reference toward the target; the IK steers the arm
 * onto the reference. The grapple and, in a level with bays to fill, the assembly take over the
 * target when they're drawing something in; Match Rotation, where a mission has it, carries the
 * target along with a moving pin. Scripted arm moves bypass the IK. With the orbital terms
 * on, every body also feels the differential gravity and gravity-gradient torque of a 400 km orbit
 * (see orbit.ts). The app and the tests both drive it, one physics step at a time.
 */
export class Session {
  readonly servicer: Servicer;
  readonly ik: ArmIk;
  readonly grapple: Grapple;
  readonly attitude: AttitudeHold;
  readonly rcs: ReactionControl;
  readonly assembly: Assembly | null;
  readonly mission: Mission;
  /** What the run is for (null: nothing ends it but a failure). */
  readonly objective: Objective | null;
  /** Match Rotation, where the mission has it. */
  readonly match: MatchRotation | null;
  /** Orbital mechanics: off is plain zero-g. */
  readonly orbit: OrbitalCoupling;
  /** What the arm actually tracks: the target, approached with limited speed and acceleration. */
  readonly profile = new MotionProfile();
  /** Where the player wants the tool, in the world frame. */
  target: Pose = { pos: [0, 0, 0], quat: [1, 0, 0, 0] };
  /** The tool's pose at the start: the arm's ready pose, out in front of the bus. */
  home: Pose = { pos: [0, 0, 0], quat: [1, 0, 0, 0] };
  jog: Jog = { linear: [0, 0, 0], angular: [0, 0, 0] };
  script: ScriptRun | null = null;
  /**
   * Something flying the arm in the player's place (the training, or a test's autopilot): updated
   * each control update, after the latches and before the target moves, steering it as the player's
   * keys would. A reset drops it.
   */
  pilot: { update(): void } | null = null;
  readonly startKey: string;
  private tick = 0;
  private readonly armTargets: number[];
  private readonly holdInBusFrame: boolean;
  /** While holding a caught free flyer (`holdInBusFrame`): the bus's pose at the last update, to carry the target with it. */
  private busFrame: Pose | null = null;
  /** The grip at the last update, to notice it change. */
  private grip: LatchState = 'open';

  constructor(
    readonly mj: Mujoco,
    readonly model: MjModel,
    readonly data: MjData,
    options: SessionOptions = {},
  ) {
    this.startKey = options.startKey ?? 'ready';
    this.servicer = new Servicer(mj, model);
    resetToKey(mj, model, data, this.startKey);
    this.ik = new ArmIk(mj, model, this.servicer, this.servicer.armTargets(data));
    this.grapple = new Grapple(mj, model, { tool: 'tool', seat: 'seat' });
    this.attitude = new AttitudeHold(model, this.servicer);
    this.rcs = new ReactionControl(mj, model, this.servicer, this.attitude);
    this.assembly = options.assembly ? new Assembly(mj, model, this.grapple, options.assembly) : null;
    this.mission = new Mission(mj, model);
    this.orbit = new OrbitalCoupling(mj, model, options.orbit ?? LEO_400);
    this.match = options.matchRotation ? new MatchRotation() : null;
    this.holdInBusFrame = !!options.holdInBusFrame;
    this.armTargets = new Array(this.servicer.armActuators.length).fill(0);
    this.objective = options.objective ? options.objective(this) : this.assembly ? bayObjective(this.assembly) : null;
    this.reset();
  }

  /**
   * Back to the starting keyframe: latches open, target on the tool, hold the starting attitude. Or,
   * given a snapshot, to that moment instead, with the latches open and the mission's clock at zero.
   * In orbit, the chief starts over at the system's centre of mass, with Earth straight down (−z).
   * The player's switches (attitude hold, RCS, orbit) stay as they are.
   */
  reset(start?: SessionSnapshot): void {
    const { mj, model, data } = this;
    resetToKey(mj, model, data, this.startKey);
    if (start) {
      data.time = start.time;
      data.qpos.set(start.qpos);
      data.qvel.set(start.qvel);
      data.ctrl.set(start.ctrl);
      if (start.act.length) data.act.set(start.act);
      mj.mj_forward(model, data);
    }
    data.xfrc_applied.fill(0);
    this.orbit.reset(data);
    this.rcs.reset();
    this.grapple.release(data);
    this.grapple.disabled.clear();
    this.assembly?.reset();
    this.objective?.reset();
    this.match?.reset();
    this.busFrame = null;
    this.grip = this.grapple.state;
    this.mission.reset();
    this.ik.sync(data);
    if (start) {
      this.target = clonePose(start.target);
      this.home = clonePose(start.home);
      this.profile.restore(start.profile);
      this.attitude.reference = [...start.attitudeReference];
    } else {
      this.target = this.toolPose();
      this.home = this.target;
      this.profile.reset(this.target.pos, this.target.quat);
      this.attitude.reference = this.attitude.busQuat(data);
    }
    this.script = null;
    this.pilot = null;
    this.tick = start?.phase ?? 0;
  }

  /** This moment of the run, to `reset` to later. Save it with the latches open. */
  snapshot(): SessionSnapshot {
    const d = this.data;
    return {
      time: d.time,
      qpos: Array.from(d.qpos as Float64Array),
      qvel: Array.from(d.qvel as Float64Array),
      ctrl: Array.from(d.ctrl as Float64Array),
      act: Array.from(d.act as Float64Array),
      phase: this.tick % IK_EVERY,
      target: clonePose(this.target),
      home: clonePose(this.home),
      profile: this.profile.state(),
      attitudeReference: [...this.attitude.reference],
    };
  }

  /** Measured tool pose, from fresh kinematics. */
  toolPose(): Pose {
    refreshKinematics(this.mj, this.model, this.data);
    const s = this.servicer.toolSite;
    return { pos: readV3(this.data.site_xpos, 3 * s), quat: mat3ToQuat(this.data.site_xmat, 9 * s) };
  }

  /** Whether the player can steer the arm right now (not while a latch is drawing something in, or a locked script runs). */
  get armFree(): boolean {
    return !this.script?.locked && this.assembly?.phase !== 'seating' && this.grapple.state !== 'drawing';
  }

  play(id: string): void {
    const demo = DEMOS.find((d) => d.id === id);
    if (!demo || !this.armFree) return;
    const start = this.servicer.armTargets(this.data);
    this.runScript({ id: demo.id, label: demo.label, waypoints: demo.build(start), locked: false });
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

  /**
   * Match Rotation on or off (Y). On, it keeps the tool target where it is relative to the nearest
   * pin, within `MATCH.range`, as the pin moves; off, the target eases to a stop. Leaves the grab to the player.
   */
  toggleMatch(): MatchResult {
    const m = this.match;
    if (!m) return 'none';
    if (m.engaged) {
      if (this.grapple.state === 'open') m.cancel();
      else m.stop();
      return 'off';
    }
    if (this.grapple.state !== 'open' || !this.armFree || this.script) return 'busy';
    refreshKinematics(this.mj, this.model, this.data);
    const a = this.grapple.approach(this.data);
    if (!a) return 'none';
    if (a.distance > MATCH.range) return 'far';
    m.engage(a.target, { pos: a.pinPos, quat: a.pinQuat }, this.target, this.data.time);
    return 'on';
  }

  /** Turns the orbital terms on or off, from the next step. (The app restarts the run when it does.) */
  setOrbit(on: boolean): void {
    this.orbit.setEnabled(this.data, on);
  }

  /**
   * Advances one physics step. Every fourth step: control first, then the external pushes for the
   * next four steps (the orbital forces on every body, then the thrusters on the bus), then MuJoCo,
   * then the chief's orbit.
   */
  step(): void {
    const { data, mj, model } = this;
    if (this.script) {
      // Scripted moves update the servo targets every step, for smoothness.
      const running = this.script.run.sample(data.time, this.armTargets);
      this.servicer.setArmTargets(data.ctrl, this.armTargets);
      if (!running) this.endScript();
    }
    if (this.tick % IK_EVERY === 0) {
      const dt = IK_EVERY * model.opt.timestep;
      data.xfrc_applied.fill(0);
      this.controlTick(dt);
      this.orbit.update(data);
      this.rcs.apply(data);
    }
    this.tick++;
    mj.mj_step(model, data);
    this.mission.watch(data, this.ignoreContact);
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
    this.script = null;
    this.ik.sync(this.data);
    this.target = this.ik.commandedTool(this.data);
    this.profile.reset(this.target.pos, this.target.quat);
    this.tick = 0;
  }

  private controlTick(dt: number): void {
    const { data, mj, model, grapple, assembly } = this;
    this.rcs.update(data, dt);
    this.attitude.update(data, data.ctrl);
    this.mission.update(
      data,
      {
        attitudeErrorDeg: (vnorm(this.attitude.error(data)) * 180) / Math.PI,
        rateDeg: (this.servicer.busRate(data) * 180) / Math.PI,
        wheelFill: Math.max(...this.attitude.wheels.map((w) => w.fill)),
        rcsImpulse: this.rcs.totalImpulse,
        propellantKg: this.rcs.propellant,
        complete: this.objective?.complete ?? false,
      },
      dt,
    );
    if (this.script) return;

    refreshKinematics(mj, model, data);
    grapple.update(data);
    assembly?.update(data);
    this.objective?.update(dt);
    this.pilot?.update();
    this.noticeGrip();
    // One thing steers the target at a time: the grapple drawing a pin in, the bay latch seating a
    // panel, or the player (through Match Rotation, or carried with the bus, where those apply).
    if (grapple.state === 'drawing') {
      // The latch is drawing a pin in: head for the seated pose, on the pin as it will be.
      this.target = grapple.drawTarget(data);
    } else if (assembly?.phase === 'seating') {
      // A panel is being drawn into its bay: steer the tool so the panel sits exactly there.
      this.target = assembly.seatTarget(data, this.servicer.toolSite);
    } else if (this.armFree) {
      if (this.match?.active) {
        this.target = this.match.update({
          pin: grapple.motion(data, this.match.target),
          jog: this.jog,
          target: this.target,
          tool: this.measuredTool(),
          reference: { pos: this.profile.pos, quat: this.profile.quat },
          clampReach: (p) => this.clampReach(p),
          dt,
          time: data.time,
        });
      } else {
        let next = jogPose(this.target, this.jog, dt);
        if (this.busFrame) {
          // Holding a caught free flyer: the target moves with the bus, so the arm holds it still against the bus.
          const bus = this.busPose();
          next = compose(compose(bus, invert(this.busFrame)), next);
          this.busFrame = bus;
        }
        this.target = { pos: this.clampReach(next.pos), quat: next.quat };
      }
    }
    this.profile.advance(this.target, dt);
    this.ik.update(data, this.profile.pos, this.profile.quat);
    this.servicer.setArmTargets(data.ctrl, this.ik.command);
  }

  /**
   * The grip closing or opening changes who steers. Drawing in: the grapple has the arm, and Match
   * Rotation waits. Latched: Match Rotation is done (the target is held now, not followed); holding a
   * caught free flyer, the reference brakes to a stop at its limits and is held there against the
   * bus. Let go after a grab that failed: Match Rotation picks up again, if it was on.
   */
  private noticeGrip(): void {
    const g = this.grapple;
    if (g.state === this.grip) return;
    const m = this.match;
    if (g.state === 'drawing') m?.suspend();
    else if (g.state === 'latched') {
      m?.stop();
      if (this.holdInBusFrame) {
        this.target = this.profile.stopPose();
        this.busFrame = this.busPose();
      }
    } else {
      this.busFrame = null;
      if (this.grip === 'drawing' && m?.suspended) {
        const pin = g.motion(this.data, m.target);
        m.resume({ pos: pin.pos, quat: pin.quat }, this.target, this.data.time);
      }
    }
    this.grip = g.state;
  }

  /** A point brought within the arm's reach of the shoulder. Needs current positions. */
  private clampReach(pos: V3): V3 {
    const shoulder = readV3(this.data.xpos, 3 * this.servicer.shoulder);
    const fromShoulder = vsub(pos, shoulder);
    const r = vnorm(fromShoulder);
    return r > REACH ? vadd(shoulder, vscale(fromShoulder, REACH / r)) : pos;
  }

  /** The tool's pose from the current positions (no recompute). */
  private measuredTool(): Pose {
    const s = this.servicer.toolSite;
    return { pos: readV3(this.data.site_xpos, 3 * s), quat: mat3ToQuat(this.data.site_xmat, 9 * s) };
  }

  /** The bus's pose from the current positions. */
  private busPose(): Pose {
    const b = this.servicer.bus;
    return { pos: readV3(this.data.xpos, 3 * b), quat: readQuat(this.data.xquat, 4 * b) };
  }

  /** Contacts that don't count against the player: two drifting parts bumping into each other. */
  private readonly ignoreContact = (b1: number, b2: number): boolean => this.floating(b1) && this.floating(b2);

  /** A grapple target's body drifting free: not held and not yet latched into its bay. */
  private floating(body: number): boolean {
    return this.grapple.targets.some((g) => g.body === body) && this.grapple.heldBody !== body && !this.assembly?.isLatched(body);
  }
}
