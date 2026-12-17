import { IK_EVERY, type Session } from './session';
import type { Approach, CaptureEnvelope } from './grapple';
import { compose, invert, type BayAlignment, type Pose } from './assembly';
import { mat3ToQuat, qangle, qconj, qexp, qlog, qmul, qrotate, readV3, vadd, vcross, vdot, vnorm, vscale, vsub, type Quat, type V3 } from '../math';

/**
 * One reading of whatever is being lined up, taken once per frame from fresh kinematics, for
 * everything that shows it: the coach's next step, the approach instrument, and the message for a
 * grab that can't happen. All of it is measured (site poses and velocities, in the world frame) or
 * worked out from those; readiness is the grapple's or the latch's own test.
 */
export interface LineUp {
  /** The next grab, while the grip isn't closed (null otherwise). */
  approach: Approach | null;
  /** The held panel and its bay, while carrying the next panel (null otherwise). */
  alignment: BayAlignment | null;
  /** The one being lined up now, in its own axes: the bay while carrying a panel, else the pin (null for neither). */
  scope: Scope | null;
}

export type LineUpKind = 'pin' | 'bay';
export type LimitKey = 'range' | 'angle' | 'roll' | 'speed' | 'spin';

/** One limit, as checked: the measured value and the most allowed (m, °, m/s, °/s). */
export interface LimitCheck {
  key: LimitKey;
  value: number;
  limit: number;
  ok: boolean;
}

/**
 * Where the reference point (the tool point, or the held panel's mount) would come to rest if
 * every key were let go now, and where the target would be by then. An estimate: a copy of the
 * arm's motion profile run on to a stop with the command where it is now, the target's motion
 * carried on as it is. The live sim is never run ahead for it.
 */
export interface StopEstimate {
  /**
   * False when the arm isn't keeping up with its reference (at a joint limit, or the edge of its
   * reach), or is on a move that takes longer than the estimate looks ahead: it may not stop there.
   */
  available: boolean;
  /** Until the reference stops (s). */
  time: number;
  /** How far the reference point goes before it does (m). */
  travel: number;
  /** The target from the reference point then, in the scope's axes as they'll be then (right, up, forward; m). */
  rel: V3;
}

/** A scope's axes (world): looking along `forward` from the reference point, `up` up the picture. */
export interface ScopeAxes {
  right: V3;
  up: V3;
  forward: V3;
}

/** What the approach instrument draws, and what the coach reads for its next step. */
export interface Scope {
  kind: LineUpKind;
  /** The pin (index into the grapple's targets), or the bay (its place in the assembly order). */
  index: number;
  /**
   * For a pin, the tool camera's axes: right is the tool's y, up its x, forward its z, the way it
   * points. For a bay, looking into it from outside: up is the bay's up, forward is in.
   */
  axes: ScopeAxes;
  /** The target from the reference point, in those axes (m). */
  rel: V3;
  /** Off the line through the reference point along `forward` (m), and how far ahead along it (m; negative once behind). */
  lateral: number;
  along: number;
  distance: number;
  /**
   * The turn still needed about the way in (°, clockwise as seen looking in is positive): for a bay,
   * the held panel's; for a pin, the claw's, to lay the bar across its fingers (as the tool camera
   * sees it, O's way).
   */
  rollDeg: number;
  /** Range, angle, roll (a pin's only), speed and spin, in that order, against the limits. */
  checks: LimitCheck[];
  /** All inside: exactly the grapple's (or the latch's) own test. */
  ready: boolean;
  /**
   * The grab or the latch has it: the grapple is drawing the pin in, or the bay latch is seating
   * the panel. The limits and the stop point are for before that, so they're beside the point now.
   */
  engaged: boolean;
  /** How fast the gap is closing (m/s): the relative velocity along the line to the target, positive when closing. */
  closing: number;
  /**
   * If nothing changes: where the target will be across the scope (right, up; m) when the
   * reference point comes level with it, and how soon (s). Null unless it's closing along `forward`.
   */
  aim: { right: number; up: number; time: number } | null;
  /** If every key is let go now. */
  stop: StopEstimate;
  /** The capture envelope, or the bay latch's. */
  limits: CaptureEnvelope;
}

/** The estimate looks this far ahead (s). */
const STOP_HORIZON = 5;
/** The arm is keeping up with its reference within this much (m, rad); past it, the estimate is off. */
export const TRACKING = { pos: 0.02, angle: (6 * Math.PI) / 180 };
/** Below these the reference has stopped (m/s, rad/s). */
const STOPPED = { speed: 2e-4, turn: 2e-3 };

const NO_GRIP: Pose = { pos: [0, 0, 0], quat: [1, 0, 0, 0] };

/** The tool camera's axes for a tool frame: right is its y, up its x, forward its z. */
export const toolAxes = (q: Quat): ScopeAxes => ({ right: qrotate(q, [0, 1, 0]), up: qrotate(q, [1, 0, 0]), forward: qrotate(q, [0, 0, 1]) });
/** Looking into a bay from outside: its y points out, its z up, so forward is −y and right is −x. */
export const bayAxes = (q: Quat): ScopeAxes => ({ right: qrotate(q, [-1, 0, 0]), up: qrotate(q, [0, 0, 1]), forward: qrotate(q, [0, -1, 0]) });
const inAxes = (a: ScopeAxes, v: V3): V3 => [vdot(v, a.right), vdot(v, a.up), vdot(v, a.forward)];

/** Takes the reading. Needs fresh kinematics (`refreshKinematics`) for the current state. */
export function measureLineUp(s: Session): LineUp {
  const { data, grapple, assembly } = s;
  const approach = grapple.state !== 'latched' ? grapple.approach(data) : null;
  const alignment = assembly?.alignment(data) ?? null;
  let scope: Scope | null = null;
  if (alignment && grapple.state === 'latched') scope = bayScope(s, alignment);
  else if (approach) scope = pinScope(s, approach);
  return { approach, alignment, scope };
}

function checks(e: CaptureEnvelope, distance: number, angleDeg: number, rollDeg: number, speed: number, rateDeg: number): LimitCheck[] {
  const roll = Math.abs(rollDeg);
  return [
    { key: 'range', value: distance, limit: e.distance, ok: distance <= e.distance },
    { key: 'angle', value: angleDeg, limit: e.angleDeg, ok: angleDeg <= e.angleDeg },
    ...(e.rollDeg === undefined ? [] : [{ key: 'roll' as const, value: roll, limit: e.rollDeg, ok: roll <= e.rollDeg }]),
    { key: 'speed', value: speed, limit: e.speed, ok: speed <= e.speed },
    { key: 'spin', value: rateDeg, limit: e.rateDeg, ok: rateDeg <= e.rateDeg },
  ];
}

function pinScope(s: Session, a: Approach): Scope {
  const env = s.grapple.limits;
  const axes = toolAxes(a.toolQuat);
  const rel = inAxes(axes, a.offset);
  const body = s.grapple.targets[a.target].body;
  const tool: Pose = { pos: a.toolPos, quat: a.toolQuat };
  const pin: Pose = { pos: a.pinPos, quat: a.pinQuat };
  const com = readV3(s.data.xipos, 3 * body);
  const m = s.match;
  let stop: StopEstimate;
  if (m?.engaged && m.relative && m.target === a.target) {
    // Match Rotation carries the command round with the pin, so the tool comes to rest on the
    // command wherever the pin has got to: relative to the pin, that's where it is now.
    const command = compose(pin, m.relative);
    const settle = estimateStop(s, NO_GRIP, tool, pin, [0, 0, 0], [0, 0, 0], com, (t) => toolAxes(t.quat));
    stop = { ...settle, rel: inAxes(toolAxes(command.quat), vsub(a.pinPos, command.pos)) };
  } else stop = estimateStop(s, NO_GRIP, tool, pin, a.pinVelocity, a.pinSpin, com, (t) => toolAxes(t.quat));
  return {
    kind: 'pin',
    index: a.target,
    axes,
    rel,
    lateral: a.lateralMiss,
    along: a.along,
    distance: a.distance,
    rollDeg: a.rollDeg,
    checks: checks(env, a.distance, a.angleDeg, a.rollDeg, a.speed, a.rateDeg),
    ready: a.ready,
    engaged: s.grapple.state === 'drawing',
    closing: a.closing,
    aim: aimFrom(rel, inAxes(axes, a.relVelocity)),
    stop,
    limits: env,
  };
}

function bayScope(s: Session, al: BayAlignment): Scope {
  const latch = s.assembly!.config.latch;
  const axes = bayAxes(al.bay.quat);
  const rel = inAxes(axes, al.offset);
  // The turn from the panel's frame to the bay's (world rotation vector), about the way in.
  const turn = qlog(qmul(al.bay.quat, qconj(al.mount.quat)));
  const tool = toolPoseNow(s);
  const grip = compose(invert(tool), al.mount); // the mount in the tool's frame, while it's held
  const stop = estimateStop(s, grip, tool, al.bay, al.bayVelocity, al.baySpin, readV3(s.data.xipos, 3 * s.servicer.bus), (_tool, target) => bayAxes(target.quat));
  return {
    kind: 'bay',
    index: s.assembly!.next,
    axes,
    rel,
    lateral: Math.hypot(rel[0], rel[1]),
    along: rel[2],
    distance: al.distance,
    rollDeg: (vdot(turn, axes.forward) * 180) / Math.PI,
    checks: checks(latch, al.distance, al.angleDeg, 0, al.speed, al.rateDeg),
    ready: al.ready,
    engaged: s.assembly!.phase === 'seating',
    closing: al.closing,
    aim: aimFrom(rel, inAxes(axes, al.relVelocity)),
    stop,
    limits: latch,
  };
}

function toolPoseNow(s: Session): Pose {
  const site = s.servicer.toolSite;
  return { pos: readV3(s.data.site_xpos, 3 * site), quat: mat3ToQuat(s.data.site_xmat, 9 * site) };
}

/**
 * Where the target will be across the scope when the reference point comes level with it, if
 * both keep moving as they are: `rel` is the target from the reference, `v` the reference's velocity
 * relative to the target, both in the scope's axes.
 */
function aimFrom(rel: V3, v: V3): Scope['aim'] {
  if (rel[2] <= 0 || v[2] < 0.002) return null;
  const time = rel[2] / v[2];
  if (time > 60) return null;
  return { right: rel[0] - v[0] * time, up: rel[1] - v[1] * time, time };
}

/**
 * Runs a copy of the motion profile on, with the command held where it is (no new jog), until the
 * reference stops; the tool ends up where the reference does, if it's keeping up now. The target
 * carries on as a rigid body: its point's velocity `v`, its spin `w`, about its centre of mass `com`.
 * `grip` is the reference point in the tool's frame; `axesOf` gives the scope's axes for a tool
 * pose and a target pose.
 */
function estimateStop(
  s: Session,
  grip: Pose,
  toolNow: Pose,
  target: Pose,
  v: V3,
  w: V3,
  com: V3,
  axesOf: (tool: Pose, target: Pose) => ScopeAxes,
): StopEstimate {
  const ref = s.profile;
  const tracking = vnorm(vsub(toolNow.pos, ref.pos)) <= TRACKING.pos && qangle(toolNow.quat, ref.quat) <= TRACKING.angle;
  const copy = ref.clone();
  const goal = s.target;
  const dt = IK_EVERY * s.model.opt.timestep;
  let time = 0;
  while (time < STOP_HORIZON && (time === 0 || copy.speed > STOPPED.speed || copy.turnRate > STOPPED.turn)) {
    copy.advance(goal, dt);
    time += dt;
  }
  const restTool: Pose = { pos: copy.pos, quat: copy.quat };
  const restRef = compose(restTool, grip);
  const nowRef = compose(toolNow, grip);
  // The target, as a rigid body: its centre of mass coasts, and it turns about it.
  const r = vsub(target.pos, com);
  const turn = qexp(vscale(w, time));
  const then: Pose = { pos: vadd(vadd(com, vscale(vsub(v, vcross(w, r)), time)), qrotate(turn, r)), quat: qmul(turn, target.quat) };
  return {
    available: tracking && time < STOP_HORIZON,
    time,
    travel: vnorm(vsub(restRef.pos, nowRef.pos)),
    rel: inAxes(axesOf(restTool, then), vsub(then.pos, restRef.pos)),
  };
}
