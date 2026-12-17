import type { Pose, Session } from './session';
import { mat3ToQuat, qangle, qconj, qlog, qmul, qrotate, qslerp, readV3, vadd, vnorm, vscale, vsub, type Quat, type V3 } from '../math';

/**
 * One step of a scripted operator's work: what a person at the controls would be doing, and how to
 * tell it's done. Move legs slide the tool target toward `goal` at `speed`, turning it at `turnRate`,
 * the way a held key would; the arm follows the target as it does for the player.
 */
export interface Leg {
  /** What's happening, in the player's terms ("Turn the tool to line up with the handle"). */
  caption: string;
  /** The controls a person would use for it, as a hint ("W A S D · Q E"). */
  keys: string;
  /** How and why it's done this way, for the training. */
  note?: string;
  /** Where the tool should end up; re-read every update, so it can follow something that drifts. */
  goal?: () => Pose;
  /** Top speed of the target (m/s) and its turn rate (rad/s). */
  speed?: number;
  turnRate?: number;
  /** Done when this returns true; move legs default to "the tool has reached the goal". */
  done?: () => boolean;
  /** Runs once, as the leg starts (say, switching the wheel hold off). */
  enter?: () => void;
  /** Runs every update while the leg is active (say, pressing grab once the approach is good). */
  act?: () => void;
  /** Also wait, at the end, for the bus to settle and the tool to catch up with its target. */
  settle?: boolean;
  /** Give up after this long (s). */
  timeout?: number;
  /** The least time the leg takes (s), so there's time to read about it: once its job is done, it keeps to its goal until then. */
  dwell?: number;
  /** Once its job is done, the leg also waits for this (say, until its card's words have had time to be read). */
  wait?: () => boolean;
  /** Nothing new happens in it (the way home, say), so the training shows it sped up. */
  fastForward?: boolean;
}

/** The tool target's velocity: linear in the world frame (m/s), angular about the tool's own axes (rad/s). */
export interface Motion {
  linear: V3;
  angular: V3;
}

export type AutopilotState = 'running' | 'done' | 'failed';

const DEG = Math.PI / 180;
/** Slower than this, the target reads as still (m/s, rad/s): it's only keeping up with something that drifts, and no held key moves it so slowly. */
const CREEP = { speed: 0.003, rate: 1 * DEG };

/**
 * Flies the arm through a list of legs, through the same tool target the player steers. Set it as
 * the session's `pilot` and it runs once per control update. The training in the app and the tests
 * both use it, so what the player watches is what the tests prove works.
 */
export class Autopilot {
  state: AutopilotState = 'running';
  /** Index of the current leg. */
  index = 0;
  failure: string | null = null;
  /** How the target is moving right now: which keys a player would be holding. */
  motion: Motion = { linear: [0, 0, 0], angular: [0, 0, 0] };
  /** When the current leg started (sim time, s). */
  legStart = 0;
  private from: Pose;
  private lastTarget: Pose;
  private lastTime: number;
  /** The target at the last update, and when that was. */
  private previous: Pose;
  private previousTime: number;
  private entered = false;
  /** The current leg's job is done, and it's waiting out its dwell. */
  private waiting = false;

  constructor(
    private readonly session: Session,
    readonly legs: Leg[],
  ) {
    this.from = session.target;
    this.lastTarget = session.target;
    this.previous = session.target;
    this.lastTime = this.previousTime = session.data.time;
  }

  get leg(): Leg | null {
    return this.legs[this.index] ?? null;
  }

  /** One control update. Needs current kinematics (the session's control update has just refreshed them). */
  update(): void {
    if (this.state !== 'running') return;
    const s = this.session;
    const now = s.data.time;
    if (s.mission.state === 'failed') return this.fail(s.mission.failure ?? 'mission failed');
    const leg = this.legs[this.index];
    if (!leg) {
      this.state = 'done';
      this.motion = { linear: [0, 0, 0], angular: [0, 0, 0] };
      return;
    }
    if (!this.entered) {
      this.entered = true;
      this.legStart = now;
      this.from = s.target;
      leg.enter?.();
    }
    const elapsed = now - this.legStart;
    if (this.waiting) {
      // Its job is done: it keeps to its goal (over a handle that drifts, say) until the dwell is up.
      this.follow(leg, elapsed);
      this.measureMotion(now);
      if (elapsed >= (leg.dwell ?? 0)) this.advance();
      return;
    }
    if (elapsed > (leg.timeout ?? 90)) return this.fail(`${leg.caption}: timed out`);
    // A leg whose job is done (say, the latch has closed) ends before its goal is asked for again.
    if (leg.done?.() && !leg.settle && (leg.wait?.() ?? true)) return this.finish(elapsed);

    const goal = this.follow(leg, elapsed);
    leg.act?.();
    this.measureMotion(now);

    const finished = leg.done ? leg.done() : goal ? this.reached(goal) : true;
    if (finished && (!leg.settle || this.settled(elapsed)) && (leg.wait?.() ?? true)) this.finish(elapsed);
  }

  /** Slides the target from where the leg started toward its goal, at its speed and turn rate, as a held key would. Returns the goal. */
  private follow(leg: Leg, elapsed: number): Pose | undefined {
    const s = this.session;
    const goal = leg.goal?.();
    if (goal && s.armFree) {
      const gap = vsub(goal.pos, this.from.pos);
      const length = vnorm(gap);
      const f = length > 1e-9 ? Math.min(1, ((leg.speed ?? 0.06) * elapsed) / length) : 1;
      const angle = qangle(this.from.quat, goal.quat);
      const g = angle > 1e-9 ? Math.min(1, ((leg.turnRate ?? 12 * DEG) * elapsed) / angle) : 1;
      s.target = { pos: vadd(this.from.pos, vscale(gap, f)), quat: qslerp(this.from.quat, goal.quat, g) };
    }
    return goal;
  }

  /** The leg's job is done: on to the next, once its dwell is up. */
  private finish(elapsed: number): void {
    if (elapsed >= (this.legs[this.index].dwell ?? 0)) this.advance();
    else this.waiting = true;
  }

  private advance(): void {
    this.index++;
    this.entered = false;
    this.waiting = false;
  }

  private fail(reason: string): void {
    this.state = 'failed';
    this.failure = reason;
    this.motion = { linear: [0, 0, 0], angular: [0, 0, 0] };
  }

  /** The tool within 1 cm and 2° of the goal. */
  private reached(goal: Pose): boolean {
    const tool = toolPose(this.session);
    return vnorm(vsub(tool.pos, goal.pos)) < 0.01 && qangle(tool.quat, goal.quat) < 2 * DEG;
  }

  /** Bus back within half a degree, and the tool on its target. */
  private settled(elapsed: number): boolean {
    const s = this.session;
    const tool = toolPose(s);
    return elapsed > 0.5 && vnorm(s.attitude.error(s.data)) < 0.5 * DEG && vnorm(vsub(tool.pos, s.target.pos)) < 0.005;
  }

  private measureMotion(now: number): void {
    const t = this.session.target;
    // A target that has stopped (or only creeps) reads as still at once, rather than slow for the rest
    // of the window, which would light Shift as each move ends.
    const step = now - this.previousTime;
    const still = step > 0 && vnorm(vsub(t.pos, this.previous.pos)) < CREEP.speed * step && qangle(this.previous.quat, t.quat) < CREEP.rate * step;
    this.previous = { pos: [...t.pos], quat: [...t.quat] };
    this.previousTime = now;
    if (still) {
      this.motion = { linear: [0, 0, 0], angular: [0, 0, 0] };
      this.lastTarget = this.previous;
      this.lastTime = now;
      return;
    }
    const dt = now - this.lastTime;
    if (dt < 0.05) return;
    this.motion = {
      linear: vscale(vsub(t.pos, this.lastTarget.pos), 1 / dt),
      angular: vscale(qlog(qmul(qconj(this.lastTarget.quat), t.quat)), 1 / dt),
    };
    this.lastTarget = { pos: [...t.pos], quat: [...t.quat] };
    this.lastTime = now;
  }
}

/** A site's pose in the world. Needs current kinematics. */
export function sitePose(session: Session, site: number): Pose {
  const { data } = session;
  return { pos: readV3(data.site_xpos, 3 * site), quat: mat3ToQuat(data.site_xmat, 9 * site) };
}

/** The tool's pose in the world. Needs current kinematics. */
export function toolPose(session: Session): Pose {
  return sitePose(session, session.servicer.toolSite);
}

/** Points the tool passes, on the way to a panel's pin and while carrying the panel to its bay. */
export interface PanelRoute {
  approachVia: V3[];
  carryVia: V3[];
}

/** How far from the pin the tool lines up before closing in (m), and how fast it closes in (m/s). */
export const LINE_UP = 0.25;
export const CLOSING_SPEED = 0.02;

/** The tool lined up on panel `k`'s handle, `standoff` metres out along its pin, the way the assembly takes hold of it. Needs current kinematics. */
export function lineUpOn(session: Session, k: number, standoff: number): Pose {
  const target = session.grapple.targets[session.assembly!.order[k].target];
  const key: Quat = target.key ?? [0, 1, 0, 0];
  const p = sitePose(session, target.fixture);
  return { pos: vadd(p.pos, vscale(qrotate(p.quat, [0, 0, 1]), standoff)), quat: qmul(p.quat, key) };
}

/** Presses Space on panel `k`'s handle once the grab would take it, as a player would. For a leg's `act`. */
export function grabWhenReady(session: Session, k: number): () => void {
  const slot = session.assembly!.order[k];
  return () => {
    const a = session.grapple.state === 'open' ? session.grapple.approach(session.data) : null;
    if (a?.ready && a.target === slot.target) session.grab();
  };
}

/**
 * Closing in along panel `k`'s pin at `speed`, from `from` metres out to `to`: steering along the
 * tool, as a player would with F and W (Shift + W, slowly). It starts from wherever the target is,
 * and any sideways miss from the pin's line closes as it goes in, so the move is straight along the
 * tool, not a sidestep and then in.
 */
export function closeInGoal(session: Session, k: number, from: number, to = 0, speed = CLOSING_SPEED): () => Pose {
  let started = -1;
  let miss: V3 = [0, 0, 0];
  return () => {
    // Once the claw has closed, stay put: the bar is in hand.
    if (session.grapple.state !== 'open') return session.target;
    if (started < 0) {
      started = session.data.time;
      miss = vsub(session.target.pos, lineUpOn(session, k, from).pos);
    }
    const out = Math.max(to, from - speed * (session.data.time - started));
    const pose = lineUpOn(session, k, out);
    const left = from > to ? (out - to) / (from - to) : 0;
    return { pos: vadd(pose.pos, vscale(miss, left)), quat: pose.quat };
  };
}

/**
 * The legs for putting panel `k` of the session's assembly into its bay: `grabLegs`, then
 * `carryLegs`. Distances are in metres; speeds are a careful operator's.
 *
 * Level 1's panels both float off the front of the bus and need no route: panel 1 goes into bay 1 on
 * the right (+y) side, panel 2 into bay 2 on the left. (The IK only follows the tool; it doesn't plan
 * round the bus or its own joint limits. Going home between panels resets the arm's posture, which
 * otherwise depends on the way it came.)
 */
export function panelLegs(session: Session, k: number, route: PanelRoute = { approachVia: [], carryVia: [] }): Leg[] {
  return [...grabLegs(session, k, route), ...carryLegs(session, k, route)];
}

/** Fly over panel `k`'s handle, turn the tool to it, close in and grab it. */
export function grabLegs(session: Session, k: number, route: PanelRoute = { approachVia: [], carryVia: [] }): Leg[] {
  const grapple = session.grapple;
  const slot = session.assembly!.order[k];
  const label = slot.label;
  const onPin = (standoff: number) => (): Pose => lineUpOn(session, k, standoff);
  const held = () => grapple.state === 'latched' && grapple.heldBody === slot.panel;
  const legs: Leg[] = [];

  // Over the pin, the tool kept pointing as it is: move first, then turn.
  for (const via of route.approachVia) {
    legs.push({ caption: `Swing the arm round toward ${label}`, keys: 'W A S D · Q E', note: 'Around the spacecraft, not through it.', goal: () => ({ pos: via, quat: session.target.quat }) });
  }
  legs.push({
    caption: `Move over ${label}’s handle`,
    keys: 'W A S D · Q E',
    note: 'W A S D and Q E move the target, and the arm follows it. Move first, turn later: stop 25 cm above the handle.',
    goal: () => ({ pos: onPin(LINE_UP)().pos, quat: session.target.quat }),
    done: () => vnorm(vsub(toolPose(session).pos, onPin(LINE_UP)().pos)) < 0.02,
  });
  legs.push({
    caption: 'Point the tool at the handle',
    keys: 'I K · J L · U O',
    note: 'I J K L and U O turn the tool. Turn until the handle sits on the crosshair, its bar level in the tool camera.',
    goal: onPin(LINE_UP),
    turnRate: 10 * DEG,
  });
  legs.push({
    caption: 'Hold still',
    keys: '',
    note: 'Let the wheels settle the spacecraft before closing in.',
    goal: onPin(LINE_UP),
    done: () => true,
    settle: true,
    timeout: 30,
  });
  legs.push({
    caption: 'Close in slowly',
    keys: 'F · Shift + W',
    note: 'F makes W move straight along the tool. Hold Shift to creep in, under 3 cm/s, until the bar is between the fingers.',
    goal: closeInGoal(session, k, LINE_UP),
    speed: 0.2,
    turnRate: 30 * DEG,
    act: grabWhenReady(session, k),
    done: () => grapple.state !== 'open',
    timeout: 40,
  });
  legs.push({
    caption: 'Grab',
    keys: 'Space',
    note: 'The bar was between the fingers, square, across them and still, so the crosshair turned green and Space grabbed.',
    done: held,
    timeout: 20,
  });
  return legs;
}

/**
 * Holding panel `k`: lift it clear, turn it to face out as its bay wants, carry it to a point out
 * from the bay, push it in until the latch takes it, back off, and take the arm home to its ready
 * pose, so the next panel starts from there.
 */
export function carryLegs(session: Session, k: number, route: PanelRoute = { approachVia: [], carryVia: [] }): Leg[] {
  const assembly = session.assembly!;
  const grapple = session.grapple;
  const slot = assembly.order[k];
  const label = slot.label;
  const toolSite = session.servicer.toolSite;
  const held = () => grapple.state === 'latched' && grapple.heldBody === slot.panel;
  /** The tool pose that would put the held panel in its bay, `out` metres out along the bay's normal and `up` metres up. */
  const seat = (out: number, up = 0) => (): Pose => {
    if (!held()) return session.target; // in its bay already (or let go of): stay put
    const pose = assembly.seatTarget(session.data, toolSite);
    const normal = qrotate(sitePose(session, slot.baySite).quat, [0, 1, 0]);
    return { pos: vadd(vadd(pose.pos, vscale(normal, out)), [0, 0, up]), quat: pose.quat };
  };
  /** Somewhere `by` metres from where the target is when the leg starts, fixed from then on. */
  const from = (by: (start: Pose) => V3) => {
    let goal: Pose | null = null;
    return (): Pose => (goal ??= { pos: vadd(session.target.pos, by(session.target)), quat: session.target.quat });
  };
  const legs: Leg[] = [];

  // Lift it clear, turn it to face out the way its bay wants, carry it round, line it up.
  legs.push({ caption: `Lift ${label} clear`, keys: 'E', note: 'E lifts it. Up and away before turning: the panel is 60 cm wide.', goal: from(() => [0, 0, 0.22]) });
  legs.push({
    caption: 'Turn it to face out',
    keys: 'U O',
    note: 'U O roll it round to face out, the way its bay wants. Do it here, where there’s room.',
    goal: () => ({ pos: session.target.pos, quat: seat(0)().quat }),
    turnRate: 10 * DEG,
  });
  for (const via of route.carryVia) {
    legs.push({ caption: `Carry it toward ${slot.bay}`, keys: 'W A S D · Q E', goal: () => ({ pos: via, quat: seat(0)().quat }) });
  }
  legs.push({
    caption: `Carry it round to ${slot.bay}`,
    keys: 'W A S D · Q E',
    note: 'Swinging 3 kg makes the spacecraft wobble. The wheels take it out.',
    goal: seat(0.25, 0.05),
  });
  legs.push({
    caption: `Line it up with ${slot.bay}`,
    keys: 'W A S D · Q E',
    note: '20 cm out, square and still. The glowing ghost shows where it goes.',
    goal: seat(0.2),
    settle: true,
  });
  legs.push({
    caption: 'Ease it in',
    keys: 'Shift + W A S D',
    note: 'Hold Shift and push it into the ghost, under 3 cm/s. Within 5 cm and 10°, the latch pulls it home.',
    goal: seat(-0.01),
    speed: CLOSING_SPEED,
    done: () => assembly.next > k,
    timeout: 60,
  });

  // The claw lets go of the handle: off it along the tool's axis, then away from the side.
  legs.push({
    caption: 'Latched! Back off the handle',
    keys: 'F · S',
    note: 'The bay holds the panel now, and the claw lets go. Back straight off along the tool.',
    goal: from((start) => vscale(qrotate(start.quat, [0, 0, 1]), -0.12)),
  });

  // Home, told on one card and shown fast: away from the bay, up clear of the top deck, then the ready pose.
  const home = session.home;
  const homeward = {
    caption: 'Bring the arm home',
    keys: 'W A S D · Q E · U O',
    note: 'Away from the bay, up over the top deck, and back to the ready pose, where every job starts.',
    fastForward: true,
  };
  legs.push({ ...homeward, goal: from(() => vscale(qrotate(sitePose(session, slot.baySite).quat, [0, 1, 0]), 0.3)) });
  legs.push({ ...homeward, goal: from((start) => [0, 0, Math.max(0, home.pos[2] + 0.3 - start.pos[2])]) });
  legs.push({ ...homeward, goal: () => home, settle: true });
  return legs;
}
