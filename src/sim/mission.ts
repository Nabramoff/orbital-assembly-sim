import type { MjData, MjModel, Mujoco } from './mujoco';
import { readV3, vadd, vcross, vdot, vsub, type V3 } from '../math';

export type MissionMode = 'mission' | 'sandbox';
export type MissionState = 'running' | 'complete' | 'failed';

export interface MissionRules {
  /** Past this attitude error (°) or turn rate (°/s) the bus counts as tumbling: a warning, not a failure. */
  tumbleAngleDeg: number;
  tumbleRateDeg: number;
  /** Two things meeting faster than this (m/s, along the contact normal) is a hard collision, which ends the run. */
  impactSpeed: number;
}

/**
 * The impact limit sits between a careful touch and a knock: the latch wants a panel brought in under
 * 3 cm/s, and full jog speed is 8 cm/s. (By force, the two are hard to tell apart: a flat hit at full
 * speed spreads 40 N over four contact points, while a wrist grazing the bus can briefly push 35 N.)
 */
export const DEFAULT_RULES: MissionRules = { tumbleAngleDeg: 10, tumbleRateDeg: 2, impactSpeed: 0.05 };

/** A body's name as a player would say it: "link4" is the arm, "panel2" is panel 2. */
function plainName(name: string): string {
  if (name === 'bus') return 'the bus';
  if (name === 'payload') return 'the box';
  if (name === 'arm_base' || /^link\d$/.test(name)) return 'the arm';
  if (/^rw_/.test(name)) return 'a wheel';
  const panel = /^panel(\d+)$/.exec(name);
  return panel ? `panel ${panel[1]}` : name;
}

export interface MissionStats {
  /** Mission time (s). */
  time: number;
  /** Attitude error: root-mean-square over the run, and the worst (°). */
  rmsAttitudeDeg: number;
  peakAttitudeDeg: number;
  /** Seconds spent tumbling. */
  tumbleTime: number;
  /** Mechanical energy the actuators put in or took out: ∫ Σ |force × velocity| dt (J). */
  energy: number;
  /** Highest wheel speed as a fraction of its limit. */
  peakWheel: number;
  /** Impulse the RCS thrusters delivered (N·s), and the propellant that took (g). */
  rcsImpulse: number;
  propellant: number;
  /** Hardest push between two bodies so far (N, all their contact points together), and what touched what. */
  hardestContact: number;
  hardestContactWhat: string;
  /** Fastest impact so far (m/s along the contact normal), and what hit what. */
  fastestImpact: number;
  fastestImpactWhat: string;
}

/** What the mission needs from the session each update. */
export interface MissionInputs {
  attitudeErrorDeg: number;
  rateDeg: number;
  wheelFill: number;
  rcsImpulse: number;
  propellantKg: number;
  complete: boolean;
}

/**
 * Level rules and scoring. In mission mode the run fails on a hard collision: anything meeting
 * anything else faster than the impact limit (two drifting parts bumping don't count). Losing attitude doesn't
 * end it: the bus is flagged as tumbling, and the player can switch on the RCS thrusters to bring it
 * back, at a cost in score. In sandbox mode nothing fails and the clock just runs.
 *
 * Score = 10,000 − 2 per second − 300 per degree of RMS attitude error − 1 per 4 J of actuator
 * energy − 40 per N·s of thruster impulse, never below zero. Most of that energy is the reaction
 * wheels': the faster the arm's motions have spun them up, the more each correction costs.
 */
export class Mission {
  mode: MissionMode = 'mission';
  state: MissionState = 'running';
  failure: string | null = null;
  /** The bus is past the tumble limits right now. */
  tumbling = false;
  readonly stats: MissionStats = blankStats();
  private squaredError = 0;
  /** The hardest push and fastest impact since the last update (see watch). */
  private recent = { force: 0, forceWhat: '', impact: 0, impactWhat: '' };
  private readonly force;
  private readonly velocity;
  private readonly bodyName: (b: number) => string;

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    readonly rules: MissionRules = DEFAULT_RULES,
  ) {
    this.force = new mj.DoubleBuffer(6);
    this.velocity = new mj.DoubleBuffer(6);
    const bodyObj = mj.mjtObj.mjOBJ_BODY.value;
    this.bodyName = (b) => plainName(mj.mj_id2name(model, bodyObj, b) || `body ${b}`);
  }

  reset(): void {
    this.state = 'running';
    this.failure = null;
    this.tumbling = false;
    Object.assign(this.stats, blankStats());
    this.squaredError = 0;
    this.recent = { force: 0, forceWhat: '', impact: 0, impactWhat: '' };
  }

  score(): number {
    const s = this.stats;
    return Math.max(0, Math.round(10000 - 2 * s.time - 300 * s.rmsAttitudeDeg - 0.25 * s.energy - 40 * s.rcsImpulse));
  }

  /** One control update of `dt` seconds. */
  update(data: MjData, inputs: MissionInputs, dt: number): void {
    this.tumbling = inputs.attitudeErrorDeg > this.rules.tumbleAngleDeg || inputs.rateDeg > this.rules.tumbleRateDeg;
    if (this.state !== 'running') return;
    const s = this.stats;
    s.time += dt;
    this.squaredError += inputs.attitudeErrorDeg ** 2 * dt;
    s.rmsAttitudeDeg = Math.sqrt(this.squaredError / s.time);
    s.peakAttitudeDeg = Math.max(s.peakAttitudeDeg, inputs.attitudeErrorDeg);
    if (this.tumbling) s.tumbleTime += dt;
    s.peakWheel = Math.max(s.peakWheel, inputs.wheelFill);
    s.rcsImpulse = inputs.rcsImpulse;
    s.propellant = inputs.propellantKg * 1000;
    const f = data.actuator_force;
    const v = data.actuator_velocity;
    let power = 0;
    for (let i = 0; i < this.model.nu; i++) power += Math.abs(f[i] * v[i]);
    s.energy += power * dt;

    const contact = this.recent;
    this.recent = { force: 0, forceWhat: '', impact: 0, impactWhat: '' };
    if (contact.force > s.hardestContact) {
      s.hardestContact = contact.force;
      s.hardestContactWhat = contact.forceWhat;
    }
    if (contact.impact > s.fastestImpact) {
      s.fastestImpact = contact.impact;
      s.fastestImpactWhat = contact.impactWhat;
    }

    if (inputs.complete) {
      this.state = 'complete';
      return;
    }
    if (this.mode === 'sandbox') return;
    if (contact.impact > this.rules.impactSpeed) {
      this.fail(`Hard collision: ${contact.impactWhat} at ${(contact.impact * 100).toFixed(1)} cm/s (limit ${this.rules.impactSpeed * 100} cm/s)`);
    }
  }

  /**
   * Looks at the contacts after a physics step (call after every step; cheap when nothing touches):
   * the hardest push between any two bodies (the normal forces of all their contact points added up,
   * so a flat face meeting the bus, four contact points, counts the same as an edge, one) and the
   * fastest impact (how fast any contact point's two sides are closing). Checked every step, a new
   * contact's closing speed is the speed it hit at, before the contact slows it. The next update
   * scores them.
   */
  watch(data: MjData, ignoreContact: (body1: number, body2: number) => boolean): void {
    if (data.ncon === 0) return;
    const recent = this.recent;
    const bodyOf = this.model.geom_bodyid;
    const pairs = new Map<number, { force: number; b1: number; b2: number }>();
    const contacts = data.contact;
    try {
      for (let i = 0; i < contacts.size(); i++) {
        const c = contacts.get(i)!;
        const b1 = bodyOf[c.geom1];
        const b2 = bodyOf[c.geom2];
        const pos = readV3(c.pos);
        const normal = readV3(c.frame); // first row of the contact frame: from geom1 toward geom2
        c.delete();
        if (ignoreContact(b1, b2)) continue;
        this.mj.mj_contactForce(this.model, data, i, this.force);
        const key = Math.min(b1, b2) * this.model.nbody + Math.max(b1, b2);
        const pair = pairs.get(key) ?? { force: 0, b1, b2 };
        pair.force += Math.abs((this.force.GetView() as Float64Array)[0]);
        pairs.set(key, pair);
        const closing = vdot(vsub(this.pointVelocity(data, b1, pos), this.pointVelocity(data, b2, pos)), normal);
        if (closing > recent.impact) {
          recent.impact = closing;
          recent.impactWhat = `${this.bodyName(b1)} hit ${this.bodyName(b2)}`;
        }
      }
    } finally {
      contacts.delete();
    }
    for (const p of pairs.values()) {
      if (p.force > recent.force) {
        recent.force = p.force;
        recent.forceWhat = `${this.bodyName(p.b1)} hit ${this.bodyName(p.b2)}`;
      }
    }
  }

  private fail(reason: string): void {
    this.state = 'failed';
    this.failure = reason;
  }

  /** Velocity of the point `p` (world) moving with body `b` (m/s, world frame). */
  private pointVelocity(data: MjData, b: number, p: V3): V3 {
    this.mj.mj_objectVelocity(this.model, data, this.mj.mjtObj.mjOBJ_BODY.value, b, this.velocity, 0);
    const v = this.velocity.GetView() as Float64Array; // angular, then linear at the centre of mass
    return vadd([v[3], v[4], v[5]], vcross([v[0], v[1], v[2]], vsub(p, readV3(data.xipos, 3 * b))));
  }

  dispose(): void {
    this.force.delete();
    this.velocity.delete();
  }
}

function blankStats(): MissionStats {
  return { time: 0, rmsAttitudeDeg: 0, peakAttitudeDeg: 0, tumbleTime: 0, energy: 0, peakWheel: 0, rcsImpulse: 0, propellant: 0, hardestContact: 0, hardestContactWhat: '', fastestImpact: 0, fastestImpactWhat: '' };
}
