import type { MjData, MjModel, Mujoco } from './mujoco';

export type MissionMode = 'mission' | 'sandbox';
export type MissionState = 'running' | 'complete' | 'failed';

export interface MissionRules {
  /** Attitude error that counts as lost (°), and how long it may last before the mission fails (s). */
  attitudeLimitDeg: number;
  attitudeGrace: number;
  /** A contact pushing harder than this (N) is a hard collision. */
  collisionForce: number;
}

/**
 * The collision limit sits between a brush and a shove: the wrist grazing the bus at jog speed
 * measures about 35 N, a held panel driven into the bus at full speed about 100 N.
 */
export const DEFAULT_RULES: MissionRules = { attitudeLimitDeg: 10, attitudeGrace: 3, collisionForce: 80 };

export interface MissionStats {
  /** Mission time (s). */
  time: number;
  /** Attitude error: root-mean-square over the run, and the worst (°). */
  rmsAttitudeDeg: number;
  peakAttitudeDeg: number;
  /** Mechanical energy the actuators put in or took out: ∫ Σ |force × velocity| dt (J). */
  energy: number;
  /** Highest wheel speed as a fraction of its limit. */
  peakWheel: number;
  /** Hardest contact so far (N), and what touched what. */
  hardestContact: number;
  hardestContactWhat: string;
}

/** What the mission needs from the session each update. */
export interface MissionInputs {
  attitudeErrorDeg: number;
  wheelFill: number;
  complete: boolean;
  /** Bodies whose contacts with each other don't count (say, two panels drifting into each other). */
  ignoreContact(body1: number, body2: number): boolean;
}

/**
 * Level rules and scoring. In mission mode the run fails if the bus's attitude error stays above the
 * limit for longer than the grace period, or on a hard collision; in sandbox mode nothing fails and
 * the clock just runs.
 *
 * Score = 10,000 − 2 per second − 300 per degree of RMS attitude error − 1 per 4 J of actuator energy,
 * never below zero. Most of that energy is the reaction wheels': the faster the arm's motions have
 * spun them up, the more each correction costs. A careful run (the test autopilot: about nine
 * minutes, under a degree RMS, 2,500 J) scores about 8,000.
 */
export class Mission {
  mode: MissionMode = 'mission';
  state: MissionState = 'running';
  failure: string | null = null;
  readonly stats: MissionStats = { time: 0, rmsAttitudeDeg: 0, peakAttitudeDeg: 0, energy: 0, peakWheel: 0, hardestContact: 0, hardestContactWhat: '' };
  private squaredError = 0;
  private overLimit = 0;
  private readonly force;
  private readonly bodyName: (b: number) => string;

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    readonly rules: MissionRules = DEFAULT_RULES,
  ) {
    this.force = new mj.DoubleBuffer(6);
    const bodyObj = mj.mjtObj.mjOBJ_BODY.value;
    this.bodyName = (b) => mj.mj_id2name(model, bodyObj, b) || `body ${b}`;
  }

  reset(): void {
    this.state = 'running';
    this.failure = null;
    Object.assign(this.stats, { time: 0, rmsAttitudeDeg: 0, peakAttitudeDeg: 0, energy: 0, peakWheel: 0, hardestContact: 0, hardestContactWhat: '' });
    this.squaredError = 0;
    this.overLimit = 0;
  }

  /** Seconds left before a sustained attitude error fails the mission, or null if within limits. */
  get abortCountdown(): number | null {
    return this.overLimit > 0 ? Math.max(0, this.rules.attitudeGrace - this.overLimit) : null;
  }

  score(): number {
    const s = this.stats;
    return Math.max(0, Math.round(10000 - 2 * s.time - 300 * s.rmsAttitudeDeg - 0.25 * s.energy));
  }

  /** One control update of `dt` seconds. Needs current forces and contacts (after a physics step). */
  update(data: MjData, inputs: MissionInputs, dt: number): void {
    if (this.state !== 'running') return;
    const s = this.stats;
    s.time += dt;
    this.squaredError += inputs.attitudeErrorDeg ** 2 * dt;
    s.rmsAttitudeDeg = Math.sqrt(this.squaredError / s.time);
    s.peakAttitudeDeg = Math.max(s.peakAttitudeDeg, inputs.attitudeErrorDeg);
    s.peakWheel = Math.max(s.peakWheel, inputs.wheelFill);
    const f = data.actuator_force;
    const v = data.actuator_velocity;
    let power = 0;
    for (let i = 0; i < this.model.nu; i++) power += Math.abs(f[i] * v[i]);
    s.energy += power * dt;

    const hardest = this.hardestContact(data, inputs);
    if (hardest.force > s.hardestContact) {
      s.hardestContact = hardest.force;
      s.hardestContactWhat = hardest.what;
    }

    if (inputs.complete) {
      this.state = 'complete';
      return;
    }
    if (this.mode === 'sandbox') return;
    if (hardest.force > this.rules.collisionForce) {
      this.fail(`Hard collision: ${hardest.what} at ${Math.round(hardest.force)} N`);
      return;
    }
    this.overLimit = inputs.attitudeErrorDeg > this.rules.attitudeLimitDeg ? this.overLimit + dt : 0;
    if (this.overLimit > this.rules.attitudeGrace) {
      this.fail(`Lost attitude: more than ${this.rules.attitudeLimitDeg}° off for ${this.rules.attitudeGrace} s`);
    }
  }

  private fail(reason: string): void {
    this.state = 'failed';
    this.failure = reason;
  }

  private hardestContact(data: MjData, inputs: MissionInputs): { force: number; what: string } {
    let worst = { force: 0, what: '' };
    if (data.ncon === 0) return worst;
    const bodyOf = this.model.geom_bodyid;
    const contacts = data.contact;
    try {
      for (let i = 0; i < contacts.size(); i++) {
        const c = contacts.get(i)!;
        const b1 = bodyOf[c.geom1];
        const b2 = bodyOf[c.geom2];
        c.delete();
        if (inputs.ignoreContact(b1, b2)) continue;
        this.mj.mj_contactForce(this.model, data, i, this.force);
        const normal = Math.abs((this.force.GetView() as Float64Array)[0]);
        if (normal > worst.force) worst = { force: normal, what: `${this.bodyName(b1)} hit ${this.bodyName(b2)}` };
      }
    } finally {
      contacts.delete();
    }
    return worst;
  }

  dispose(): void {
    this.force.delete();
  }
}
