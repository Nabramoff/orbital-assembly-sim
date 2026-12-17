import type { Objective, Session } from './session';
import type { LatchState } from './grapple';

/** Mission 2's rules. */
export interface TumblerRules {
  /** Attached, with the satellite and the servicer both turning slower than this (°/s, inertial)… */
  restRateDeg: number;
  /** …for this long without a break (s, simulated), and the mission is done. */
  holdTime: number;
  /** The gentle-capture distinction: relative speed (m/s) and spin (°/s) at most this when Space took the pin. */
  gentle: { speed: number; rateDeg: number };
}

export const TUMBLER_RULES: TumblerRules = { restRateDeg: 0.5, holdTime: 5, gentle: { speed: 0.01, rateDeg: 1 } };

/** free: not held · grabbing: the claw is drawing its handle in · attached: welded on · secured: both brought to rest. */
export type TumblerPhase = 'free' | 'grabbing' | 'attached' | 'secured';

export interface TumblerStats {
  /** Against the pin when Space took it (the grab that held): relative speed (m/s) and spin (°/s). Null before a grab. */
  captureSpeed: number | null;
  captureSpinDeg: number | null;
  /** Mission time the weld closed (s), the last time it did. */
  latchedAt: number | null;
  /** From the weld closing to the start of the steady stretch that finished the mission (s). */
  stabilizeTime: number | null;
}

const blankStats = (): TumblerStats => ({ captureSpeed: null, captureSpinDeg: null, latchedAt: null, stabilizeTime: null });

/**
 * Mission 2, the tumbling satellite: catch the dead satellite by its handle, then bring the two
 * spacecraft to rest together. Done once it's held and both it and the servicer turn slower than
 * 0.5°/s, measured in the inertial frame, for five simulated seconds without a break. Spinning
 * together doesn't count: two craft locked together can have no spin relative to each other and
 * still be turning. Letting go, or either one turning faster again, starts the count over. Drifting
 * along together is fine; only the turning has to stop.
 */
export class Tumbler implements Objective {
  /** The satellite's grapple target (index into the grapple's targets) and its body. */
  readonly target: number;
  readonly body: number;
  complete = false;
  /** How long both have been steady, while held (s). */
  steady = 0;
  stats: TumblerStats = blankStats();
  private readonly dof: number;
  private grip: LatchState = 'open';

  constructor(
    private readonly s: Session,
    readonly rules: TumblerRules = TUMBLER_RULES,
  ) {
    this.target = s.grapple.targets.findIndex((t) => t.name === 'satellite');
    if (this.target < 0) throw new Error('Nothing to catch: the model needs a grasp_satellite weld and a satellite_grapple site');
    this.body = s.grapple.targets[this.target].body;
    // The satellite's free joint: its angular velocity is dofs 3..5, in its own frame (the size is what's read).
    this.dof = s.model.jnt_dofadr[s.model.body_jntadr[this.body]];
  }

  /** Held: the weld is closed on it. */
  get attached(): boolean {
    const g = this.s.grapple;
    return g.state === 'latched' && g.active === this.target;
  }

  get phase(): TumblerPhase {
    if (this.complete) return 'secured';
    const g = this.s.grapple;
    if (g.state === 'drawing' && g.active === this.target) return 'grabbing';
    return this.attached ? 'attached' : 'free';
  }

  /** How fast the satellite is turning, in the inertial frame (rad/s). */
  satelliteRate(): number {
    const v = this.s.data.qvel;
    const d = this.dof + 3;
    return Math.hypot(v[d], v[d + 1], v[d + 2]);
  }

  /** How fast the servicer's bus is turning, in the inertial frame (rad/s). */
  servicerRate(): number {
    return this.s.servicer.busRate(this.s.data);
  }

  reset(): void {
    this.complete = false;
    this.steady = 0;
    this.stats = blankStats();
    this.grip = 'open';
  }

  update(dt: number): void {
    const g = this.s.grapple;
    if (g.state !== this.grip) {
      if (g.state === 'drawing' && g.active === this.target && g.captured) {
        this.stats.captureSpeed = g.captured.speed;
        this.stats.captureSpinDeg = g.captured.rateDeg;
      }
      if (this.attached) this.stats.latchedAt = this.s.mission.stats.time;
      this.grip = g.state;
    }
    if (this.complete) return;
    const limit = (this.rules.restRateDeg * Math.PI) / 180;
    const calm = this.attached && this.satelliteRate() < limit && this.servicerRate() < limit;
    this.steady = calm ? this.steady + dt : 0;
    if (this.steady >= this.rules.holdTime - 1e-9) {
      this.complete = true;
      this.stats.stabilizeTime = Math.max(0, this.s.mission.stats.time - this.steady - (this.stats.latchedAt ?? 0));
    }
  }

  /** The optional distinctions earned, in the debrief's words. None of them is needed to succeed. */
  distinctions(): string[] {
    const st = this.stats;
    const r = this.rules.gentle;
    const earned: string[] = [];
    if (st.captureSpeed !== null && st.captureSpeed <= r.speed && (st.captureSpinDeg ?? 0) <= r.rateDeg) earned.push('Gentle capture');
    if (this.s.rcs.totalImpulse < 0.01) earned.push('No thrusters');
    if (!this.s.match?.used) earned.push('Manual match');
    return earned;
  }
}
