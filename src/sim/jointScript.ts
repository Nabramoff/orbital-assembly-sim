export interface Waypoint {
  /** Joint angles (rad). */
  q: readonly number[];
  /** Time to get here from the previous waypoint (s). Repeat the previous pose to pause. */
  seconds: number;
}

/** Minimum-jerk blend 0→1: zero velocity and acceleration at both ends. */
export const minJerk = (x: number): number => (x <= 0 ? 0 : x >= 1 ? 1 : x * x * x * (10 + x * (6 * x - 15)));

/** A joint-space move through waypoints, with minimum-jerk timing between each pair. */
export class JointScript {
  private readonly knots: { q: readonly number[]; t: number }[];

  constructor(start: readonly number[], waypoints: readonly Waypoint[], startTime: number) {
    let t = startTime;
    this.knots = [{ q: [...start], t }];
    for (const w of waypoints) {
      t += Math.max(0, w.seconds);
      this.knots.push({ q: w.q, t });
    }
  }

  get startTime(): number {
    return this.knots[0].t;
  }

  get endTime(): number {
    return this.knots[this.knots.length - 1].t;
  }

  /** Fraction of the script done at time t (0..1). */
  progress(t: number): number {
    const span = this.endTime - this.startTime;
    return span > 0 ? Math.min(1, Math.max(0, (t - this.startTime) / span)) : 1;
  }

  /** Writes the joint targets for time t into `out`. Returns false once the script has finished. */
  sample(t: number, out: number[]): boolean {
    const k = this.knots;
    let i = 1;
    while (i < k.length - 1 && k[i].t <= t) i++;
    const a = k[i - 1];
    const b = k[i];
    const span = b.t - a.t;
    const s = span > 0 ? minJerk((t - a.t) / span) : 1;
    for (let j = 0; j < out.length; j++) out[j] = a.q[j] + (b.q[j] - a.q[j]) * s;
    return t < this.endTime;
  }
}
