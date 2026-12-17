import type { Session } from '../sim/session';
import type { Approach, LatchState } from '../sim/grapple';
import type { LineUp, StopEstimate } from '../sim/lineUp';
import type { Tumbler } from '../sim/tumbler';
import { MATCH, type MatchRotation } from '../control/matchRotation';
import type { SteerBasis, SteerFrame } from '../control/steering';
import type { Coach, CoachAction, CoachContent } from '../ui/coach';
import type { Tone } from '../ui/panels';
import { vnorm } from '../math';
import { grabCue, LINE_UP, type Cue } from './guidance';

const DEG = 180 / Math.PI;

/** What the guide needs from the app. */
export interface TumblerApp {
  readonly session: Session;
  readonly objective: Tumbler;
  /** The frame the move keys steer by now, and its axes: the same ones the keyboard uses. */
  readonly steer: SteerFrame;
  steerBasis(): SteerBasis;
  /** Lights keys on screen as the next thing to press (none to clear them). */
  hint(codes: readonly string[]): void;
  say(text: string, tone?: Tone, ms?: number): void;
}

/** The pin is moving enough to need matching: turning (°/s) or travelling (m/s) faster than this. */
const MOVING = { spinDeg: 0.5, speed: 0.003 };

/**
 * Where Match Rotation stands, as a cue: switch it on near a moving pin, hold still while it locks on,
 * or switch it off at a limit. Null when it has nothing to say (tracking, or a pin at rest).
 */
export function matchCue(a: Approach, m: MatchRotation, rateLimit: number, basisCue: Cue): Cue | null {
  const pinDeg = vnorm(a.pinSpin) * DEG;
  const pinSpeed = vnorm(a.pinVelocity);
  if (m.engaged && m.state === 'limit') {
    const why = m.limit === 'reach' ? 'the edge of its reach' : m.limit === 'speed' ? 'as fast as it may move' : 'a joint limit';
    return { step: 'match', press: 'Y', codes: ['KeyY'], text: 'stop matching: the arm is at a limit', detail: `The arm is at ${why} and can’t stay with the handle there. Steer back toward the handle, or press Y and line up again.`, tone: 'warn' };
  }
  if (m.engaged && m.state === 'acquiring' && !m.settled) {
    return { step: 'wait', press: '', codes: [], text: 'Matching… hold still', detail: 'The tool is picking up the handle’s motion.', tone: 'good' };
  }
  if (m.engaged || a.distance > MATCH.range) return null;
  const moving = pinDeg > MOVING.spinDeg || pinSpeed > MOVING.speed;
  // Turning with it by hand already (fine roll): leave it to the player.
  if (!moving || a.rateDeg <= rateLimit) return null;
  const manual = basisCue.step === 'limit' && basisCue.press ? ` Or turn with it by hand: ${basisCue.press}.` : '';
  return {
    step: 'match',
    press: 'Y',
    codes: ['KeyY'],
    text: 'match its rotation',
    detail: `The handle turns ${pinDeg.toFixed(1)}°/s and moves ${(pinSpeed * 100).toFixed(1)} cm/s. Y keeps the tool moving with it, so it holds still in the tool camera; you still line up, close in and grab.${manual}`,
    tone: 'normal',
  };
}

/**
 * Mission 2's guide, in the coach card (and the instrument's next step, tips or not): fly over the
 * satellite's pin, match its rotation (Y), line up and close in as on a pin at rest, grab, then keep
 * the wheels holding until both spacecraft are still. Every step comes from what's measured live.
 */
export class TumblerGuide {
  tips = true;
  /** The next thing to do, worked out even with the tips hidden. */
  next: Cue | null = null;
  private cue: Cue | null = null;
  private stop: StopEstimate | null = null;
  private grip: LatchState = 'open';

  constructor(
    private readonly app: TumblerApp,
    private readonly coach: Coach,
  ) {}

  reset(): void {
    this.cue = null;
    this.next = null;
    this.stop = null;
    this.grip = 'open';
    this.tips = true;
  }

  /** Call every frame, with this frame's line-up reading. */
  update(look: LineUp): void {
    const s = this.app.session;
    const t = this.app.objective;
    const g = s.grapple;
    this.stop = look.scope?.stop ?? null;
    this.next = null;
    if (g.state !== this.grip) {
      if (this.grip === 'drawing' && g.state === 'open') this.app.say('The grab slipped: line up and try again.', 'warn', 5000);
      this.grip = g.state;
      this.cue = null;
    }
    if (s.mission.state !== 'running' || t.complete) {
      this.app.hint([]);
      return this.coach.hide();
    }
    const progress = t.attached ? 0.75 + 0.25 * Math.min(1, t.steady / t.rules.holdTime) : g.state === 'drawing' ? 0.6 : 0.2;
    const actions: CoachAction[] = [{ label: 'Hide tips', onClick: () => (this.tips = false) }];
    if (g.state === 'drawing') {
      return this.show({ step: 'wait', press: '', codes: [], text: 'Grabbing… hold still', tone: 'good' }, { body: 'The claw is drawing the handle in, following it as it turns.', actions, progress });
    }
    if (t.attached) return this.show(this.steadyCue(), { live: this.live(), actions, progress });

    const a = look.approach;
    if (!a) return this.show({ step: 'info', press: '', codes: [], text: 'Fly to the satellite’s handle', tone: 'normal' }, { body: 'The line from the tool points at it.', actions, progress });
    const basic = grabCue(a, this.app.steerBasis(), this.cue, g.limits, this.stop);
    const m = s.match!;
    const cue = (!a.ready && matchCue(a, m, g.limits.rateDeg, basic)) || basic;
    let body: string | undefined;
    if (cue.step === 'reach' && !m.engaged) {
      const deg = (vnorm(a.pinSpin) * DEG).toFixed(0);
      body = `The satellite turns ${deg}°/s, so its handle goes round. Head for ${LINE_UP * 100} cm out from the handle, then press Y to match its rotation.`;
    }
    this.show(cue, { body, actions, progress });
  }

  /** Holding it: get both spacecraft still. */
  private steadyCue(): Cue {
    const s = this.app.session;
    const t = this.app.objective;
    const fill = Math.max(...s.attitude.wheels.map((w) => w.fill));
    if (!s.attitude.enabled) {
      return { step: 'info', press: 'H', codes: ['KeyH'], text: 'wheel hold on', detail: 'Nothing is holding the spacecraft steady. With the wheel hold on, the reaction wheels take up the spin.', tone: 'warn' };
    }
    if (!s.rcs.enabled && (fill > 0.9 || s.mission.tumbling)) {
      const why = fill > 0.9 ? 'The wheels are nearly full and can’t take up much more. The thrusters can' : 'The spacecraft is tumbling. The thrusters stop it faster than the wheels';
      return { step: 'info', press: 'R', codes: ['KeyR'], text: 'thrusters on', detail: `${why}, for a little fuel.`, tone: 'warn' };
    }
    const limit = t.rules.restRateDeg;
    if (t.steady > 0) {
      return { step: 'wait', press: '', codes: [], text: `Holding steady: ${t.steady.toFixed(1)} of ${t.rules.holdTime} s`, detail: `Both under ${limit}°/s. Keep still.`, tone: 'good' };
    }
    const kg = Math.round(s.model.body_mass[t.body]);
    return {
      step: 'wait',
      press: '',
      codes: [],
      text: 'Bringing both to rest',
      detail: `Got it! At ${kg} kg it carries a lot of spin, and the wheels are soaking it up. Both need to stay under ${limit}°/s for ${t.rules.holdTime} s.`,
      tone: 'good',
    };
  }

  /** Both spacecraft's spin and the wheels, live. */
  private live(): string {
    const s = this.app.session;
    const t = this.app.objective;
    const fill = Math.max(...s.attitude.wheels.map((w) => w.fill));
    return `Satellite ${(t.satelliteRate() * DEG).toFixed(2)}°/s · spacecraft ${(t.servicerRate() * DEG).toFixed(2)}°/s · wheels ${Math.round(fill * 100)}%`;
  }

  /** Shows a cue: its keys first, then what they do, the steering frame beside it. Tips off, it's only worked out. */
  private show(cue: Cue, extra: Pick<CoachContent, 'body' | 'live' | 'actions' | 'progress'> = {}): void {
    this.next = this.cue = cue;
    if (!this.tips) {
      this.app.hint([]);
      return this.coach.hide();
    }
    this.app.hint(cue.codes);
    this.coach.show({
      title: cue.text,
      press: cue.press || undefined,
      frame: this.app.steer,
      body: extra.body ?? cue.detail,
      live: extra.live,
      tone: cue.tone === 'normal' ? undefined : cue.tone,
      actions: extra.actions,
      progress: extra.progress,
    });
  }
}
