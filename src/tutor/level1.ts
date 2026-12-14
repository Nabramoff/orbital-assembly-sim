import type { Session, SessionSnapshot } from '../sim/session';
import type { Approach, LatchState } from '../sim/grapple';
import type { BayAlignment } from '../sim/assembly';
import type { LineUp, StopEstimate } from '../sim/lineUp';
import { Autopilot, panelLegs, toolPose, type Leg } from '../sim/autopilot';
import type { SteerBasis, SteerFrame } from '../control/steering';
import type { Coach, CoachAction, CoachContent } from '../ui/coach';
import type { Tone } from '../ui/panels';
import { vnorm, vsub } from '../math';
import { paced, trainingRun, type TrainingHooks } from './training';
import { backOffCue, bayCue, grabCue, liftCue, type Cue } from './guidance';
import { QUICK_CAPTURE_START } from './quickCaptureStart';

/** watch: the autopilot flies, captioned · handover: it has fitted panel 1, and offers panel 2 · play: the player flies, with tips. */
export type Level1Stage = 'watch' | 'handover' | 'play';

/**
 * quick: the training's Quick Capture, a short practice grab from just off panel 1's pin · demo:
 * the full demonstration, flown by the autopilot · solo: Mission 1, the player fits both panels.
 */
export type TrainingMode = 'quick' | 'demo' | 'solo';

/** How a Quick Capture went, for its end card. */
export interface QuickCaptureResult {
  /** From the start to the latch closing (s). */
  captureTime: number;
  /** Relative speed when Space was pressed (m/s). */
  grabSpeed: number;
  /** While lifting it clear: the most the spacecraft tipped (°), and the wheels' highest fill (0..1). */
  liftPeakDeg: number;
  liftPeakWheel: number;
}

/** What the tutor needs from the app: the training's switches, and these. */
export interface Level1App extends TrainingHooks {
  readonly session: Session;
  /** The frame the move keys steer by now, and its axes: the same ones the keyboard uses. */
  readonly steer: SteerFrame;
  steerBasis(): SteerBasis;
  setFrame(frame: SteerFrame): void;
  say(text: string, tone?: Tone, ms?: number): void;
  /** Lights keys on screen as the next thing to press (none to clear them). */
  hint(codes: readonly string[]): void;
  /** Sim speed: 1 is real time. */
  warp: number;
  /** The Quick Capture is done: the panel is caught and lifted clear. */
  quickCaptureDone(result: QuickCaptureResult): void;
  /** The end card is up over the scene (the coach steps aside for it). */
  readonly endCardOpen: boolean;
  /** Starts the full demonstration from the beginning. */
  watchDemo(): void;
  /** Back to the Quick Capture's start. */
  retryCapture(): void;
}

const WARPS = [1, 2, 4];
/** While the jaws draw a pin in: nothing to press. */
const HOLD_STILL_GRAB: Cue = { step: 'wait', press: '', codes: [], text: 'Grabbing… hold still', tone: 'good' };
/** How far to lift a panel clear after grabbing it (m, straight up). */
export const LIFT = 0.1;
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);
const usesToolFrame = (leg: Leg | null) => !!leg && /(^|\s)F(\s|$)/.test(leg.keys);
const DEG = 180 / Math.PI;

/**
 * Mission 1's guide, in the coach card.
 *
 * The training starts with Quick Capture: the arm is already 25 cm out along panel 1's pin, a few
 * centimetres off to one side, and the coach takes the player through centring it, closing in,
 * grabbing and lifting it clear, one key at a time, from what's measured live. Then on to the rest
 * of the repair, again, or the full demonstration, where the autopilot shows what the wheels and
 * thrusters do and fits panel 1 step by step, captioned, with the keys it would be pressing lit on
 * screen, before handing over for panel 2. A move key, a drag of the target or "Take over" hands
 * the arm back at any point. In Mission 1, tips follow what the player is doing.
 */
export class Level1Tutor {
  mode: TrainingMode = 'solo';
  stage: Level1Stage = 'play';
  autopilot: Autopilot | null = null;
  /** How many panels the autopilot put in this run (for the end card). */
  autopilotPanels = 0;
  tips = true;
  /** The Quick Capture, while it's on: where it's got to, and its numbers. */
  quick: { phase: 'approach' | 'lift' | 'done'; result: QuickCaptureResult } | null = null;
  /** How many of the autopilot's legs, from its first, show the physics: the full demo's, before panel 1. */
  private physicsSteps = 0;
  private lastNext = 0;
  private latchedAt = -Infinity;
  private lastLeg = -1;
  /**
   * The next thing to do, as the coach puts it, worked out even with the tips hidden: the approach
   * instrument shows it too. Null while the autopilot flies, and when there's nothing to do.
   */
  next: Cue | null = null;
  /** The last cue given, for the guidance's hysteresis. */
  private cue: Cue | null = null;
  /** Where the arm would stop if the keys were let go, from this frame's line-up reading. */
  private stop: StopEstimate | null = null;
  private grip: LatchState = 'open';
  private lastApproach: Approach | null = null;
  /** The tool's height when the grip last closed (m), and whether it has been lifted clear since. */
  private liftFrom = 0;
  private lifted = true;
  /** The pin of the panel last latched into its bay: back off it before anything else. */
  private releasedPin = -1;

  constructor(
    private readonly app: Level1App,
    private readonly coach: Coach,
  ) {}

  /** Where a run starts: the Quick Capture from its saved moment, anything else from the keyframe. */
  startState(): SessionSnapshot | undefined {
    return this.mode === 'quick' ? QUICK_CAPTURE_START : undefined;
  }

  /** After the session restarts: the Quick Capture, the demo's autopilot, or straight to flying. */
  reset(): void {
    const s = this.app.session;
    this.autopilotPanels = 0;
    this.lastNext = 0;
    this.latchedAt = -Infinity;
    this.cue = null;
    this.next = null;
    this.grip = 'open';
    this.lastApproach = null;
    this.lifted = true;
    this.releasedPin = -1;
    this.quick = null;
    this.app.warp = 1;
    if (this.mode === 'quick') {
      this.tips = true;
      this.app.setFrame('tool');
      this.quick = { phase: 'approach', result: { captureTime: 0, grabSpeed: 0, liftPeakDeg: 0, liftPeakWheel: 0 } };
      return this.fly(null);
    }
    if (this.mode !== 'demo') return this.fly(null);
    const run = trainingRun(s, this.app);
    this.fly(run.legs, run.physicsSteps);
  }

  /** The training's autopilot is showing the physics, before it starts on panel 1. */
  get showingPhysics(): boolean {
    return this.stage === 'watch' && !!this.autopilot && this.autopilot.index < this.physicsSteps;
  }

  /** Puts the autopilot on these legs, or with none gives the arm to the player. */
  private fly(legs: Leg[] | null, physicsSteps = 0): void {
    const s = this.app.session;
    this.autopilot = legs ? new Autopilot(s, legs) : null;
    s.pilot = this.autopilot;
    this.physicsSteps = legs ? physicsSteps : 0;
    this.lastLeg = -1;
    this.stage = legs ? 'watch' : 'play';
  }

  /** Hands the arm back to the player, wherever the training had got to. */
  takeOver(message = 'You have the controls.'): void {
    if (this.stage === 'play') return;
    this.fly(null);
    this.app.warp = 1;
    // The training may have switched the wheel hold off; a player starts with it on.
    if (!this.app.session.attitude.enabled) this.app.setHold(true);
    this.app.say(message, 'normal', 6000);
  }

  /** After the training's panel: the autopilot fits the next one too. */
  watchNext(): void {
    const s = this.app.session;
    this.fly(paced(panelLegs(s, s.assembly!.next)));
  }

  /** From the Quick Capture's end, on with the rest of the repair (still unscored), with tips. */
  continueRepair(): void {
    this.quick = null;
    this.tips = true;
    this.cue = null;
    this.fly(null);
  }

  /** Call every frame, with this frame's line-up reading. */
  update(look: LineUp): void {
    const { approach, alignment } = look;
    this.stop = look.scope?.stop ?? null;
    this.next = null;
    const s = this.app.session;
    const assembly = s.assembly!;
    if (assembly.next > this.lastNext) {
      this.latchedAt = s.data.time;
      this.releasedPin = s.grapple.targets[assembly.order[assembly.next - 1].target].fixture;
      if (this.stage === 'watch') this.autopilotPanels = assembly.next;
    }
    this.lastNext = assembly.next;
    this.watchGrip();
    if (approach) this.lastApproach = approach;

    if (this.stage === 'watch') {
      const pilot = this.autopilot!;
      if (pilot.state === 'running') return this.showWatch(pilot);
      this.app.setFrame('view');
      this.latchedAt = -Infinity; // the autopilot has already backed off and brought the arm home
      this.releasedPin = -1;
      if (pilot.state === 'failed') this.takeOver(`The autopilot stopped (${pilot.failure}). You have the controls.`);
      else {
        this.fly(null);
        if (assembly.phase !== 'complete') this.stage = 'handover';
      }
    }
    if (this.stage === 'handover') return this.showHandover();
    if (this.quick) return this.showQuick(approach);
    this.showPlay(approach, alignment);
  }

  /** Notes the grip closing (where the lift starts from), and a grab that slipped. */
  private watchGrip(): void {
    const s = this.app.session;
    const grip = s.grapple.state;
    if (grip === this.grip) return;
    if (grip === 'drawing' && this.quick) this.quick.result.grabSpeed = this.lastApproach?.speed ?? 0;
    if (grip === 'latched') {
      this.liftFrom = toolPose(s).pos[2];
      this.lifted = false;
      this.releasedPin = -1;
    }
    if (this.grip === 'drawing' && grip === 'open' && this.stage === 'play') this.app.say('The grab slipped: line up and try again.', 'warn', 5000);
    this.grip = grip;
    this.cue = null;
  }

  private showWatch(pilot: Autopilot): void {
    const leg = pilot.leg;
    this.app.hint([]);
    // The autopilot steers by the tool where a person would (closing in on the pin, backing off it).
    if (pilot.index !== this.lastLeg) {
      const before = usesToolFrame(pilot.legs[this.lastLeg] ?? null);
      const now = usesToolFrame(leg);
      if (now !== before) {
        this.app.setFrame(now ? 'tool' : 'view');
        this.app.flash('KeyF');
      }
      this.lastLeg = pilot.index;
    }
    if (!leg) return;
    const warp = this.app.warp;
    this.coach.show({
      title: leg.caption,
      step: `${pilot.index + 1}/${pilot.legs.length}`,
      frame: this.app.steer,
      body: leg.note,
      keys: leg.keys || undefined,
      actions: [
        { label: `Speed ${warp}×`, onClick: () => (this.app.warp = WARPS[(WARPS.indexOf(warp) + 1) % WARPS.length]) },
        { label: 'Take over', onClick: () => this.takeOver() },
      ],
      progress: pilot.index / pilot.legs.length,
    });
  }

  /** Panel 1 is in: the player's turn, or the autopilot's again. */
  private showHandover(): void {
    const assembly = this.app.session.assembly!;
    const slot = assembly.order[assembly.next];
    this.app.hint([]);
    this.coach.show({
      title: 'Your turn',
      body: `${capitalize(slot.label)} goes in ${slot.bay}, on the left. Fly it in yourself, with tips along the way, or watch the autopilot fit this one too.`,
      tone: 'good',
      actions: [
        { label: 'Fly it myself', primary: true, onClick: () => this.takeOver('You have the controls. The tips show what to do next.') },
        { label: 'Watch it', onClick: () => this.watchNext() },
      ],
      progress: assembly.next / assembly.count,
    });
  }

  /** The Quick Capture: centre, close in, grab, lift clear. */
  private showQuick(approach: Approach | null): void {
    const q = this.quick!;
    const s = this.app.session;
    const g = s.grapple;
    const actions: CoachAction[] = [{ label: 'Watch full demo', onClick: () => this.app.watchDemo() }];
    if (s.mission.stats.time > 3) actions.unshift({ label: 'Start over', onClick: () => this.app.retryCapture() });
    // G hides the coach here too; the capture still counts, and the instrument still says what's next.
    const quiet = () => {
      this.app.hint([]);
      this.coach.hide();
    };

    if (q.phase === 'done') {
      this.app.hint([]);
      // The end card has the numbers and the same choices; this is for after it's closed.
      if (this.app.endCardOpen) return this.coach.hide();
      return this.coach.show({
        title: 'Captured!',
        body: 'Panel 1 is held clear. Carry on and fit it, catch it again, or watch the autopilot do the whole repair.',
        tone: 'good',
        actions: [
          { label: 'Continue to repair', primary: true, onClick: () => this.continueRepair() },
          { label: 'Retry capture', onClick: () => this.app.retryCapture() },
          { label: 'Watch full demo', onClick: () => this.app.watchDemo() },
        ],
        progress: 1,
      });
    }
    if (g.state === 'drawing') {
      this.next = HOLD_STILL_GRAB;
      if (!this.tips) return quiet();
      this.app.hint([]);
      return this.coach.show({ title: 'Grabbing…', frame: this.app.steer, body: 'The jaws are closing on the ball and drawing it in. Hold still.', tone: 'good', actions, progress: 0.65 });
    }
    if (g.state === 'latched') {
      if (q.phase === 'approach') {
        q.phase = 'lift';
        q.result.captureTime = s.mission.stats.time;
        this.app.say('Got it! Panel 1 is held.', 'good', 5000);
      }
      const lifted = toolPose(s).pos[2] - this.liftFrom;
      const tipped = vnorm(s.attitude.error(s.data)) * DEG;
      const fill = Math.max(...s.attitude.wheels.map((w) => w.fill));
      if (this.app.steer === 'view' && lifted > 0.01) {
        q.result.liftPeakDeg = Math.max(q.result.liftPeakDeg, tipped);
        q.result.liftPeakWheel = Math.max(q.result.liftPeakWheel, fill);
      }
      if (this.app.steer === 'view' && lifted >= LIFT - 0.005) {
        q.phase = 'done';
        this.app.hint([]);
        this.app.quickCaptureDone({ ...q.result });
        return;
      }
      const cue = liftCue(this.app.steer, lifted, LIFT);
      this.next = cue;
      if (!this.tips) return quiet();
      const live =
        this.app.steer === 'view'
          ? `As the arm lifts, the spacecraft tips ${tipped.toFixed(1)}° the other way, and the wheels spin up (${Math.round(fill * 100)}%) to turn it back.`
          : undefined;
      return this.showCue(cue, {
        body: this.app.steer === 'tool' ? 'Got it! Now lift it clear. Steering by the view, E lifts straight up.' : 'Every push pushes back: watch the spacecraft as the arm lifts.',
        live,
        actions,
        progress: 0.8,
      });
    }
    // Open: on the way in (or let go, and in again).
    q.phase = 'approach';
    if (!approach) return quiet();
    const cue = grabCue(approach, this.app.steerBasis(), this.cue, g.limits, this.stop);
    this.next = this.cue = cue;
    if (!this.tips) return quiet();
    const progress = cue.step === 'grab' ? 0.55 : cue.step === 'close' || cue.step === 'slow' || cue.step === 'limit' ? 0.4 : 0.15;
    this.showCue(cue, { actions, progress });
  }

  /** Shows a cue: its keys first, then what they do, the steering frame beside it. `body` replaces the cue's own detail. */
  private showCue(cue: Cue, extra: Pick<CoachContent, 'body' | 'live' | 'actions' | 'progress'> = {}): void {
    this.cue = cue;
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

  private showPlay(approach: Approach | null, alignment: BayAlignment | null): void {
    const s = this.app.session;
    const assembly = s.assembly!;
    if (s.mission.state !== 'running' || assembly.phase === 'complete') {
      this.app.hint([]);
      return this.coach.hide();
    }
    const actions: CoachAction[] = [{ label: 'Hide tips', onClick: () => (this.tips = false) }];
    const progress = assembly.next / assembly.count;
    const grapple = s.grapple;
    const slot = assembly.order[assembly.next];
    const label = slot.label;
    // Tips hidden (G): still work out what's next, for the instrument, but show nothing.
    const quiet = () => {
      this.app.hint([]);
      this.coach.hide();
    };
    const plain = (title: string, body: string, keys?: string, tone?: Tone) => {
      this.cue = null;
      this.next = { step: tone === 'good' ? 'wait' : 'info', press: '', codes: [], text: title, tone: tone ?? 'normal' };
      if (!this.tips) return quiet();
      this.app.hint([]);
      this.coach.show({ title, body, keys, tone, frame: this.app.steer, actions, progress });
    };
    const cueing = (cue: Cue, extra: Pick<CoachContent, 'body' | 'live' | 'actions' | 'progress'> = {}) => {
      this.next = this.cue = cue;
      if (!this.tips) return quiet();
      this.showCue(cue, extra);
    };

    if (assembly.phase === 'seating') return plain('Latching…', `The bay is pulling ${label} in. Hold still.`, undefined, 'good');
    if (grapple.state === 'drawing') return plain('Grabbing…', 'The jaws are closing on the pin. Hold still.', undefined, 'good');
    if (assembly.holdingNext() && alignment) {
      const lifted = toolPose(s).pos[2] - this.liftFrom;
      if (!this.lifted && (lifted >= LIFT - 0.005 || alignment.distance < 0.35)) this.lifted = true;
      if (!this.lifted) {
        const why = `Got ${label}. Lift it clear before turning it: it’s 60 cm wide.`;
        return cueing(liftCue(this.app.steer, lifted, LIFT), { body: this.app.steer === 'tool' ? `${why} Steering by the view, E lifts straight up.` : why, actions, progress });
      }
      const cue = bayCue(alignment, this.app.steerBasis(), this.cue, assembly.config.latch, this.stop);
      if (cue) return cueing(cue, { actions, progress });
      return plain(`Carry ${label} to ${slot.bay}`, 'Turn it to match the glowing ghost, then bring it round slowly.', 'U O · W A S D · Q E');
    }
    // Just put a panel in: back the jaws off its pin first.
    if (this.releasedPin >= 0 && s.data.time - this.latchedAt < 30) {
      const pin = s.grapple.sitePose(s.data, this.releasedPin).pos;
      if (vnorm(vsub(toolPose(s).pos, pin)) < 0.1) {
        const done = assembly.order[assembly.next - 1];
        const cue = backOffCue(this.app.steerBasis(), s.target.quat);
        return cueing(cue, { body: `${capitalize(done.label)} is in! Back off its pin, then go for ${label}.`, actions, progress });
      }
      this.releasedPin = -1;
    }
    if (!approach) return plain(`Fly to ${label}’s pin`, 'Stop about 25 cm out along it. The line from the tool points at it.', 'W A S D · Q E');
    cueing(grabCue(approach, this.app.steerBasis(), this.cue, grapple.limits, this.stop), { actions, progress });
  }
}
