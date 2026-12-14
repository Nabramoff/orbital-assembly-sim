import type { Session } from '../sim/session';
import type { Approach, LatchState } from '../sim/grapple';
import type { BayAlignment } from '../sim/assembly';
import type { LineUp, StopEstimate } from '../sim/lineUp';
import { Autopilot, panelLegs, toolPose, type Leg } from '../sim/autopilot';
import type { SteerBasis, SteerFrame } from '../control/steering';
import type { Coach, CoachAction, CoachContent } from '../ui/coach';
import type { Tone } from '../ui/panels';
import { vnorm, vsub } from '../math';
import { legCodes, paced, trainingRun, type TrainingHooks } from './training';
import { backOffCue, bayCue, grabCue, liftCue, type Cue } from './guidance';

/** watch: the autopilot flies, captioned · handover: it has fitted panel 1, and offers panel 2 · play: the player flies, with tips. */
export type Level1Stage = 'watch' | 'handover' | 'play';

/** training: the autopilot shows how, then hands over for panel 2 · solo: Mission 1, the player fits both panels. */
export type TrainingMode = 'training' | 'solo';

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
}

const WARPS = [1, 2, 4];
/** How fast the training shows a step where nothing new happens (the way home), unless the player picks slower. */
const FAST_FORWARD = 4;
/** How far to lift a panel clear after grabbing it (m, straight up). */
export const LIFT = 0.1;
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);
const usesToolFrame = (leg: Leg | null) => !!leg && /(^|\s)F(\s|$)/.test(leg.keys);

/**
 * Mission 1's guide, in the coach card. In the training, the autopilot shows what the wheels and
 * thrusters do, then fits panel 1 one step at a time, captioned, with the keys it uses glowing and
 * lit on screen. Then the player fits panel 2, or watches the autopilot fit that one too. A move key,
 * a drag of the target, or "Take over" hands the arm back at any point. From then on (or from the
 * start, in the mission proper) tips follow what the player is doing, from what's measured live.
 */
export class Level1Tutor {
  mode: TrainingMode = 'solo';
  stage: Level1Stage = 'play';
  autopilot: Autopilot | null = null;
  /** How many panels the autopilot put in this run (for the end card). */
  autopilotPanels = 0;
  tips = true;
  /** How many of the autopilot's legs, from its first, show the physics: the training's, before panel 1. */
  private physicsSteps = 0;
  private lastNext = 0;
  private latchedAt = -Infinity;
  private lastLeg = -1;
  /** The speed picked for the autopilot's run (Speed), and whether the player slowed a fast-forwarded step. */
  private chosenWarp = 1;
  private slowAll = false;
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
  /** The tool's height when the grip last closed (m), and whether it has been lifted clear since. */
  private liftFrom = 0;
  private lifted = true;
  /** The pin of the panel last latched into its bay: back off it before anything else. */
  private releasedPin = -1;

  constructor(
    private readonly app: Level1App,
    private readonly coach: Coach,
  ) {}

  /** After the session restarts: in the training the autopilot takes the arm again; otherwise straight to flying. */
  reset(): void {
    const s = this.app.session;
    this.autopilotPanels = 0;
    this.lastNext = 0;
    this.latchedAt = -Infinity;
    this.cue = null;
    this.next = null;
    this.grip = 'open';
    this.lifted = true;
    this.releasedPin = -1;
    this.app.warp = this.chosenWarp = 1;
    this.slowAll = false;
    if (this.mode !== 'training') return this.fly(null);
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
    this.app.warp = this.chosenWarp = 1;
    // The training may have switched the wheel hold off; a player starts with it on.
    if (!this.app.session.attitude.enabled) this.app.setHold(true);
    this.app.say(message, 'normal', 6000);
  }

  /** After the training's panel: the autopilot fits the next one too. */
  watchNext(): void {
    const s = this.app.session;
    this.fly(paced(panelLegs(s, s.assembly!.next)));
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

    if (this.stage === 'watch') {
      const pilot = this.autopilot!;
      if (pilot.state === 'running') return this.showWatch(pilot);
      this.app.warp = this.chosenWarp; // out of the fast-forwarded way home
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
    this.showPlay(approach, alignment);
  }

  /** Notes the grip closing (where the lift starts from), and a grab that slipped. */
  private watchGrip(): void {
    const s = this.app.session;
    const grip = s.grapple.state;
    if (grip === this.grip) return;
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
    // The autopilot steers by the tool where a person would (closing in on the pin, backing off it).
    if (pilot.index !== this.lastLeg) {
      const before = usesToolFrame(pilot.legs[this.lastLeg] ?? null);
      const now = usesToolFrame(leg);
      if (now !== before) {
        this.app.setFrame(now ? 'tool' : 'view');
        this.app.flash('KeyF');
      }
      // Steps where nothing new happens go by fast; the rest at the speed picked.
      this.app.warp = leg?.fastForward && !this.slowAll ? Math.max(this.chosenWarp, FAST_FORWARD) : this.chosenWarp;
      this.lastLeg = pilot.index;
    }
    // The keys for this step glow on screen; the ones the autopilot is using light up as it goes.
    this.app.hint(leg ? legCodes(leg.keys) : []);
    if (!leg) return;
    const warp = this.app.warp;
    this.coach.show({
      title: leg.caption,
      step: `${pilot.index + 1}/${pilot.legs.length}`,
      frame: this.app.steer,
      body: leg.note,
      keys: leg.keys || undefined,
      actions: [
        {
          label: `Speed ${warp}×`,
          onClick: () => {
            this.chosenWarp = WARPS[(WARPS.indexOf(warp) + 1) % WARPS.length];
            // Slowed while fast-forwarding: the player wants to watch it, so nothing more is sped up.
            if (leg.fastForward) this.slowAll = true;
            this.app.warp = this.chosenWarp;
          },
        },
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
    if (grapple.state === 'drawing') return plain('Grabbing…', 'The claw is closing on the handle. Hold still.', undefined, 'good');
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
    // Just put a panel in: back the claw off its handle first.
    if (this.releasedPin >= 0 && s.data.time - this.latchedAt < 30) {
      const pin = s.grapple.sitePose(s.data, this.releasedPin).pos;
      if (vnorm(vsub(toolPose(s).pos, pin)) < 0.1) {
        const done = assembly.order[assembly.next - 1];
        const cue = backOffCue(this.app.steerBasis(), s.target.quat);
        return cueing(cue, { body: `${capitalize(done.label)} is in! Back off its handle, then go for ${label}.`, actions, progress });
      }
      this.releasedPin = -1;
    }
    if (!approach) return plain(`Fly to ${label}’s handle`, 'Stop about 25 cm out from it. The line from the tool points at it.', 'W A S D · Q E');
    cueing(grabCue(approach, this.app.steerBasis(), this.cue, grapple.limits, this.stop), { actions, progress });
  }
}
