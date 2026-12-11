import type { Session } from '../sim/session';
import type { Approach } from '../sim/grapple';
import type { BayAlignment } from '../sim/assembly';
import { Autopilot, panelLegs, type Leg } from '../sim/autopilot';
import type { Coach, CoachAction } from '../ui/coach';
import type { Tone } from '../ui/panels';
import { paced, trainingRun, type TrainingHooks } from './training';

/** watch: the autopilot flies, captioned · handover: it has fitted panel 1, and offers panel 2 · play: the player flies, with tips. */
export type Level1Stage = 'watch' | 'handover' | 'play';

/** What the tutor needs from the app: the training's switches, and these. */
export interface Level1App extends TrainingHooks {
  readonly session: Session;
  /** Which way the move keys steer: by the view, or by the tool. */
  setFrame(frame: 'view' | 'tool'): void;
  say(text: string, tone?: Tone, ms?: number): void;
  /** Sim speed: 1 is real time. */
  warp: number;
}

type Tip = { title: string; body?: string; keys?: string; tone?: Tone };

const WARPS = [1, 2, 4];
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);
const usesToolFrame = (leg: Leg | null) => !!leg && /(^|\s)F(\s|$)/.test(leg.keys);

/**
 * Mission 1's guide, in the coach card. In the training, the autopilot shows what the wheels and
 * thrusters do, then fits panel 1 one step at a time, captioned, with the keys it would be pressing
 * lit on screen. Then the player fits panel 2, or watches the autopilot fit that one too. A move key,
 * a drag of the target, or "Take over" hands the arm back at any point. From then on (or from the
 * start, in the mission proper) tips follow what the player is doing.
 */
export class Level1Tutor {
  /** 'training': every run starts with the autopilot showing how. 'solo': the player fits both panels. */
  mode: 'training' | 'solo' = 'solo';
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
    this.app.warp = 1;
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

  /** Call every frame, with the grapple's approach and the held panel's alignment (or null). */
  update(approach: Approach | null, alignment: BayAlignment | null): void {
    const s = this.app.session;
    const assembly = s.assembly!;
    if (assembly.next > this.lastNext) {
      this.latchedAt = s.data.time;
      if (this.stage === 'watch') this.autopilotPanels = assembly.next;
    }
    this.lastNext = assembly.next;

    if (this.stage === 'watch') {
      const pilot = this.autopilot!;
      if (pilot.state === 'running') return this.showWatch(pilot);
      this.app.setFrame('view');
      this.latchedAt = -Infinity; // the autopilot has already backed off and brought the arm home
      if (pilot.state === 'failed') this.takeOver(`The autopilot stopped (${pilot.failure}). You have the controls.`);
      else {
        this.fly(null);
        if (assembly.phase !== 'complete') this.stage = 'handover';
      }
    }
    if (this.stage === 'handover') return this.showHandover();
    this.showPlay(approach, alignment);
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
      this.lastLeg = pilot.index;
    }
    if (!leg) return;
    const warp = this.app.warp;
    this.coach.show({
      title: leg.caption,
      step: `${pilot.index + 1}/${pilot.legs.length}`,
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

  private showPlay(approach: Approach | null, alignment: BayAlignment | null): void {
    const s = this.app.session;
    const assembly = s.assembly!;
    if (!this.tips || s.mission.state !== 'running' || assembly.phase === 'complete') return this.coach.hide();
    const tip = this.tip(approach, alignment);
    const actions: CoachAction[] = [{ label: 'Hide tips', onClick: () => (this.tips = false) }];
    this.coach.show({ ...tip, actions, progress: assembly.next / assembly.count });
  }

  /** What to do next, from where things stand. */
  private tip(approach: Approach | null, a: BayAlignment | null): Tip {
    const s = this.app.session;
    const assembly = s.assembly!;
    const grapple = s.grapple;
    const slot = assembly.order[assembly.next];
    const label = slot.label;
    const latch = assembly.config.latch;
    if (assembly.phase === 'seating') return { title: 'Latching…', body: `The bay is pulling ${label} in. Hold still.`, tone: 'good' };
    if (grapple.state === 'drawing') return { title: 'Grabbing…', body: 'The jaws are closing on the pin.', tone: 'good' };
    if (assembly.holdingNext() && a) {
      if (a.distance > 0.4)
        return {
          title: `Carry ${label} to ${slot.bay}`,
          body: 'Lift it clear, turn it to match the glowing ghost, then bring it round slowly.',
          keys: 'E · U O · W A S D',
        };
      if (a.angleDeg > latch.angleDeg) return { title: `Square it up with ${slot.bay}`, body: 'Turn it until it matches the ghost.', keys: 'U O · I K · J L' };
      if (a.distance > latch.distance)
        return { title: 'Ease it in', body: `Hold Shift and push it into the ghost. Within ${latch.distance * 100} cm the latch takes over.`, keys: 'Shift + W A S D' };
      return { title: 'Steady…', body: 'Slow down and the latch will take it.' };
    }
    if (assembly.next > 0 && s.data.time - this.latchedAt < 15) {
      const done = assembly.order[assembly.next - 1];
      return { title: `${capitalize(done.label)} is in!`, body: `Back off the pin, lift clear, then go for ${label}.`, keys: 'F · S · E', tone: 'good' };
    }
    if (!approach || approach.distance > 0.32)
      return { title: `Fly to ${label}’s pin`, body: 'Stop about 25 cm out. The line from the tool points at it.', keys: 'W A S D · Q E' };
    if (approach.angleDeg > 12) return { title: 'Point the tool down the pin', body: 'Turn until the pin sits on the tool camera’s crosshair.', keys: 'I K · J L' };
    if (approach.distance > 0.04) return { title: 'Close in slowly', body: 'Press F to steer along the tool, then hold Shift and W until the ball is in the flashing ring.', keys: 'F · Shift + W' };
    if (!approach.ready) return { title: 'Steady…', body: 'Slow down to under 3 cm/s.' };
    return { title: 'Press Space to grab', keys: 'Space', tone: 'good' };
  }
}
