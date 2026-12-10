import type { Session } from '../sim/session';
import type { Approach } from '../sim/grapple';
import type { BayAlignment } from '../sim/assembly';
import { Autopilot, panelLegs, type Leg } from '../sim/autopilot';
import type { Coach, CoachAction } from '../ui/coach';
import type { Tone } from '../ui/panels';

/** demo: the autopilot fits panel 1, captioned · play: the player flies, with tips. */
export type Level1Stage = 'demo' | 'play';

/** What the tutor needs from the app. */
export interface Level1App {
  readonly session: Session;
  /** Which way the move keys steer: by the view, or by the tool. */
  setFrame(frame: 'view' | 'tool'): void;
  /** Lights a key cap for a moment, as if it had been pressed. */
  flash(code: string): void;
  say(text: string, tone?: Tone, ms?: number): void;
  /** Sim speed: 1 is real time. */
  warp: number;
}

type Tip = { title: string; body?: string; keys?: string; tone?: Tone };

const WARPS = [1, 2, 4];
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);
const usesToolFrame = (leg: Leg | null) => !!leg && /(^|\s)F(\s|$)/.test(leg.keys);

/**
 * Mission 1's guide, in the coach card. In the demo, the autopilot fits panel 1 one step at a time,
 * captioned, with the keys it would be pressing lit on screen; any key, a drag of the target, or
 * "Take over" hands the arm back. Then (or straight away, in the mission proper) tips that follow
 * what the player is doing.
 */
export class Level1Tutor {
  /** 'demo': every run starts with the autopilot fitting panel 1. 'solo': the player fits both. */
  mode: 'demo' | 'solo' = 'solo';
  stage: Level1Stage = 'play';
  autopilot: Autopilot | null = null;
  /** How many panels the autopilot put in this run (for the end card). */
  demoPanels = 0;
  tips = true;
  private lastNext = 0;
  private latchedAt = -Infinity;
  private lastLeg = -1;

  constructor(
    private readonly app: Level1App,
    private readonly coach: Coach,
  ) {}

  /** After the session restarts: in the demo the autopilot takes the arm again; otherwise straight to flying. */
  reset(): void {
    const s = this.app.session;
    this.demoPanels = 0;
    this.lastNext = 0;
    this.latchedAt = -Infinity;
    this.lastLeg = -1;
    this.app.warp = 1;
    this.autopilot = this.mode === 'demo' ? new Autopilot(s, panelLegs(s, 0)) : null;
    s.pilot = this.autopilot;
    this.stage = this.autopilot ? 'demo' : 'play';
  }

  /** Hands the arm back to the player, wherever the demo had got to. */
  takeOver(message = 'You have the controls.'): void {
    if (this.stage !== 'demo') return;
    this.app.session.pilot = null;
    this.autopilot = null;
    this.app.warp = 1;
    this.stage = 'play';
    this.app.say(message, 'normal', 6000);
  }

  /** Call every frame, with the grapple's approach and the held panel's alignment (or null). */
  update(approach: Approach | null, alignment: BayAlignment | null): void {
    const s = this.app.session;
    const assembly = s.assembly!;
    if (assembly.next > this.lastNext) {
      this.latchedAt = s.data.time;
      if (this.stage === 'demo') this.demoPanels = assembly.next;
    }
    this.lastNext = assembly.next;

    if (this.stage === 'demo') {
      const pilot = this.autopilot!;
      if (pilot.state === 'running') return this.showDemo(pilot);
      this.app.setFrame('view');
      this.latchedAt = -Infinity; // the demo has already backed off and brought the arm home
      if (pilot.state === 'done') this.takeOver('Panel 1 is in. Your turn: panel 2 goes in bay 2, on the left.');
      else this.takeOver(`The demo stopped (${pilot.failure}). You have the controls.`);
    }
    this.showPlay(approach, alignment);
  }

  private showDemo(pilot: Autopilot): void {
    const leg = pilot.leg;
    // The demo steers by the tool where a person would (closing in on the pin, backing off it).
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
        { label: 'Take over', primary: true, onClick: () => this.takeOver() },
        { label: `Speed ${warp}×`, onClick: () => (this.app.warp = WARPS[(WARPS.indexOf(warp) + 1) % WARPS.length]) },
      ],
      progress: pilot.index / pilot.legs.length,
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
