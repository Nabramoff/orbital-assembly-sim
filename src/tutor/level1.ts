import type { Session } from '../sim/session';
import type { Approach } from '../sim/grapple';
import type { BayAlignment } from '../sim/assembly';
import { Autopilot, panelLegs, type Leg } from '../sim/autopilot';
import type { Coach, CoachAction } from '../ui/coach';
import type { Tone } from '../ui/panels';

/** briefing: what the mission is · demo: the autopilot fits panel 1 · play: the player flies, with tips. */
export type Level1Stage = 'briefing' | 'demo' | 'play';

/** What the tutor needs from the app. */
export interface Level1App {
  readonly session: Session;
  /** Back to the start of the level (the app resets its readouts, then calls the tutor's reset). */
  restart(): void;
  /** Which way the move keys steer: by the view, or by the tool. */
  setFrame(frame: 'view' | 'tool'): void;
  /** Lights a key cap for a moment, as if it had been pressed. */
  flash(code: string): void;
  say(text: string, tone?: Tone, ms?: number): void;
  /** Sim speed: 1 is real time. */
  warp: number;
}

type Tip = { title: string; body: string; keys?: string; tone?: Tone };

const WARPS = [1, 2, 4];
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);
const usesToolFrame = (leg: Leg | null) => !!leg && /(^|\s)F(\s|$)/.test(leg.keys);

/**
 * Mission 1's guide, in the coach card: the briefing, then (if the player wants it) the autopilot
 * fitting panel 1 one step at a time, captioned, with the keys it would be pressing lit on screen; then
 * tips for the player's own panel that follow what they're doing. Any key, a drag of the target, or
 * "Take over" hands the arm back mid-demo.
 */
export class Level1Tutor {
  stage: Level1Stage = 'briefing';
  autopilot: Autopilot | null = null;
  /** How many panels the autopilot put in this run (for the end card). */
  demoPanels = 0;
  tips = true;
  private briefed = false;
  private lastNext = 0;
  private latchedAt = -Infinity;
  private lastLeg = -1;

  constructor(
    private readonly app: Level1App,
    private readonly coach: Coach,
  ) {}

  /** After a restart: the briefing the first time round, then straight back to flying. */
  reset(): void {
    this.app.session.pilot = null;
    this.autopilot = null;
    this.demoPanels = 0;
    this.lastNext = 0;
    this.latchedAt = -Infinity;
    this.lastLeg = -1;
    this.app.warp = 1;
    this.stage = this.briefed ? 'play' : 'briefing';
  }

  /** The briefing holds the sim still until it's answered. */
  get blocking(): boolean {
    return this.stage === 'briefing';
  }

  /** Restarts the level with the autopilot flying panel 1. */
  startDemo(): void {
    this.briefed = true;
    this.app.restart();
    const s = this.app.session;
    this.autopilot = new Autopilot(s, panelLegs(s, 0));
    s.pilot = this.autopilot;
    this.stage = 'demo';
  }

  skipDemo(): void {
    this.briefed = true;
    this.stage = 'play';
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

    if (this.stage === 'briefing') return this.showBriefing();
    if (this.stage === 'demo') {
      const pilot = this.autopilot!;
      if (pilot.state === 'running') return this.showDemo(pilot);
      this.app.setFrame('view');
      this.latchedAt = -Infinity; // the demo has already backed off and brought the arm home
      if (pilot.state === 'done') this.takeOver(`Panel 1 is in, and the arm is home. Your turn: panel 2 into bay 2, on the left.`);
      else this.takeOver(`The demo stopped (${pilot.failure}). You have the controls.`);
    }
    this.showPlay(approach, alignment);
  }

  private showBriefing(): void {
    this.coach.show({
      kicker: 'MISSION 1 · SOLAR PANEL REPAIR',
      title: 'Fit two new solar panels',
      body: 'The servicer has lost the solar panels from both its sides, and two replacements drift alongside. Panel 1 goes into bay 1 on the right, panel 2 into bay 2 on the left. Watch the autopilot fit panel 1, step by step, with the keys it would press lit up below; then panel 2 is yours.',
      actions: [
        { label: 'Watch the demo ▸', primary: true, onClick: () => this.startDemo() },
        { label: 'Skip: I’ll fly both', onClick: () => this.skipDemo() },
      ],
    });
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
      kicker: `DEMO · PANEL 1 · STEP ${pilot.index + 1} OF ${pilot.legs.length}`,
      title: leg.caption,
      body: leg.note,
      keys: leg.keys || undefined,
      actions: [
        { label: 'Take over', primary: true, onClick: () => this.takeOver() },
        { label: warp === 1 ? 'Speed up ▸▸' : `${warp}× speed`, onClick: () => (this.app.warp = WARPS[(WARPS.indexOf(warp) + 1) % WARPS.length]) },
      ],
      progress: pilot.index / pilot.legs.length,
    });
  }

  private showPlay(approach: Approach | null, alignment: BayAlignment | null): void {
    const s = this.app.session;
    const assembly = s.assembly!;
    if (!this.tips || s.mission.state !== 'running' || assembly.phase === 'complete') return this.coach.hide();
    const k = assembly.next;
    const tip = this.tip(approach, alignment);
    const actions: CoachAction[] = [{ label: 'Hide tips (G)', onClick: () => (this.tips = false) }];
    if (k === 0 && s.grapple.state === 'open') actions.unshift({ label: 'Watch the demo', onClick: () => this.startDemo() });
    this.coach.show({
      kicker: `MISSION 1 · PANEL ${k + 1} OF ${assembly.count}${this.demoPanels > 0 ? ' · YOUR TURN' : ''}`,
      title: tip.title,
      body: tip.body,
      keys: tip.keys,
      tone: tip.tone,
      actions,
      progress: k / assembly.count,
    });
  }

  /** What to do next, from where things stand. */
  private tip(approach: Approach | null, a: BayAlignment | null): Tip {
    const s = this.app.session;
    const assembly = s.assembly!;
    const grapple = s.grapple;
    const slot = assembly.order[assembly.next];
    const label = slot.label;
    const latch = assembly.config.latch;
    if (assembly.phase === 'seating') return { title: `The latch has ${label}`, body: `It’s drawing the panel the last few centimetres into ${slot.bay}. Hold still.`, tone: 'good' };
    if (grapple.state === 'drawing') return { title: 'Grabbing…', body: 'The latch turns the tool to the pin’s key and draws the pin into the seat.', tone: 'good' };
    if (assembly.holdingNext() && a) {
      if (a.distance > 0.4)
        return {
          title: `Carry ${label} to ${slot.bay}`,
          body: 'Lift it clear first (E), then turn it to face out like the glowing ghost (U O), then bring it round. Slowly: a swinging panel shoves the bus.',
          keys: 'E · U O · W A S D · Q E',
        };
      if (a.angleDeg > latch.angleDeg)
        return {
          title: `Square ${label} up with ${slot.bay}`,
          body: 'Turn it until it matches the ghost: the ALIGN diamond in the middle and the roll tick under the mark.',
          keys: 'U O · I K · J L',
        };
      if (a.distance > latch.distance)
        return {
          title: `Push ${label} into ${slot.bay}`,
          body: `Slowly, under ${latch.speed * 100} cm/s: hold Shift. Keep the ALIGN dot in the middle; inside ${latch.distance * 100} cm the latch takes over.`,
          keys: 'Shift + W A S D · Q E',
        };
      return { title: 'Steady…', body: `Inside the envelope: slow to under ${latch.speed * 100} cm/s and ${latch.rateDeg}°/s and the latch takes it.` };
    }
    if (assembly.next > 0 && s.data.time - this.latchedAt < 15) {
      const done = assembly.order[assembly.next - 1];
      return {
        title: `${capitalize(done.label)} is in!`,
        body: `The bay’s latch holds it, and the grip has let go. Back the tool off the pin (F, then S), raise the arm clear, and go for ${label}.`,
        keys: 'F · S · E',
        tone: 'good',
      };
    }
    if (!approach) return { title: `Go for ${label}`, body: 'Fly the tool to its grapple pin.', keys: 'W A S D · Q E' };
    if (approach.distance > 0.32)
      return {
        title: `Fly to ${label}’s grapple pin`,
        body: 'Move first, turn later: bring the tool about 25 cm out along the pin (the stub on the panel’s face, tagged). The line from the tool points at it.',
        keys: 'W A S D · Q E',
      };
    if (approach.angleDeg > 12)
      return {
        title: 'Point the tool down the pin',
        body: 'Turn until the ALIGN diamond sits in the middle. In the BORESIGHT view, the pin’s knob comes onto the crosshair.',
        keys: 'I K · J L',
      };
    if (approach.distance > 0.04)
      return {
        title: 'Close in slowly along the pin',
        body: 'F makes the move keys steer by the tool: then Shift + W creeps straight in. Keep the ALIGN dot in the middle.',
        keys: 'F · Shift + W',
      };
    if (!approach.ready) return { title: 'Steady…', body: 'Close enough. Slow to under 3 cm/s and 3°/s.' };
    return { title: `Grab ${label}: press Space`, body: 'Every ALIGN check is green.', keys: 'Space', tone: 'good' };
  }
}
