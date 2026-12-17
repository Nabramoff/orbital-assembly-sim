import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, refreshKinematics, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { Session } from '../src/sim/session';
import { LEVEL1 } from '../src/sim/level';
import { Autopilot, panelLegs, toolPose } from '../src/sim/autopilot';
import { measureLineUp, type LineUp } from '../src/sim/lineUp';
import { jogFor, steerBasis, type SteerBasis, type SteerFrame } from '../src/control/steering';
import { axesFor } from '../src/ui/teleop';
import { bayCue, grabCue, type Cue } from '../src/tutor/guidance';
import { FOLD, instrumentView, refusal, ScopeFold } from '../src/ui/instrument';
import { NEAR_PIN_START } from './nearPin';
import { vdot, vnorm, vscale, vsub, type V3 } from '../src/math';

/**
 * The approach instrument and the line-up reading it shares with the coach and the refused-grab
 * message: what it says in the situations that matter (off the line, ready, one limit out, a fast
 * pass sideways, past the pin, carrying a panel to its bay), for both panels, both steering frames
 * and a turned camera; that its stop point is where the arm really stops; and that taking the
 * reading every frame, at any frame rate, doesn't change the run.
 */

let mj: Mujoco;
let model: MjModel;
let data: MjData;
let s: Session;

beforeAll(async () => {
  mj = await loadMujoco();
  model = loadModel(mj, modelFiles, 'level1.xml');
  data = new mj.MjData(model);
  s = new Session(mj, model, data, { assembly: LEVEL1 });
});

/** A main camera's world matrix (column-major), at `eye`, looking at the arm's workspace, z up. */
function cameraMatrix(eye: V3, at: V3 = [0.3, 0, 0.1]): number[] {
  const back = vsub(eye, at);
  const b = back.map((x) => x / vnorm(back)) as V3;
  const r0: V3 = [-b[1], b[0], 0]; // up × back, with up = +z
  const r = r0.map((x) => x / vnorm(r0)) as V3;
  const u: V3 = [b[1] * r[2] - b[2] * r[1], b[2] * r[0] - b[0] * r[2], b[0] * r[1] - b[1] * r[0]];
  return [...r, 0, ...u, 0, ...b, 0, ...eye, 1];
}
/** Where the app first puts the camera, and the camera swung round to the other side, higher. */
const CAMERA = cameraMatrix([4.7, 1.2, 2.3]);
const CAMERA_TURNED = cameraMatrix([-2.5, -3.8, 2.9]);

/** A player at the keys: the frame and camera they steer by, and the keys they hold. */
class Player {
  frame: SteerFrame = 'tool';
  camera = CAMERA;
  basis(): SteerBasis {
    return steerBasis(this.frame, s.target.quat, this.camera);
  }
  /** Holds these keys (none to let go), exactly as main.ts turns keys into a jog. */
  press(codes: string[]): void {
    const { move, turn, fine } = axesFor(codes);
    s.jog = jogFor(this.basis(), move, turn, fine);
  }
}

/** This moment's reading, from fresh kinematics, as each frame takes it. */
function look(): LineUp {
  refreshKinematics(mj, model, data);
  return measureLineUp(s);
}

function steps(seconds: number): void {
  for (let i = 0; i < Math.round(seconds * 1000); i++) s.step();
}

/** Just off panel 1's pin (25 cm out along it, the pin 6.5 cm to the left); `right` seconds of Shift + D add to the miss. */
function startQuick(right = 0): Player {
  s.reset(NEAR_PIN_START);
  const player = new Player();
  if (right > 0) {
    player.press(['ShiftLeft', 'KeyD']);
    steps(right);
    player.press([]);
    steps(1.5);
  }
  return player;
}

/** Plays by the coach, a cue every 20 ms, until `until` says stop (returning that moment) or the time runs out (null). Never presses Space. */
function coachIn(player: Player, until: (cue: Cue, lu: LineUp) => boolean, limit = 60): { cue: Cue; lu: LineUp } | null {
  let prev: Cue | null = null;
  for (let i = 0; i < limit * 1000; i++) {
    if (i % 20 === 0) {
      const lu = look();
      const cue = grabCue(lu.approach!, player.basis(), prev, s.grapple.limits, lu.scope?.stop);
      prev = cue;
      if (until(cue, lu)) return { cue, lu };
      player.press(cue.codes.includes('Space') ? [] : cue.codes);
    }
    s.step();
  }
  return null;
}

/** Coached in to the pin until Space would grab, then let go and settled: about 1.4 cm out. */
function readyAtPin(player: Player): void {
  expect(coachIn(player, (cue) => cue.step === 'grab')).not.toBeNull();
  player.press([]);
  steps(1.5);
}

const failing = (lu: LineUp) => lu.scope!.checks.filter((c) => !c.ok).map((c) => c.key);
const MOVES = ['KeyD', 'KeyA', 'KeyE', 'KeyQ', 'KeyW', 'KeyS'];

/** Of the six move keys, the one that moves the tool most nearly along `dir` (world), steering by `basis`. */
function bestKey(basis: SteerBasis, dir: V3): string {
  const along = (code: string) => {
    const { move, turn, fine } = axesFor([code]);
    const j = jogFor(basis, move, turn, fine).linear;
    return vdot(j, dir) / vnorm(j);
  };
  return MOVES.reduce((best, k) => (along(k) > along(best) ? k : best));
}

describe('approach instrument: at the pin', () => {
  it('25 cm out, 7 cm off the line: a correction with its key and size; never Space', () => {
    const player = startQuick(0.5);
    const lu = look();
    const sc = lu.scope!;
    expect(sc.kind).toBe('pin');
    expect(sc.index).toBe(s.assembly!.nextTarget);
    expect(sc.along).toBeGreaterThan(0.23);
    expect(sc.lateral).toBeGreaterThan(0.068);
    expect(sc.lateral).toBeLessThan(0.076);
    const cue = grabCue(lu.approach!, player.basis(), null, s.grapple.limits, sc.stop);
    const v = instrumentView(sc, 'Panel 1 pin', player.frame, cue);
    expect(v.next).toMatchObject({ press: 'Shift + A', text: 'move left 7 cm' });
    expect(v.ready).toBe(false);
    // The diamond: to the left of the crosshair, 7 of the scope's 8 cm out, level with it.
    expect(v.mark.x).toBeLessThan(-0.84);
    expect(v.mark.x).toBeGreaterThan(-0.96);
    expect(Math.abs(v.mark.y)).toBeLessThan(0.1);
    expect(v.mark).toMatchObject({ edge: false, behind: false });
    // The ring is the 2 cm limit at zero depth.
    expect(v.ring).toBeCloseTo(0.25, 9);
    expect(v.ringLabel).toBe('2 cm');
    expect(v.rows.map((r) => [r.key, r.ok])).toEqual([
      ['range', false],
      ['angle', true],
      ['roll', true],
      ['speed', true],
      ['spin', true],
    ]);
    expect(v.rows[0].value).toMatch(/^2[4-7] cm$/);
    expect(v.rows[0].limit).toBe('≤ 2 cm');
    expect(v.closing.text).toBe('Holding the gap');
    expect(v.stop.text).toBe('stopped');
    expect(refusal(sc)[0]).toBe('Too far to grab');
  });

  it('at about 1.4 cm with every limit inside: Space, exactly when the grapple would take it', () => {
    const player = startQuick();
    readyAtPin(player);
    const lu = look();
    const sc = lu.scope!;
    expect(sc.distance).toBeGreaterThan(0.009);
    expect(sc.distance).toBeLessThan(0.018);
    expect(failing(lu)).toEqual([]);
    expect(sc.ready).toBe(true);
    expect(sc.ready).toBe(lu.approach!.ready);
    const cue = grabCue(lu.approach!, player.basis(), null, s.grapple.limits, sc.stop);
    const v = instrumentView(sc, 'Panel 1 pin', player.frame, cue);
    expect(v.ready).toBe(true);
    expect(v.next).toMatchObject({ press: 'Space', text: 'grab' });
    expect(Math.hypot(v.mark.x, v.mark.y)).toBeLessThan(v.ring);
    expect(v.rows.every((r) => r.ok)).toBe(true);
    // And it does take.
    expect(s.grab()).toBe('drawing');
    // While the claw draws it in, the limits and the stop point are beside the point: no Space, no green.
    steps(0.3);
    const during = look().scope!;
    expect(during.engaged).toBe(true);
    const dv = instrumentView(during, 'Panel 1 pin', player.frame, null);
    expect(dv).toMatchObject({ ready: false, engaged: true, stop: { text: 'drawing the handle in' } });
    expect(dv.depth.stop).toBeNull();
  }, 120_000);

  it('turning too fast while barely moving: says "Reduce spin", and the grab says why', () => {
    const player = startQuick();
    readyAtPin(player);
    player.press(['ShiftLeft', 'KeyJ']); // swing left, slowly: 5°/s, against a 3°/s limit
    steps(0.8);
    const lu = look();
    expect(lu.approach!.speed).toBeLessThan(0.01);
    expect(failing(lu)).toEqual(['spin']);
    const cue = grabCue(lu.approach!, player.basis(), null, s.grapple.limits, lu.scope!.stop);
    expect(cue.text).toBe('Reduce spin');
    const v = instrumentView(lu.scope!, 'Panel 1 pin', player.frame, cue);
    expect(v.next?.text).toBe('Reduce spin');
    expect(v.rows.find((r) => r.key === 'spin')).toMatchObject({ ok: false, limit: '≤ 3' });
    const [headline, why] = refusal(lu.scope);
    expect(headline).toBe('Turning too fast');
    expect(why).toMatch(/^Turning \d+\.\d°\/s against it: under 3°\/s\.$/);
    expect(s.grab()).toBe('not-ready');
  }, 120_000);

  it('a fast pass sideways: speed fails though the gap is holding (closing rate apart from speed)', () => {
    const player = startQuick();
    // Straight in along the tool, slowly, to 1.5 cm out, the pin still 6.5 cm to the left: the bar
    // just in front of the claw, the grab point over it but well off its middle.
    player.press(['ShiftLeft', 'KeyW']);
    let lu = look();
    for (let i = 0; i < 30_000 && lu.approach!.along > 0.025; i++) {
      s.step();
      if (i % 20 === 0) lu = look();
    }
    player.press([]);
    steps(2);
    lu = look();
    expect(lu.approach!.along).toBeGreaterThan(0.01);
    expect(lu.approach!.along).toBeLessThan(0.02);
    expect(failing(lu)).toEqual(['range']);
    // Then across the pin's line at full speed. Where it crosses, the gap is all straight ahead.
    player.press(['KeyA']);
    let best: LineUp | null = null;
    let contacts = 0;
    for (let i = 0; i < 4000; i++) {
      s.step();
      contacts = Math.max(contacts, data.ncon);
      if (i % 4) continue;
      const l = look();
      if (!best || l.approach!.lateralMiss < best.approach!.lateralMiss) best = l;
      else if (l.approach!.lateralMiss > best.approach!.lateralMiss + 0.01) break; // past it
    }
    player.press([]);
    expect(contacts).toBe(0);
    const sc = best!.scope!;
    expect(sc.lateral).toBeLessThan(0.006);
    expect(best!.approach!.speed).toBeGreaterThan(0.04);
    expect(Math.abs(sc.closing)).toBeLessThan(0.005);
    expect(failing(best!)).toEqual(['speed']);
    const cue = grabCue(best!.approach!, player.basis(), null, s.grapple.limits, sc.stop);
    expect(cue.text).toBe('Slow down');
    const v = instrumentView(sc, 'Panel 1 pin', player.frame, cue);
    expect(v.rows.find((r) => r.key === 'speed')!.ok).toBe(false);
    expect(v.closing.text).toMatch(/^(Holding the gap|(Closing|Opening) 0\.[0-4] cm\/s)$/);
    expect(refusal(sc)[0]).toBe('Moving too fast');
  }, 120_000);

  it('past the pin: marks it behind and says to back off along the tool', () => {
    const player = startQuick(0.5);
    // Down 8 cm, away from the panel, so the bar clears the palm (it passes over it in the tool
    // camera), then straight along the tool until the pin is 3 cm behind the grab point.
    player.press(['ShiftLeft', 'KeyQ']);
    steps(4);
    player.press([]);
    steps(1.5);
    const basis = steerBasis('tool', s.target.quat, CAMERA);
    expect(vdot(look().approach!.lateral, basis.up)).toBeGreaterThan(0.075);
    s.jog = { linear: vscale(basis.forward, 0.02), angular: [0, 0, 0] };
    let lu = look();
    let contacts = 0;
    for (let i = 0; i < 20_000 && lu.approach!.along > -0.03; i++) {
      s.step();
      contacts = Math.max(contacts, data.ncon);
      if (i % 20 === 0) lu = look();
    }
    player.press([]);
    steps(1.5);
    expect(contacts).toBe(0);
    lu = look();
    const sc = lu.scope!;
    expect(sc.along).toBeLessThan(-0.02);
    const cue = grabCue(lu.approach!, player.basis(), null, s.grapple.limits, sc.stop);
    expect(cue).toMatchObject({ step: 'back', press: 'S' });
    const v = instrumentView(sc, 'Panel 1 pin', player.frame, cue);
    expect(v.mark.behind).toBe(true);
    expect(v.aim).toBeNull();
    expect(v.depth.along).toBeLessThan(0);
    expect(v.next?.press).toBe('S');
  }, 120_000);

  it('works the same on either panel: off the line, then coached in to Space and a real grab', () => {
    for (const k of [0, 1]) {
      s.reset();
      s.attitude.enabled = true;
      s.rcs.enabled = false;
      s.setOrbit(false);
      s.mission.mode = 'sandbox';
      const slot = s.assembly!.order[k];
      for (const o of s.assembly!.order) {
        if (o.target === slot.target) s.grapple.disabled.delete(o.target);
        else s.grapple.disabled.add(o.target);
      }
      // The autopilot lines the tool up 25 cm out along this panel's pin.
      const legs = panelLegs(s, k);
      const pilot = new Autopilot(s, legs.slice(0, legs.findIndex((l) => l.caption === 'Hold still') + 1));
      s.pilot = pilot;
      for (let i = 0; i < 120_000 && pilot.state === 'running'; i++) s.step();
      expect(pilot.state, `panel ${k + 1}`).toBe('done');
      s.pilot = null;
      // Two seconds of Shift + D: the pin is now off to the tool camera's left.
      const player = new Player();
      player.press(['ShiftLeft', 'KeyD']);
      steps(2);
      player.press([]);
      steps(1.5);
      const lu = look();
      expect(lu.scope!.index, `panel ${k + 1}`).toBe(slot.target);
      expect(lu.scope!.lateral).toBeGreaterThan(0.03);
      const first = grabCue(lu.approach!, player.basis(), null, s.grapple.limits, lu.scope!.stop);
      expect(first, `panel ${k + 1}`).toMatchObject({ step: 'center', press: 'Shift + A' });
      expect(instrumentView(lu.scope!, '', player.frame, first).mark.x).toBeLessThan(-0.35);
      readyAtPin(player);
      const at = look();
      const cue = grabCue(at.approach!, player.basis(), null, s.grapple.limits, at.scope!.stop);
      expect(instrumentView(at.scope!, '', player.frame, cue).next?.press, `panel ${k + 1}`).toBe('Space');
      expect(s.grab()).toBe('drawing');
      for (let i = 0; i < 10_000 && s.grapple.state === 'drawing'; i++) s.step();
      expect(s.grapple.state, `panel ${k + 1}`).toBe('latched');
      expect(s.grapple.heldBody).toBe(slot.panel);
    }
  }, 240_000);

  it('steering frame and camera change the keys, not the reading', () => {
    const player = startQuick(0.5);
    const lu = look();
    const a = lu.approach!;
    const toward = vscale(a.lateral, 1 / vnorm(a.lateral));
    const picture = instrumentView(lu.scope!, '', 'tool', null);
    const keys = new Set<string>();
    for (const [frame, camera] of [
      ['tool', CAMERA],
      ['view', CAMERA],
      ['view', CAMERA_TURNED],
    ] as [SteerFrame, number[]][]) {
      player.frame = frame;
      player.camera = camera;
      const basis = player.basis();
      const cue = grabCue(a, basis, null, s.grapple.limits, lu.scope!.stop);
      expect(cue.step, `${frame}`).toBe('center');
      // Its key is the one of the six that moves the tool most nearly onto the pin's line.
      const key = cue.codes.find((c) => c !== 'ShiftLeft')!;
      expect(key, `${frame}`).toBe(bestKey(basis, toward));
      keys.add(key);
      const v = instrumentView(lu.scope!, '', frame, cue);
      expect(v.frame).toBe(frame);
      expect(v.mark).toEqual(picture.mark);
      expect(v.rows).toEqual(picture.rows);
    }
    expect(keys.size).toBeGreaterThan(1);
  });
});

describe('approach instrument: at the bay', () => {
  it('carrying a panel, it reads the bay, with the roll, and never invites letting go', () => {
    s.reset();
    s.attitude.enabled = true;
    s.rcs.enabled = false;
    s.setOrbit(false);
    s.mission.mode = 'sandbox';
    const pilot = new Autopilot(s, panelLegs(s, 0));
    s.pilot = pilot;
    const latch = s.assembly!.config.latch;
    const players = (['view', 'tool'] as SteerFrame[]).map((f) => Object.assign(new Player(), { frame: f }));
    const prev: (Cue | null)[] = [null, null];
    let ticks = 0;
    let near = 0;
    let seating = 0;
    let rolls = 0;
    let eases = 0;
    for (let i = 0; i < 200_000 && s.assembly!.next === 0 && pilot.state === 'running'; i++) {
      s.step();
      if (i % 20) continue;
      const lu = look();
      if (s.grapple.state !== 'latched' || !lu.alignment) continue;
      const sc = lu.scope!;
      expect(sc.kind).toBe('bay');
      expect(sc.index).toBe(0);
      expect(sc.limits).toEqual(latch);
      expect(sc.distance).toBeCloseTo(lu.alignment.distance, 12);
      expect(vnorm(sc.rel)).toBeCloseTo(sc.distance, 9);
      expect(sc.ready).toBe(lu.alignment.ready);
      players.forEach((player, k) => {
        const cue = bayCue(lu.alignment!, player.basis(), prev[k], latch, sc.stop);
        prev[k] = cue ?? prev[k];
        expect(cue?.codes ?? []).not.toContain('Space');
        const v = instrumentView(sc, 'Bay 1', player.frame, cue);
        expect(v.next?.press ?? '').not.toContain('Space');
        // An "ease it" key moves the panel toward the bay, in either frame.
        if (cue?.step === 'ease') {
          const { move, turn, fine } = axesFor(cue.codes);
          expect(vdot(jogFor(player.basis(), move, turn, fine).linear, lu.alignment!.offset)).toBeGreaterThan(0);
          eases++;
        }
        if (k === 0) {
          if (sc.engaged) {
            seating++;
            expect(v).toMatchObject({ ready: false, engaged: true });
            expect(v.depth.stop).toBeNull();
          }
          if (v.rollLabel.startsWith('Roll')) rolls++;
          expect(v.ringLabel).toBe('5 cm');
        }
      });
      ticks++;
      if (sc.distance < FOLD.open) near++;
    }
    expect(s.assembly!.next).toBe(1);
    expect(ticks).toBeGreaterThan(200);
    expect(near).toBeGreaterThan(50);
    expect(seating).toBeGreaterThan(0);
    expect(rolls).toBe(ticks);
    expect(eases).toBeGreaterThan(0);
  }, 240_000);
});

describe('approach instrument: the stop point', () => {
  it('is where the tool really stops, and at full speed warns well before the capture zone', () => {
    // Off the pin's line (nothing to hit): full speed along the tool for 2.5 s, then let go.
    let player = startQuick();
    player.press(['KeyW']);
    steps(2.5);
    let lu = look();
    const st = lu.scope!.stop;
    expect(st.available).toBe(true);
    expect(lu.approach!.closing).toBeGreaterThan(0.06);
    expect(instrumentView(lu.scope!, '', 'tool', null).stop.text).toMatch(/^stops in 1\d cm$/);
    const from = toolPose(s).pos;
    player.press([]);
    steps(5);
    lu = look();
    const travelled = vnorm(vsub(toolPose(s).pos, from));
    expect(Math.abs(travelled - st.travel)).toBeLessThan(0.005);
    expect(Math.abs(lu.scope!.along - st.rel[2])).toBeLessThan(0.005);
    expect(Math.abs(lu.scope!.rel[0] - st.rel[0])).toBeLessThan(0.005);

    // Centred, then full speed at the pin: first "slow down", then the stop alarm, both long before 4 cm.
    player = startQuick();
    player.press(['ShiftLeft', 'KeyA']);
    steps(3);
    player.press([]);
    steps(1);
    player.press(['KeyW']);
    let prev: Cue | null = null;
    let slowAt = -1;
    let alarmAt = -1;
    for (let i = 0; i < 10_000 && alarmAt < 0; i++) {
      s.step();
      if (i % 20) continue;
      const l = look();
      const cue = grabCue(l.approach!, player.basis(), prev, s.grapple.limits, l.scope!.stop);
      prev = cue;
      if (slowAt < 0 && cue.step === 'slow') slowAt = l.scope!.distance;
      if (instrumentView(l.scope!, '', 'tool', cue).stop.tone === 'alarm') {
        alarmAt = l.scope!.distance;
        expect(cue.step).toBe('stop');
      }
    }
    player.press([]);
    expect(slowAt).toBeGreaterThan(0.18);
    expect(alarmAt).toBeGreaterThan(0.1);
  }, 120_000);
});

describe('approach instrument: frame rate', () => {
  it('reading it every frame changes nothing: the same run at 30, 60 or 144 frames a second, or none, in orbit with thrusters firing', () => {
    const run = (every: number) => {
      s.setOrbit(true);
      s.rcs.enabled = true;
      s.attitude.enabled = false;
      s.reset(NEAR_PIN_START);
      // A spin the wheels aren't holding: the thrusters take it.
      data.qvel[s.servicer.busDof + 5] += 0.04;
      const player = new Player();
      const readings = new Map<number, string>();
      const script: [string[], number][] = [
        [['ShiftLeft', 'KeyA'], 1.5],
        [['KeyW'], 1.5],
        [['KeyJ'], 0.5],
        [[], 1.5],
      ];
      let n = 0;
      let fired = false;
      for (const [keys, secs] of script) {
        player.press(keys);
        for (let i = 0; i < secs * 1000; i++, n++) {
          s.step();
          fired ||= s.rcs.firing;
          if (n % every === 0) {
            const l = look();
            if (n % 112 === 0) readings.set(n, JSON.stringify(l.scope));
          }
        }
      }
      const out = { qpos: Array.from(data.qpos as Float64Array), qvel: Array.from(data.qvel as Float64Array), readings, fired, propellant: s.rcs.propellant };
      s.setOrbit(false);
      s.rcs.enabled = false;
      s.attitude.enabled = true;
      return out;
    };
    const none = run(Number.MAX_SAFE_INTEGER);
    const at30 = run(33);
    const at60 = run(16);
    const at144 = run(7);
    expect(none.fired).toBe(true);
    expect(none.propellant).toBeGreaterThan(0);
    for (const r of [at30, at60, at144]) {
      expect(r.qpos).toEqual(none.qpos);
      expect(r.qvel).toEqual(none.qvel);
      expect(r.propellant).toBe(none.propellant);
    }
    // Where two of them took a reading at the same moment, it's the same reading.
    expect(at60.readings.size).toBeGreaterThan(30);
    for (const [n, reading] of at60.readings) expect(at144.readings.get(n)).toBe(reading);
  }, 120_000);
});

describe('approach instrument: folding', () => {
  it('opens within 35 cm, folds beyond 45, and a toggle by hand holds until that changes', () => {
    const f = new ScopeFold();
    expect(FOLD).toEqual({ open: 0.35, close: 0.45 });
    expect(f.update(null)).toBe(false);
    expect(f.update(0.6)).toBe(false);
    expect(f.update(0.4)).toBe(false); // in the gap: stays as it was
    expect(f.update(0.34)).toBe(true);
    expect(f.update(0.44)).toBe(true); // in the gap: stays open
    expect(f.update(0.46)).toBe(false);
    // By hand: open it far off, and it stays open...
    f.toggle();
    expect(f.update(0.8)).toBe(true);
    // ...until it would have opened by itself anyway; then it's automatic again.
    expect(f.update(0.3)).toBe(true);
    expect(f.update(0.5)).toBe(false);
    // Folded by hand up close, it stays folded until it would have folded by itself.
    expect(f.update(0.2)).toBe(true);
    f.toggle();
    expect(f.update(0.1)).toBe(false);
    expect(f.update(0.4)).toBe(false);
    expect(f.update(0.5)).toBe(false);
    expect(f.update(0.3)).toBe(true);
  });
});
