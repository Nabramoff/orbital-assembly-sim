import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, refreshKinematics, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { Session, type SessionSnapshot } from '../src/sim/session';
import { LEVEL1 } from '../src/sim/level';
import type { Approach } from '../src/sim/grapple';
import { measureLineUp, type LineUp } from '../src/sim/lineUp';
import { Autopilot, panelLegs, toolPose } from '../src/sim/autopilot';
import { jogFor, steerBasis, type SteerBasis, type SteerFrame } from '../src/control/steering';
import { axesFor } from '../src/ui/teleop';
import { grabCue, liftCue, type Cue } from '../src/tutor/guidance';
import { LIFT } from '../src/tutor/level1';
import { QUICK_CAPTURE_START } from '../src/tutor/quickCaptureStart';
import { qrotate, vdot, vnorm, vsub, type V3 } from '../src/math';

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

declare const process: { env: Record<string, string | undefined> };

/** The main camera where the app first puts it, looking at the arm's workspace: its world matrix (column-major). */
function cameraMatrix(eye: V3 = [4.7, 1.2, 2.3], at: V3 = [0.3, 0, 0.1]): number[] {
  const back = vsub(eye, at);
  const b = back.map((x) => x / vnorm(back)) as V3;
  const r0: V3 = [-b[1], b[0], 0]; // up × back, with up = +z
  const r = r0.map((x) => x / vnorm(r0)) as V3;
  const u: V3 = [b[1] * r[2] - b[2] * r[1], b[2] * r[0] - b[0] * r[2], b[0] * r[1] - b[1] * r[0]];
  return [...r, 0, ...u, 0, ...b, 0, ...eye, 1];
}
const CAMERA = cameraMatrix();

/** A player at the keys: the frame they steer by, and the keys they hold. */
class Player {
  frame: SteerFrame = 'tool';
  held: string[] = [];
  basis(): SteerBasis {
    return steerBasis(this.frame, s.target.quat, CAMERA);
  }
  /** What the held keys do, exactly as main.ts turns keys into a jog. */
  apply(): void {
    const { move, turn, fine } = axesFor(this.held);
    s.jog = jogFor(this.basis(), move, turn, fine);
  }
}

/** Fresh kinematics, then how the tool lines up with the panel the next bay wants. */
function approach(): Approach {
  refreshKinematics(mj, model, data);
  return s.grapple.approach(data)!;
}

/** Fresh kinematics, then the frame's whole reading, as the app takes it for the coach (with the stop point). */
function look(): LineUp {
  refreshKinematics(mj, model, data);
  return measureLineUp(s);
}

function steps(seconds: number, each?: () => void): void {
  for (let i = 0; i < Math.round(seconds * 1000); i++) {
    if (each && i % 20 === 0) each();
    s.step();
  }
}

/**
 * The Quick Capture's start, derived from the existing approach path: the autopilot flies panel 1's
 * approach up to the tool lined up 25 cm out along the pin, held still; then a slow jog to the right
 * along the tool puts the pin about 6.5 cm to the tool camera's left; then three seconds to settle.
 */
function deriveStart(): SessionSnapshot {
  s.attitude.enabled = true;
  s.rcs.enabled = false;
  s.setOrbit(false);
  s.mission.mode = 'sandbox';
  s.reset();
  const legs = panelLegs(s, 0);
  const pilot = new Autopilot(s, legs.slice(0, legs.findIndex((l) => l.caption === 'Hold still') + 1));
  s.pilot = pilot;
  for (let i = 0; i < 120_000 && pilot.state === 'running'; i++) s.step();
  expect(pilot.state).toBe('done');
  s.pilot = null;
  const player = new Player();
  player.held = ['ShiftLeft', 'KeyD'];
  player.apply();
  steps(3.4);
  player.held = [];
  player.apply();
  // Three seconds to settle: the arm onto its target, the spacecraft back where the wheels hold it.
  // (Not until perfectly still: the panel keeps turning slowly, and its pin with it.)
  steps(3);
  s.mission.mode = 'mission';
  return s.snapshot();
}

const close = (a: readonly number[], b: readonly number[], tol: number) => a.length === b.length && a.every((x, i) => Math.abs(x - b[i]) <= tol);

describe('Quick Capture: the start', () => {
  it('is what the approach path and a jog to the side give (QUICK_CAPTURE_WRITE=1 saves it)', async () => {
    const derived = deriveStart();
    if (process.env.QUICK_CAPTURE_WRITE) {
      const fs = (await import('node:fs' as string)) as { writeFileSync(path: string, text: string): void };
      const text =
        `import type { SessionSnapshot } from '../sim/session';\n\n` +
        `/**\n` +
        ` * Where the training's Quick Capture starts: the tool lined up 25 cm out along panel 1's pin, about\n` +
        ` * 6.5 cm off to the side, nearly parallel, the arm and spacecraft settled and the panels drifting\n` +
        ` * as they had been. It's a real moment of a run (the autopilot's approach, then a slow jog right\n` +
        ` * along the tool), so the physics carries on from it exactly. Generated by tests/quickCapture.test.ts:\n` +
        ` * QUICK_CAPTURE_WRITE=1 npx vitest run tests/quickCapture.test.ts. Don't edit it by hand.\n` +
        ` */\n` +
        `export const QUICK_CAPTURE_START: SessionSnapshot = ${JSON.stringify(derived, null, 2).replace(/\[\s+([^\]]*?)\s+\]/g, (_, inner: string) => `[${inner.split(/,\s+/).join(', ')}]`)};\n`;
      fs.writeFileSync('src/tutor/quickCaptureStart.ts', text);
      return;
    }
    const saved = QUICK_CAPTURE_START;
    expect(close(derived.qpos, saved.qpos, 1e-7), 'qpos').toBe(true);
    expect(close(derived.qvel, saved.qvel, 1e-7), 'qvel').toBe(true);
    expect(close(derived.ctrl, saved.ctrl, 1e-7), 'ctrl').toBe(true);
    expect(close(derived.target.pos, saved.target.pos, 1e-9)).toBe(true);
    expect(derived.phase).toBe(saved.phase);
  }, 120_000);

  it('is 25 cm out along panel 1’s pin, 6–7 cm off its line, nearly parallel, and still', () => {
    s.reset(QUICK_CAPTURE_START);
    const a = approach();
    const zp = qrotate(a.pinQuat, [0, 0, 1]);
    const standoff = -vdot(a.offset, zp);
    expect(a.target).toBe(s.assembly!.nextTarget);
    expect(standoff).toBeGreaterThan(0.23);
    expect(standoff).toBeLessThan(0.27);
    expect(a.lateralMiss).toBeGreaterThan(0.06);
    expect(a.lateralMiss).toBeLessThan(0.07);
    expect(a.angleDeg).toBeLessThan(3);
    // Still, but for the pin's own slow drift as its panel turns (a millimetre or two a second).
    expect(a.speed).toBeLessThan(0.003);
    expect(data.ncon).toBe(0);
    // The pin is to the tool camera's left: −y in the tool's frame.
    expect(vdot(a.lateral, qrotate(a.toolQuat, [0, 1, 0]))).toBeLessThan(-0.06);
  });

  it('restores exactly: the same keys from it give the same run', () => {
    const run = () => {
      s.reset(QUICK_CAPTURE_START);
      const p = new Player();
      p.held = ['ShiftLeft', 'KeyA'];
      p.apply();
      steps(1.5);
      return Array.from(data.qpos as Float64Array);
    };
    expect(run()).toEqual(run());
  });
});

/**
 * Plays from the Quick Capture's start doing just what the coach says: holds the keys of each cue,
 * presses Space on "grab", lets go of everything on cues with no keys. Returns the cues it saw (each
 * new one once) and when the panel latched.
 */
function followCoach(player: Player, limit = 60): { cues: Cue[]; latchedAt: number } {
  const cues: Cue[] = [];
  let prev: Cue | null = null;
  let latchedAt = -1;
  const start = data.time;
  for (let i = 0; i < limit * 1000 && latchedAt < 0; i++) {
    if (i % 20 === 0) {
      if (s.grapple.state === 'latched') latchedAt = data.time - start;
      else if (s.grapple.state === 'open') {
        const lu = look();
        const cue = grabCue(lu.approach!, player.basis(), prev, s.grapple.limits, lu.scope?.stop);
        if (!prev || cue.step !== prev.step || cue.press !== prev.press) cues.push(cue);
        prev = cue;
        if (cue.step === 'grab') {
          player.held = [];
          expect(s.grab()).toBe('drawing');
        } else player.held = cue.codes;
        player.apply();
      } else {
        player.held = [];
        player.apply();
      }
    }
    s.step();
  }
  return { cues, latchedAt };
}

describe('Quick Capture: the coach', () => {
  it('starts with one sideways key: Shift + A, about 7 cm left, steering along the tool', () => {
    s.reset(QUICK_CAPTURE_START);
    const cue = grabCue(approach(), new Player().basis(), null, s.grapple.limits);
    expect(cue.step).toBe('center');
    expect(cue.press).toBe('Shift + A');
    expect(cue.text).toMatch(/^move left [67] cm$/);
  });

  it('follow it, and the panel is caught inside 30 s; lifting by its advice goes up', () => {
    s.reset(QUICK_CAPTURE_START);
    const player = new Player();
    const { cues, latchedAt } = followCoach(player);
    const seq = cues.map((c) => `${c.step}:${c.press}`);
    if (process.env.QUICK_CAPTURE_LOG) console.log(`caught at ${latchedAt.toFixed(1)} s: ${seq.join(' → ')}`);
    expect(latchedAt).toBeGreaterThan(0);
    expect(latchedAt).toBeLessThan(30);
    // Centred first, then closing in, then the grab; never a prompt to switch into the frame it's already in.
    expect(seq.indexOf('center:Shift + A')).toBe(0);
    expect(seq.some((x) => x.startsWith('close:Shift + W'))).toBe(true);
    expect(cues.some((c) => c.codes.includes('KeyF'))).toBe(false);

    // Holding it, steering along the tool: first F, back to the view; then E lifts it straight up.
    const from = toolPose(s).pos[2];
    const panelZ = () => data.xpos[3 * s.assembly!.nextPanel + 2];
    const panelFrom = panelZ();
    const first = liftCue(player.frame, 0, LIFT);
    expect(first.press).toBe('F');
    expect(first.text).toBe('switch to View');
    player.frame = 'view';
    const then = liftCue(player.frame, 0, LIFT);
    expect(then.press).toBe('E');
    player.held = then.codes;
    player.apply();
    steps(1.6);
    player.held = [];
    player.apply();
    steps(3);
    refreshKinematics(mj, model, data);
    expect(toolPose(s).pos[2] - from).toBeGreaterThan(0.08);
    expect(panelZ() - panelFrom).toBeGreaterThan(0.08);
    expect(s.grapple.state).toBe('latched');
  }, 120_000);

  it('regression: 3 s of Shift + A lines it up; what comes next follows the measurement, not the clock', () => {
    s.reset(QUICK_CAPTURE_START);
    const player = new Player();
    let cue = grabCue(approach(), player.basis(), null, s.grapple.limits);
    // Two seconds isn't enough: still off the line, so still a sideways cue.
    player.held = ['ShiftLeft', 'KeyA'];
    player.apply();
    steps(2);
    player.held = [];
    player.apply();
    steps(1);
    cue = grabCue(approach(), player.basis(), cue, s.grapple.limits);
    expect(cue.step).toBe('center');
    // Back to the start: three seconds is, and then it's straight in.
    s.reset(QUICK_CAPTURE_START);
    cue = grabCue(approach(), player.basis(), null, s.grapple.limits);
    player.held = ['ShiftLeft', 'KeyA'];
    player.apply();
    steps(3);
    player.held = [];
    player.apply();
    steps(1);
    const a = approach();
    cue = grabCue(a, player.basis(), cue, s.grapple.limits);
    expect(a.lateralMiss).toBeLessThan(0.015);
    expect(cue.step).toBe('close');
    expect(cue.press).toBe('Shift + W');
    const { latchedAt } = followCoach(player);
    expect(latchedAt).toBeGreaterThan(0);
  }, 120_000);

  it('never prompts forward while the pin is 7 cm off the tool’s line, steering either way', () => {
    for (const frame of ['tool', 'view'] as SteerFrame[]) {
      s.reset(QUICK_CAPTURE_START);
      const player = new Player();
      // A little further right, to a 7 cm miss.
      player.held = ['ShiftLeft', 'KeyD'];
      player.apply();
      steps(0.5);
      player.held = [];
      player.apply();
      steps(1.5);
      player.frame = frame;
      // Then straight in along the tool regardless, past the pin: what does the coach say on the way?
      const along = steerBasis('tool', s.target.quat, CAMERA).forward;
      s.jog = { linear: along.map((x) => x * 0.02) as V3, angular: [0, 0, 0] };
      let prev: Cue | null = null;
      let a = approach();
      expect(a.lateralMiss).toBeGreaterThan(0.068);
      const seen = new Set<string>();
      for (let i = 0; i < 20_000 && a.along > -0.02; i++) {
        s.step();
        if (i % 50) continue;
        const lu = look();
        a = lu.approach!;
        prev = grabCue(a, player.basis(), prev, s.grapple.limits, lu.scope?.stop);
        seen.add(prev.step);
        // The key that would move the tool along its own axis, toward the pin, in this frame.
        const b = player.basis();
        const c = [vdot(along, b.right), vdot(along, b.up), vdot(along, b.forward)];
        const k = c.reduce((best, x, j) => (Math.abs(x) > Math.abs(c[best]) ? j : best), 0);
        const forwardKey = [['KeyD', 'KeyA'], ['KeyE', 'KeyQ'], ['KeyW', 'KeyS']][k][c[k] > 0 ? 0 : 1];
        expect(prev.codes, `${frame}: ${prev.step} ${prev.press} at ${(a.along * 100).toFixed(0)} cm`).not.toContain(forwardKey);
        expect(['close', 'frame', 'grab']).not.toContain(prev.step);
      }
      expect(seen.has('center')).toBe(true);
    }
  }, 120_000);

  it('a missed grab changes nothing, and the next try works', () => {
    s.reset(QUICK_CAPTURE_START);
    const before = Array.from(data.qpos as Float64Array);
    expect(s.grab()).toBe('not-ready');
    expect(s.grapple.state).toBe('open');
    expect(Array.from(data.qpos as Float64Array)).toEqual(before);
    const { latchedAt } = followCoach(new Player());
    expect(latchedAt).toBeGreaterThan(0);
  }, 120_000);
});
