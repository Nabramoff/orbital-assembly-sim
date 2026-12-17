import { beforeAll, describe, expect, it } from 'vitest';
import { loadModel, loadMujoco, refreshKinematics, type MjData, type MjModel, type Mujoco } from '../src/sim/mujoco';
import { modelFiles } from '../src/sim/models';
import { Session } from '../src/sim/session';
import { Tumbler } from '../src/sim/tumbler';
import { DEFAULT_GRAPPLE, GRIPS } from '../src/sim/grapple';
import { compose, invert, type Pose } from '../src/sim/assembly';
import { measureLineUp, type LineUp } from '../src/sim/lineUp';
import { measureMomentum, norm, sub } from '../src/sim/momentum';
import { MATCH } from '../src/control/matchRotation';
import { jogFor, steerBasis, type SteerBasis, type SteerFrame } from '../src/control/steering';
import { axesFor } from '../src/ui/teleop';
import type { Coach } from '../src/ui/coach';
import { matchCue, TumblerGuide, type TumblerApp } from '../src/tutor/tumbler';
import { grabCue, type Cue } from '../src/tutor/guidance';
import { qangle, qconj, qmul, qnormalize, qrotate, readQuat, readV3, vadd, vcross, vnorm, vsub, type Quat, type V3 } from '../src/math';

let mj: Mujoco;
let model: MjModel;
let data: MjData;
let s: Session;
let t: Tumbler;

beforeAll(async () => {
  mj = await loadMujoco();
  model = loadModel(mj, modelFiles, 'tumbler.xml');
  data = new mj.MjData(model);
  s = new Session(mj, model, data, { objective: (x) => new Tumbler(x), matchRotation: true, holdInBusFrame: true });
  t = s.objective as Tumbler;
});

declare const process: { env: Record<string, string | undefined> };
/** TUMBLER_LOG=1 prints each run: the cues, the times, the numbers the debrief shows. */
const LOG = !!process.env.TUMBLER_LOG;
const DEG = 180 / Math.PI;

/** The main camera where the app first puts it, looking at the arm's workspace: its world matrix (column-major). */
function cameraMatrix(eye: V3 = [4.7, 1.2, 2.3], at: V3 = [0.3, 0, 0.1]): number[] {
  const back = vsub(eye, at);
  const b = back.map((x) => x / vnorm(back)) as V3;
  const r0: V3 = [-b[1], b[0], 0];
  const r = r0.map((x) => x / vnorm(r0)) as V3;
  const u: V3 = [b[1] * r[2] - b[2] * r[1], b[2] * r[0] - b[0] * r[2], b[0] * r[1] - b[1] * r[0]];
  return [...r, 0, ...u, 0, ...b, 0, ...eye, 1];
}
const CAMERA = cameraMatrix();

/** The satellite's free joint: its first velocity index (linear world velocity, then its spin in its own frame). */
const satDof = () => model.jnt_dofadr[model.body_jntadr[t.body]];

/**
 * A fresh run as the app starts one: the wheel hold on, the thrusters off, steering by the view. The
 * satellite turns `deg`°/s about its vertical axis (the mission's own start is 4).
 */
function start(deg = 4, orbit = false): void {
  s.attitude.enabled = true;
  s.rcs.enabled = false;
  s.setOrbit(orbit);
  s.mission.mode = 'mission';
  s.reset();
  if (deg !== 4) {
    data.qvel[satDof() + 5] = deg / DEG;
    mj.mj_forward(model, data);
    s.reset(s.snapshot());
  }
}

/** A player at the keys: the frame they steer by, and the keys they hold. */
class Player {
  frame: SteerFrame = 'view';
  held: string[] = [];
  basis(): SteerBasis {
    return steerBasis(this.frame, s.target.quat, CAMERA);
  }
  /** What the held keys do, exactly as main.ts turns keys into a jog. */
  apply(): void {
    const { move, turn, fine } = axesFor(this.held);
    s.jog = jogFor(this.basis(), move, turn, fine);
  }
  hold(codes: string[]): void {
    this.held = codes;
    this.apply();
  }
}

/** Fresh kinematics, then the frame's whole reading, as the app takes it for the guide and the instrument. */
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

/** Runs until `done` (checked every 20 ms) or `limit` seconds; whether it got there. */
function until(done: () => boolean, limit: number): boolean {
  for (let i = 0; i < limit * 1000; i++) {
    if (i % 20 === 0 && done()) return true;
    s.step();
  }
  return done();
}

/** The pin's pose and the tool's, measured now. */
function pinPose(): Pose {
  refreshKinematics(mj, model, data);
  const m = s.grapple.motion(data, t.target);
  return { pos: m.pos, quat: m.quat };
}
/** Where the tool is in the pin's frame, measured. */
const toolOnPin = (): Pose => compose(invert(pinPose()), s.toolPose());

/** Angular momentum now, less what the orbit and the thrusters put in since reset: constant if the physics adds up. */
function bookedMomentum(): V3 {
  const L = measureMomentum(mj, model, data).angular;
  return sub(sub(L, s.orbit.impulse().angular), s.rcs.impulse(data.time).angular) as V3;
}

/** The guide as the app wires it, minus the screen: hints and the coach card go nowhere, toasts are kept. */
function guideFor(p: Player): { guide: TumblerGuide; said: string[] } {
  const said: string[] = [];
  const app: TumblerApp = {
    session: s,
    objective: t,
    get steer() {
      return p.frame;
    },
    steerBasis: () => p.basis(),
    hint: () => {},
    say: (text) => said.push(text),
  };
  const coach = { show() {}, hide() {} } as unknown as Coach;
  return { guide: new TumblerGuide(app, coach), said };
}

interface Flight {
  /** Each new cue once, in order. */
  cues: Cue[];
  /** Mission time of the last Space that started a grab, and of the weld closing (−1 if never). */
  spaceAt: number;
  latchedAt: number;
  /** Times Y was pressed. */
  yPresses: number;
  /** What the guide toasted. */
  said: string[];
}

/** Keys pressed once, not held. */
const SWITCHES = ['KeyY', 'KeyF', 'KeyH', 'KeyR', 'Space'];

/**
 * Plays on from where the run stands doing just what the guide says, as a player at the keys would:
 * holds a cue's move and turn keys, presses Y, F, H or R once when a new cue asks for it, presses
 * Space on "grab", lets go of everything on cues with no keys. On the way it checks that Space is only
 * ever asked for inside the capture envelope, however well Match Rotation is tracking. Stops when
 * `done` says so (checked every 20 ms, like a frame) or after `limit` seconds.
 */
function followGuide(p: Player, done: () => boolean, limit = 150): Flight {
  const { guide, said } = guideFor(p);
  const f: Flight = { cues: [], spaceAt: -1, latchedAt: -1, yPresses: 0, said };
  let prev: Cue | null = null;
  let grip = s.grapple.state;
  for (let i = 0; i < limit * 1000; i++) {
    if (i % 20 === 0) {
      const lu = look();
      if (s.grapple.state !== grip) {
        if (s.grapple.state === 'latched') f.latchedAt = s.mission.stats.time;
        grip = s.grapple.state;
      }
      if (done()) break;
      guide.update(lu);
      const cue = guide.next;
      const fresh = !!cue && (!prev || cue.step !== prev.step || cue.press !== prev.press);
      if (cue && fresh) f.cues.push(cue);
      if (cue?.step === 'grab' || (s.match!.state === 'tracking' && lu.approach && !lu.approach.ready)) {
        // Tracking says nothing about a grab: only being inside the envelope does.
        expect(cue?.step === 'grab', `${cue?.step} at ${data.time.toFixed(2)} s`).toBe(!!lu.approach?.ready);
      }
      if (!cue) p.hold([]);
      else if (cue.step === 'grab') {
        p.hold([]);
        expect(s.grab()).toBe('drawing');
        f.spaceAt = s.mission.stats.time;
      } else if (cue.codes.some((c) => SWITCHES.includes(c))) {
        p.hold([]);
        if (fresh) {
          if (cue.codes.includes('KeyY')) {
            f.yPresses++;
            s.toggleMatch();
          }
          if (cue.codes.includes('KeyF')) p.frame = p.frame === 'view' ? 'tool' : 'view';
          if (cue.codes.includes('KeyH')) s.attitude.enabled = !s.attitude.enabled;
          if (cue.codes.includes('KeyR')) s.rcs.enabled = !s.rcs.enabled;
        }
      } else p.hold(cue.codes);
      prev = cue;
    }
    s.step();
  }
  p.hold([]);
  return f;
}

const seq = (f: Flight) => f.cues.map((c) => `${c.step}:${c.press}`).join(' → ');

/** Sets the whole system turning together at `w` (rad/s, world) about `about`, on top of how it moves now: nothing moves relative to anything else. */
function addRigidSpin(w: V3, about: V3): void {
  for (const [body, dof] of [
    [s.servicer.bus, s.servicer.busDof],
    [t.body, satDof()],
  ]) {
    const p = readV3(data.xpos, 3 * body);
    const q = readQuat(data.xquat, 4 * body);
    const v = vcross(w, vsub(p, about));
    const local = qrotate(qconj(q), w);
    for (let k = 0; k < 3; k++) {
      data.qvel[dof + k] += v[k];
      data.qvel[dof + 3 + k] += local[k];
    }
  }
  mj.mj_forward(model, data);
}

describe('Mission 2: the satellite', () => {
  it('turns 4°/s about its vertical principal axis, its pin 20 cm off the axis at about 1.4 cm/s, nothing touching', () => {
    start();
    refreshKinematics(mj, model, data);
    expect(t.satelliteRate() * DEG).toBeCloseTo(4, 4);
    // A principal axis: the inertia is diagonal in the body's frame, and it spins about its z.
    const inertia = Array.from(model.body_inertia.slice(3 * t.body, 3 * t.body + 3) as Float64Array);
    expect(inertia[2]).not.toBeCloseTo(inertia[0], 1);
    const iquat = readQuat(model.body_iquat, 4 * t.body);
    expect(qangle(iquat, [1, 0, 0, 0])).toBeLessThan(1e-9);
    const pin = s.grapple.motion(data, t.target);
    const axis = readV3(data.xipos, 3 * t.body);
    const off = Math.hypot(pin.pos[0] - axis[0], pin.pos[1] - axis[1]);
    expect(off).toBeGreaterThan(0.19);
    expect(off).toBeLessThan(0.21);
    expect(vnorm(pin.velocity)).toBeGreaterThan(0.013);
    expect(vnorm(pin.velocity)).toBeLessThan(0.015);
    // The pin points up, out of the satellite's top deck; the tool starts pointing down at its height plus 25 cm.
    expect(qrotate(pin.quat, [0, 0, 1])[2]).toBeCloseTo(1, 6);
    expect(s.toolPose().pos[2] - pin.pos[2]).toBeCloseTo(0.25, 2);
    expect(data.ncon).toBe(0);
    expect(t.phase).toBe('free');
    expect(t.complete).toBe(false);
  });

  it('turns undisturbed past the arm at home: a whole turn without a touch', () => {
    start();
    let contacts = 0;
    steps(91, () => (contacts = Math.max(contacts, data.ncon)));
    expect(contacts).toBe(0);
    expect(t.satelliteRate() * DEG).toBeCloseTo(4, 4);
    expect(s.mission.state).toBe('running');
  }, 120_000);

  it('can be reached all the way round: lined up 25 cm out and holding the bar, nothing touching', () => {
    // The pin held still at six points of its turn, the arm sent to the line-up and then to the
    // grab point on the bar, square on the handle with the bar across the fingers, as a grab holds it.
    for (const deg of [0, 60, 120, 180, 240, 300]) {
      start();
      const th = deg / DEG;
      const turn: Quat = [Math.cos(th / 2), 0, 0, Math.sin(th / 2)];
      const qa = model.jnt_qposadr[model.body_jntadr[t.body]];
      data.qpos.set(turn, qa + 3);
      for (let k = 0; k < 6; k++) data.qvel[satDof() + k] = 0;
      mj.mj_forward(model, data);
      s.reset(s.snapshot());
      const pin = pinPose();
      const held = qnormalize(qmul(pin.quat, GRIPS[0]));
      let contacts = 0;
      for (const goal of [vadd(pin.pos, [0, 0, 0.25]), pin.pos]) {
        s.target = { pos: goal, quat: held };
        steps(25, () => (contacts = Math.max(contacts, data.ncon)));
        const tool = s.toolPose();
        expect(vnorm(vsub(tool.pos, goal)), `${deg}°`).toBeLessThan(0.002);
        expect(qangle(tool.quat, s.target.quat) * DEG).toBeLessThan(0.5);
      }
      expect(contacts, `${deg}°`).toBe(0);
    }
  }, 300_000);
});

describe('Mission 2: caught by following the guide', () => {
  for (const deg of [4, -4, 0]) {
    it(`${deg}°/s: Y if it’s turning, line up, close in, grab; then both brought to rest, momentum conserved`, () => {
      start(deg);
      const L0 = measureMomentum(mj, model, data).angular;
      const p = new Player();
      // Where the worst of the attitude disturbance came, for the log.
      const worst = { deg: 0, at: 0, phase: '' };
      const watch = () => {
        const e = vnorm(s.attitude.error(data)) * DEG;
        if (e > worst.deg) Object.assign(worst, { deg: e, at: s.mission.stats.time, phase: t.phase });
      };
      const f = followGuide(p, () => (watch(), t.attached));
      const caught = s.mission.stats.time;
      // Held: the arm holds it still against the bus while the wheels take up its spin.
      const onBus = () => {
        const b = s.servicer.bus;
        return compose(invert({ pos: readV3(data.xpos, 3 * b), quat: readQuat(data.xquat, 4 * b) }), s.toolPose());
      };
      steps(1);
      const held = onBus();
      const rest = followGuide(p, () => (watch(), t.complete), 60);
      // One more control update, for the mission to see it done.
      steps(0.004);
      const drift = vnorm(vsub(onBus().pos, held.pos));
      const L = measureMomentum(mj, model, data).angular;
      const st = t.stats;
      const ms = s.mission.stats;
      if (LOG) {
        console.log(
          `${deg}°/s: Space at ${f.spaceAt.toFixed(1)} s, latched at ${f.latchedAt.toFixed(1)} s, secured at ${ms.time.toFixed(1)} s; ` +
            `capture ${(st.captureSpeed! * 100).toFixed(2)} cm/s ${st.captureSpinDeg!.toFixed(2)}°/s; stabilized in ${st.stabilizeTime!.toFixed(1)} s; ` +
            `peak attitude ${ms.peakAttitudeDeg.toFixed(2)}° (${worst.phase} at ${worst.at.toFixed(1)} s), wheels ${(ms.peakWheel * 100).toFixed(0)}%; tool on the bus moved ${(drift * 1000).toFixed(1)} mm; ` +
            `momentum drift ${norm(sub(L, L0)).toExponential(1)} N·m·s; ${t.distinctions().join(', ')}\n  ${seq(f)}\n  then ${seq(rest)}`,
        );
      }
      expect(f.latchedAt, seq(f)).toBeGreaterThan(0);
      expect(caught).toBeLessThan(90);
      // Space to latched: the draw-in kept up with the moving pin.
      expect(f.latchedAt - f.spaceAt).toBeLessThan(6);
      expect(f.yPresses).toBe(deg === 0 ? 0 : 1);
      expect(s.match!.used).toBe(deg !== 0);
      expect(f.cues.some((c) => c.codes.includes('KeyF'))).toBe(false);
      expect(t.complete).toBe(true);
      expect(s.mission.state).toBe('complete');
      expect(s.mission.failure).toBe(null);
      expect(ms.hardestContact).toBe(0);
      expect(st.captureSpeed!).toBeLessThan(DEFAULT_GRAPPLE.seatTolerance + 0.03);
      expect(st.stabilizeTime!).toBeGreaterThanOrEqual(0);
      if (deg !== 0) {
        // Heavy, so its spin is real work: the wheels take up half their capacity, and the pair takes seconds to come to rest.
        expect(ms.peakWheel).toBeGreaterThan(0.4);
        expect(st.stabilizeTime!).toBeGreaterThan(3);
      }
      expect(t.satelliteRate() * DEG).toBeLessThan(0.5);
      expect(t.servicerRate() * DEG).toBeLessThan(0.5);
      expect(drift).toBeLessThan(0.01);
      // Zero-g, no thrusters: the wheels, the arm and the satellite only trade momentum among themselves.
      expect(norm(sub(L, L0))).toBeLessThan(1e-5);
      const earned = t.distinctions();
      expect(earned).toContain('No thrusters');
      expect(earned.includes('Manual match')).toBe(deg === 0);
    }, 300_000);
  }
});

describe('Mission 2: Match Rotation', () => {
  it('engaged off the pin’s line, it keeps that offset until the player moves it, and the move stays', () => {
    start();
    const p = new Player();
    // From the start: 25 cm up and some 27 cm to the side of the pin.
    expect(s.toggleMatch()).toBe('on');
    const engaged = s.toolPose();
    const at = compose(invert(pinPose()), s.target);
    steps(3);
    expect(s.match!.state).toBe('tracking');
    const a = toolOnPin();
    expect(vnorm(vsub(a.pos, at.pos))).toBeLessThan(0.005);
    expect(qangle(a.quat, at.quat) * DEG).toBeLessThan(1);
    steps(10);
    const b = toolOnPin();
    expect(vnorm(vsub(b.pos, at.pos))).toBeLessThan(0.005);
    expect(qangle(b.quat, at.quat) * DEG).toBeLessThan(1);
    // The pin turned 52° in that time, and the tool went round with it: it really moved.
    expect(vnorm(vsub(s.toolPose().pos, engaged.pos))).toBeGreaterThan(0.05);
    expect(look().approach!.lateralMiss).toBeGreaterThan(0.2);

    // Half a second of D: about 4 cm to the right, and it stays there.
    p.hold(['KeyD']);
    steps(0.5);
    p.hold([]);
    steps(3);
    const c = toolOnPin();
    const moved = vnorm(vsub(c.pos, b.pos));
    expect(moved).toBeGreaterThan(0.03);
    expect(moved).toBeLessThan(0.05);
    steps(5);
    expect(vnorm(vsub(toolOnPin().pos, c.pos))).toBeLessThan(0.005);
    expect(s.match!.state).toBe('tracking');
  }, 120_000);

  it('tracking is not a go-ahead: Space does nothing until the tool is inside the capture envelope', () => {
    start();
    s.toggleMatch();
    until(() => s.match!.state === 'tracking', 5);
    expect(s.match!.state).toBe('tracking');
    const a = look().approach!;
    expect(a.ready).toBe(false);
    const before = Array.from(data.qpos as Float64Array);
    expect(s.grab()).toBe('not-ready');
    expect(s.grapple.state).toBe('open');
    expect(Array.from(data.qpos as Float64Array)).toEqual(before);
    expect(grabCue(a, new Player().basis(), null, s.grapple.limits).step).not.toBe('grab');
  });

  it('out of range, or with nothing to follow, it doesn’t start', () => {
    start();
    const p = new Player();
    p.hold(['KeyE']);
    until(() => look().approach!.distance > MATCH.range + 0.02, 10);
    p.hold([]);
    expect(s.toggleMatch()).toBe('far');
    expect(s.match!.engaged).toBe(false);
  }, 60_000);

  it('a pin faster than the arm may follow: At limit, the command kept by the arm, the satellite untouched', () => {
    start(30);
    const sat = () => Array.from(data.qvel.slice(satDof(), satDof() + 6) as Float64Array);
    const before = sat();
    expect(s.toggleMatch()).toBe('on');
    let worst = 0;
    steps(4, () => {
      worst = Math.max(worst, vnorm(vsub(s.target.pos, s.profile.pos)));
    });
    expect(s.match!.state).toBe('limit');
    expect(s.match!.limit).toBe('speed');
    expect(worst).toBeLessThan(MATCH.bound.pos + 0.002);
    const a = look().approach!;
    const cue = matchCue(a, s.match!, s.grapple.limits.rateDeg, grabCue(a, new Player().basis(), null, s.grapple.limits));
    expect(cue?.press).toBe('Y');
    expect(cue?.text).toMatch(/limit/);
    // Nothing touched it, so nothing pulled it: its motion is exactly what it was.
    const after = sat();
    for (let k = 0; k < 6; k++) expect(after[k]).toBeCloseTo(before[k], 9);
    // And Y lets go at once.
    expect(s.toggleMatch()).toBe('off');
    expect(s.match!.state).toBe('off');
  }, 60_000);

  it('steered past the arm’s reach: At limit, and the command stays within reach', () => {
    start();
    const p = new Player();
    s.toggleMatch();
    until(() => s.match!.state === 'tracking', 5);
    p.hold(['KeyE']);
    const hit = until(() => s.match!.state === 'limit', 30);
    p.hold([]);
    expect(hit).toBe(true);
    expect(['reach', 'arm']).toContain(s.match!.limit);
    refreshKinematics(mj, model, data);
    const shoulder = readV3(data.xpos, 3 * s.servicer.shoulder);
    expect(vnorm(vsub(s.target.pos, shoulder))).toBeLessThan(1.5 + 1e-6);
  }, 60_000);

  it('switched off, it eases to a stop: no jump in the command', () => {
    start();
    s.toggleMatch();
    until(() => s.match!.state === 'tracking', 5);
    steps(2);
    expect(s.toggleMatch()).toBe('off');
    expect(s.match!.state).toBe('off');
    let last = s.target.pos;
    let biggest = 0;
    for (let i = 0; i < 2000; i++) {
      s.step();
      if (i % 4 === 3) {
        biggest = Math.max(biggest, vnorm(vsub(s.target.pos, last)));
        last = s.target.pos;
      }
    }
    // A control update moves the command by at most the pin's own motion (1.4 cm/s × 4 ms, less with the tool nearer its axis).
    expect(biggest).toBeLessThan(0.0001);
    // And then it's still.
    const settled = s.target.pos;
    steps(1);
    expect(vnorm(vsub(s.target.pos, settled))).toBe(0);
  }, 60_000);
});

describe('Mission 2: slip, release, retry, rest', () => {
  it('a grab that slips hands the arm back to Match Rotation, and the next try holds', () => {
    start();
    const p = new Player();
    followGuide(p, () => s.grapple.state === 'open' && !!look().approach?.ready, 90);
    expect(look().approach!.ready).toBe(true);
    // The draw-in gives up at once (a timeout of 50 ms): the same path as a pin that gets away.
    const timeout = DEFAULT_GRAPPLE.drawTimeout;
    DEFAULT_GRAPPLE.drawTimeout = 0.05;
    try {
      expect(s.grab()).toBe('drawing');
      // From the next control update the grapple has the arm; the match waits.
      steps(0.004);
      expect(s.grapple.state).toBe('drawing');
      expect(s.match!.suspended).toBe(true);
      until(() => s.grapple.state !== 'drawing', 1);
    } finally {
      DEFAULT_GRAPPLE.drawTimeout = timeout;
    }
    expect(s.grapple.state).toBe('open');
    expect(s.match!.engaged).toBe(true);
    expect(s.match!.suspended).toBe(false);
    const f = followGuide(p, () => t.attached, 60);
    expect(f.latchedAt).toBeGreaterThan(0);
    // The guide said what happened.
    expect(t.attached).toBe(true);
  }, 300_000);

  it('letting go stops the clock; catching it again and holding still finishes the job', () => {
    start();
    const p = new Player();
    followGuide(p, () => t.attached);
    until(() => t.steady > 2, 30);
    expect(t.steady).toBeGreaterThan(2);
    expect(s.grab()).toBe('released');
    s.step();
    s.step();
    s.step();
    s.step();
    expect(t.attached).toBe(false);
    expect(t.steady).toBe(0);
    expect(t.phase).toBe('free');
    // Back off along the tool (up, by the view), then the guide again.
    p.hold(['KeyE']);
    steps(1.5);
    p.hold([]);
    steps(1);
    const f = followGuide(p, () => t.complete, 120);
    steps(0.004);
    if (LOG) console.log(`again: ${seq(f)}`);
    expect(f.latchedAt).toBeGreaterThan(0);
    expect(t.complete).toBe(true);
    expect(s.mission.state).toBe('complete');
  }, 300_000);

  it('held with the wheels idle, the pair just turns together: the clock never starts until the wheel hold is on', () => {
    start();
    const p = new Player();
    followGuide(p, () => t.attached);
    // The hold switched off as it's caught: nothing takes up the satellite's spin, so the arm shares it with the bus.
    s.attitude.enabled = false;
    let clock = 0;
    steps(20, () => (clock = Math.max(clock, t.steady)));
    refreshKinematics(mj, model, data);
    // Each spacecraft's spin, world frame (a free joint's is in its own frame).
    const spin = (body: number, dof: number): V3 => qrotate(readQuat(data.xquat, 4 * body), Array.from(data.qvel.slice(dof + 3, dof + 6)) as V3);
    const relative = vnorm(vsub(spin(t.body, satDof()), spin(s.servicer.bus, s.servicer.busDof))) * DEG;
    if (LOG) console.log(`hold off: satellite ${(t.satelliteRate() * DEG).toFixed(2)}°/s, bus ${(t.servicerRate() * DEG).toFixed(2)}°/s, against each other ${relative.toFixed(3)}°/s`);
    expect(t.satelliteRate() * DEG).toBeGreaterThan(0.5);
    expect(t.servicerRate() * DEG).toBeGreaterThan(0.5);
    expect(relative).toBeLessThan(0.1);
    expect(clock).toBe(0);
    expect(t.complete).toBe(false);
    // The guide asks for the wheel hold first. By now the bus has turned past 10°, which counts as tumbling, so
    // it offers the thrusters next; with both on, the pair comes to rest and the clock runs.
    const f = followGuide(p, () => t.complete, 120);
    steps(0.004);
    if (LOG) console.log(`then: ${seq(f)}`);
    expect(f.cues[0]?.press).toBe('H');
    expect(f.cues[1]?.press).toBe('R');
    expect(s.attitude.enabled).toBe(true);
    expect(t.complete).toBe(true);
    expect(s.mission.state).toBe('complete');
  }, 300_000);

  it('spinning together isn’t at rest: the clock waits for both to stop turning, inertially', () => {
    start();
    const p = new Player();
    followGuide(p, () => t.attached);
    until(() => t.steady > 1, 30);
    expect(t.steady).toBeGreaterThan(1);
    // Everything set turning 1°/s together, the wheels left alone and not holding: no relative spin at all.
    s.attitude.enabled = false;
    addRigidSpin([0, 0, 1 / DEG], readV3(data.subtree_com, 0));
    steps(0.1);
    expect(t.steady).toBe(0);
    steps(8);
    refreshKinematics(mj, model, data);
    expect(t.satelliteRate() * DEG).toBeGreaterThan(0.5);
    expect(t.servicerRate() * DEG).toBeGreaterThan(0.5);
    expect(t.steady).toBe(0);
    expect(t.complete).toBe(false);
    // The guide asks for the wheel hold; with it on, the wheels take the spin out and the clock runs.
    const f = followGuide(p, () => t.complete, 90);
    expect(f.cues[0]?.press).toBe('H');
    expect(s.attitude.enabled).toBe(true);
    expect(t.complete).toBe(true);
  }, 300_000);

  it('in orbit, with the thrusters unloading full wheels as it goes, every change in momentum is booked', () => {
    start(4, true);
    // Wheels loaded as a long job would leave them (70% of their limit), and the thrusters on.
    for (const b of s.servicer.wheelBodies) data.qvel[model.jnt_dofadr[model.body_jntadr[b]]] = 420;
    mj.mj_forward(model, data);
    s.rcs.enabled = true;
    const L0 = bookedMomentum();
    const f = followGuide(new Player(), () => t.complete, 200);
    const drift = norm(sub(bookedMomentum(), L0));
    if (LOG) console.log(`orbit: latched ${f.latchedAt.toFixed(1)} s, secured ${s.mission.stats.time.toFixed(1)} s, ${s.rcs.totalImpulse.toFixed(1)} N·s; unaccounted ${drift.toExponential(1)} N·m·s; ${seq(f)}`);
    expect(f.latchedAt).toBeGreaterThan(0);
    expect(t.complete).toBe(true);
    expect(s.rcs.totalImpulse).toBeGreaterThan(0);
    expect(norm(s.orbit.impulse().angular)).toBeGreaterThan(0);
    expect(drift).toBeLessThan(1e-5);
    expect(t.distinctions()).not.toContain('No thrusters');
    s.setOrbit(false);
  }, 300_000);

  it('a restart puts the satellite back and forgets the last run', () => {
    start();
    followGuide(new Player(), () => t.attached);
    expect(s.match!.used).toBe(true);
    s.reset();
    expect(t.complete).toBe(false);
    expect(t.steady).toBe(0);
    expect(t.stats).toEqual({ captureSpeed: null, captureSpinDeg: null, latchedAt: null, stabilizeTime: null });
    expect(t.phase).toBe('free');
    expect(s.match!.used).toBe(false);
    expect(s.match!.engaged).toBe(false);
    expect(s.grapple.state).toBe('open');
    expect(data.eq_active[s.grapple.targets[t.target].weld]).toBe(0);
    expect(t.satelliteRate() * DEG).toBeCloseTo(4, 4);
  }, 300_000);
});
