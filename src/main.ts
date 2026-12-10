import './style.css';
import * as THREE from 'three';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import { loadModel, loadMujoco } from './sim/mujoco';
import { modelFiles } from './sim/models';
import { add, measureMomentum, norm, sub, subtreeAngularMomentum, type Momentum, type Vec3 } from './sim/momentum';
import { planSteps } from './sim/loop';
import { Session } from './sim/session';
import { CAPTURE_ENVELOPE, type Approach } from './sim/grapple';
import type { AssemblyPhase, BayAlignment } from './sim/assembly';
import { LEVEL1 } from './sim/level';
import { LEO_400 } from './sim/orbit';
import type { MissionState } from './sim/mission';
import { Autopilot, panelLegs, type Motion } from './sim/autopilot';
import { DEMOS } from './sim/demos';
import { mat3ToQuat, qrotate, readV3, vadd, vcross, vdot, vlerp, vnorm, vscale, vsub, type V3 } from './math';
import { DEFAULT_PROFILE } from './control/profile';
import { DEFAULT_ATTITUDE } from './control/attitude';
import { createView, mainCameraOnly } from './render/view';
import { hardwareMaterials } from './render/materials';
import { BodyMirror } from './render/bodies';
import { Clamshell, jawTarget } from './render/clamshell';
import { AmbientMusic, musicPreference, saveMusicPreference } from './audio/music';
import { boxGhost } from './render/ghost';
import { SlotGhost, type SlotLevel } from './render/slotGhost';
import { TargetGhost } from './render/target';
import { Boresight, SideCam } from './render/toolCam';
import { ApproachLine, type ApproachLevel } from './render/approachLine';
import { Plumes } from './render/plumes';
import { lastMission, missionById, missionFromUrl, missionUrl, playable, setLastMission, type MissionSpec } from './missions';
import { KeyboardJog, keysFor } from './ui/teleop';
import { KeycapBar, MOVE_CLUSTER, TURN_CLUSTER, type Action } from './ui/keycaps';
import { Coach } from './ui/coach';
import { Landing } from './ui/landing';
import { EndCard, type EndCardContent } from './ui/endCard';
import { ScreenLabels } from './ui/labels';
import { Callout, Help, Panel, Toast, fixed, sci, type Tone } from './ui/panels';
import { Training } from './tutor/training';
import { Level1Tutor, type Level1App } from './tutor/level1';

/** What the URL asks for: `?mission=training`, `demo` or `solar`. With nothing, the landing page opens over Mission 1. */
const PICKED = missionFromUrl();
const MISSION: MissionSpec = PICKED ?? missionById('solar')!;
const TRAINING = MISSION.id === 'training';
/** `?debug` shows the physics timing. */
const DEBUG = new URLSearchParams(window.location.search).has('debug');

const SCENE = TRAINING
  ? {
      camera: [3.6, -3.9, 2.4] as const,
      /** Offset from the system's centre of mass to the point the camera orbits: the arm's workspace. */
      viewOffset: [0.45, 0.1, 0.1] as V3,
      // The sun sits 18° above the local horizon, off to the camera's left, so the hardware is
      // side-lit with long shadows and the day/night line shows near the far horizon.
      sun: new THREE.Vector3(-0.36, -0.88, 0.31),
    }
  : {
      // From in front and a little to the right, so both bays and both panels are in view: bay 1
      // (+y) on the right, bay 2 on the left.
      camera: [4.4, 1.2, 2.2] as const,
      viewOffset: [0.3, 0, 0.1] as V3,
      // Sun from the front, the right and above: the arm's workspace and bay 1 in sunlight.
      sun: new THREE.Vector3(0.62, 0.55, 0.56).normalize(),
    };

/** At 1 kHz this is 50 ms of simulated time per frame; below ~20 fps the sim runs in slow motion. */
const MAX_STEPS_PER_FRAME = 50;
/** Jog speeds: normal and with Shift held (the motion profile caps the arm at the same speed). */
const MOVE_SPEED = { normal: DEFAULT_PROFILE.speed, fine: DEFAULT_PROFILE.speed / 4 }; // m/s
const TURN_SPEED = { normal: (20 * Math.PI) / 180, fine: (5 * Math.PI) / 180 }; // rad/s
const DEG = 180 / Math.PI;
const ZERO: V3 = [0, 0, 0];
/** How fast the camera circles the spacecraft behind the landing page (OrbitControls units: 2 is a turn in 30 s). */
const LANDING_SPIN = 0.3;

type Section = { title: string; keys: [string, string][] };
const HELP: Section[] = [
  {
    title: 'Arm',
    keys: [
      ['W A S D', 'move the target ahead, left, back, right'],
      ['Q E', 'move it down, up'],
      ['I K', 'tip the tool up, down'],
      ['J L', 'swing it left, right'],
      ['U O', 'roll it'],
      ['Shift', 'hold to go slow'],
      ['F', 'steer along the tool, not by your view'],
      ['Space', 'grab, or let go'],
      ['Mouse', 'drag the target’s arrows and rings (T hides them)'],
    ],
  },
  {
    title: 'Spacecraft',
    keys: [
      ['H', 'wheel hold on or off'],
      ['R', 'thrusters on or off'],
      ['Z', 'zero-g or orbit (restarts)'],
      ['X', 'x-ray: see the wheels'],
      ['B', 'outline of where it started'],
    ],
  },
  {
    title: 'View and game',
    keys: [
      ['C', 'camera insets'],
      ...(TRAINING
        ? ([['1 2', 'demo moves: sweep, loop']] as [string, string][])
        : ([
            ['G', 'tips on or off'],
            ['N', 'sandbox: nothing fails or scores'],
          ] as [string, string][])),
      ['P', 'pause'],
      ['V', 'music on or off'],
      ['⌫', 'restart'],
      ['M', 'menu'],
      ['Drag, scroll', 'orbit the camera, zoom'],
    ],
  },
  ...(TRAINING
    ? []
    : [
        {
          title: 'Mission 1',
          keys: [
            ['Grab', `within ${CAPTURE_ENVELOPE.distance * 100} cm and ${CAPTURE_ENVELOPE.angleDeg}° of the pin, under ${CAPTURE_ENVELOPE.speed * 100} cm/s`],
            ['Latch', `within ${LEVEL1.latch.distance * 100} cm and ${LEVEL1.latch.angleDeg}° of the bay, under ${LEVEL1.latch.speed * 100} cm/s`],
            ['Fail', 'hit anything faster than 5 cm/s'],
            ['Score', 'quicker, steadier, less energy and fuel'],
          ] as [string, string][],
        },
      ]),
];

/** Minutes and seconds, e.g. 4:07. */
const clock = (seconds: number) => `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`;
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);

async function main(): Promise<void> {
  const status = document.getElementById('status')!;

  // ---- Music: on, unless it was turned off last time. Browsers only let a page make sound after a
  // click or key press, so the first one starts it.
  const music = new AmbientMusic();
  let musicOn = musicPreference();
  const showMusic: ((on: boolean) => void)[] = [];
  const unlockEvents = ['pointerdown', 'pointerup', 'keydown'] as const;
  const unlock = (event: Event) => {
    // The music switches decide for themselves.
    if (event.target instanceof Element && event.target.closest('[data-music]')) return;
    if (event instanceof KeyboardEvent && event.code === 'KeyV') return;
    if (musicOn && !music.audible) music.start();
    if (!musicOn || music.audible) stopUnlocking();
  };
  const stopUnlocking = () => unlockEvents.forEach((type) => window.removeEventListener(type, unlock, true));
  unlockEvents.forEach((type) => window.addEventListener(type, unlock, true));
  const setMusic = (on: boolean) => {
    musicOn = on;
    saveMusicPreference(on);
    stopUnlocking();
    if (on) music.start();
    else music.stop();
    for (const show of showMusic) show(on);
  };
  // The switches. Until something has started it, "on" is only a wish, so a press then starts it
  // rather than turning it off.
  const flipMusic = () => setMusic(!music.playing);
  // Out of sight, the sim stops; so does the music, until the page is back.
  document.addEventListener('visibilitychange', () => music.hold(document.hidden));

  // The landing page goes up first, so there's something to look at while the physics loads. A
  // choice made before it has loaded waits for it.
  let startLevel: ((mission: MissionSpec) => void) | null = null;
  let pending: MissionSpec | null = null;
  let current: MissionSpec | null = null;
  const remembered = lastMission();
  const landing = new Landing(document.getElementById('landing')!, {
    selected: PICKED?.id ?? (remembered && playable(remembered) ? remembered.id : 'training'),
    onPlay: (m) => {
      if (m.file !== MISSION.file) {
        setLastMission(m.id);
        window.location.assign(missionUrl(m.id));
        return;
      }
      if (startLevel) startLevel(m);
      else {
        pending = m;
        landing.hide();
      }
    },
    onResume: () => landing.hide(),
    onMusic: flipMusic,
  });
  landing.setMusic(musicOn);
  showMusic.push((on) => landing.setMusic(on));
  if (!PICKED) landing.show(false);

  const mj = await loadMujoco(wasmUrl);
  const model = loadModel(mj, modelFiles, MISSION.file!);
  const data = new mj.MjData(model);
  const dt: number = model.opt.timestep;
  const session = new Session(mj, model, data, TRAINING ? {} : { assembly: LEVEL1 });
  const { servicer, grapple, assembly, mission, rcs, attitude } = session;
  if (!assembly) mission.mode = 'sandbox'; // the training has no mission to fail
  /** What to call a grapple target: "panel 1", or "box". */
  const targetName = (t: number) => assembly?.order.find((o) => o.target === t)?.label ?? 'box';
  const theTarget = (t: number) => (assembly ? targetName(t) : 'the box');

  // ---- Scene
  const view = createView(document.getElementById('app')!, {
    cameraPosition: [...SCENE.camera],
    sky: {
      // A 400 km, ISS-like orbit, starting over the Gulf of Mexico: the same orbit the physics uses.
      orbit: LEO_400,
      sunDirection: SCENE.sun,
      earthTexture: ['textures/earth_8k.avif', 'textures/earth_8k.jpg'],
      // 500 m detail for the first ten minutes or so of ground track; scripts/earthtool.swift prints
      // these numbers with the image.
      earthDetail: {
        image: 'textures/earth_track.jpg',
        inclinationDeg: 51.6,
        nodeDeg: -106.69039,
        uStartDeg: 26.633606,
        uEndDeg: 74.633606,
        cStartDeg: -8,
        cEndDeg: 8,
        range: 1.5,
      },
      starCatalog: 'stars.json',
    },
  });
  const materials = hardwareMaterials();
  const bodies = new BodyMirror(mj, model, { frames: { bus: 0.9, link7: 0.22 }, materials });
  view.scene.add(bodies.root);
  for (const name of ['bus', 'link7']) bodies.group(name).children.filter((c) => c.type === 'LineSegments').forEach(mainCameraOnly);
  // The end effector's jaws, on the last link: drawn here, held shut or open by the grapple's state.
  const jaws = new Clamshell({ shell: materials.gold_anodized, lining: materials.red_paint, frame: materials.anodized_dark });
  bodies.group('link7').add(jaws.object);
  bodies.showFrames = false;
  const busGhost = boxGhost(servicer.busHalfSize);
  view.scene.add(busGhost);
  mainCameraOnly(busGhost);
  let outline = true;
  const target = new TargetGhost(view.camera, view.renderer.domElement, view.scene, view.controls);
  const boresight = new Boresight(bodies.group('link7'), readV3(model.site_pos, 3 * servicer.toolSite));
  const sideCam = new SideCam();
  const insets = {
    views: document.getElementById('views')!,
    boresight: document.getElementById('boresight')!,
    side: document.getElementById('sidecam')!,
  };
  const approachLine = new ApproachLine();
  view.scene.add(approachLine.line);
  mainCameraOnly(approachLine.line);
  const plumes = new Plumes(rcs.nozzles, bodies.group('bus'));
  const keys = new KeyboardJog(window);
  const busMeshes = bodies.meshes('bus');
  const wheelMeshes = ['rw_x', 'rw_y', 'rw_z'].map((name) => bodies.meshes(name));
  const wheelBusy = new THREE.Color(0xe8c27a).multiplyScalar(0.8);
  const wheelFull = new THREE.Color(0xff6a4d);

  // Mission 1's guides: a ghost of the next panel in its bay, a line from the held panel to it, tags.
  let slotGhost: SlotGhost | null = null;
  const slotLine = new ApproachLine();
  if (assembly) {
    const g = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM.value, LEVEL1.bays[0].panel);
    const size = model.geom_size;
    slotGhost = new SlotGhost([size[3 * g], size[3 * g + 1], size[3 * g + 2]]);
    view.scene.add(slotGhost.group, slotLine.line);
  }
  const labels = new ScreenLabels(document.getElementById('labels')!, view.camera);

  // ---- HUD
  const left = document.getElementById('hud-left')!;
  const right = document.getElementById('hud-right')!;
  const modes = document.getElementById('modes')!;
  const attitudePanel = new Panel(left, 'Attitude', [
    { key: 'error', label: 'Error', big: true },
    { key: 'rate', label: 'Rate' },
    { key: 'wheels', label: 'Wheels', bars: ['x', 'y', 'z'] },
    { key: 'rcs', label: 'Thrusters' },
  ]);
  // The momentum bookkeeping is what the lessons are about; in a mission it's one panel too many.
  const momentumPanel = TRAINING
    ? new Panel(
        left,
        'Momentum',
        [
          { key: 'arm', label: 'Arm' },
          { key: 'bus', label: 'Bus' },
          { key: 'wheels', label: 'Wheels' },
          { key: 'outside', label: 'From outside' },
          { key: 'drift', label: 'Drift' },
        ],
        'N·m·s',
      )
    : null;
  const missionPanel = assembly
    ? new Panel(right, 'Solar panels', [
        { key: 'panels', label: 'Installed', big: true },
        { key: 'next', label: 'Next' },
        { key: 'time', label: 'Time' },
        { key: 'score', label: 'Score' },
      ])
    : null;
  const armPanel = new Panel(right, 'Arm', [
    { key: 'grapple', label: 'Grip', big: true },
    { key: 'approach', label: 'Pin' },
  ]);
  armPanel.element.classList.add('arm-panel');
  const coach = new Coach(document.getElementById('coach')!);
  const alert = document.getElementById('alert')!;
  // On a phone the coach card spans the top of the screen: the HUD moves down under it, and makes
  // room (see the stylesheet), rather than hiding behind it.
  const top = document.getElementById('top')!;
  new ResizeObserver(() => {
    const height = top.offsetHeight;
    document.documentElement.style.setProperty('--top-h', height > 0 ? `${height + 8}px` : '0px');
    document.body.classList.toggle('coach-up', coach.visible);
  }).observe(top);
  const perf = document.getElementById('perf')!;
  perf.hidden = !DEBUG;
  const toast = new Toast(document.getElementById('toast')!);
  const callout = new Callout(document.getElementById('callout')!);
  const help = new Help(document.getElementById('help')!, HELP);
  const endCard = new EndCard(document.getElementById('endcard')!);

  // ---- State and switches
  let reference: Momentum = measureMomentum(mj, model, data);
  let userPaused = false;
  let xray = false;
  let fineLock = false;
  /** The player wants the drag handles (T); they're hidden anyway while the autopilot flies. */
  let handlesWanted = true;
  let steer: 'view' | 'tool' = 'view';
  let cams: 'both' | 'boresight' | 'off' = window.matchMedia('(max-width: 720px)').matches ? 'boresight' : 'both';
  let warp = 1;
  let lastNext = 0;
  let lastPhase: AssemblyPhase = 'assembling';
  let lastState: MissionState = 'running';
  /** When a grab last came up empty (ms): the jaws snap shut on nothing, then swing open again. */
  let missAt = -Infinity;

  /** Mission 1 is over (complete or failed): the arm no longer takes orders. */
  const runOver = () => !!assembly && mission.state !== 'running';

  const app: Level1App = {
    session,
    setFrame: (frame) => setSteer(frame),
    flash: (code) => keycaps.flash(code, 900),
    say: (text, tone, ms) => toast.say(text, tone, ms),
    get warp() {
      return warp;
    },
    set warp(x: number) {
      warp = x;
    },
  };
  const tutor = assembly ? new Level1Tutor(app, coach) : null;
  const training = TRAINING
    ? new Training(
        {
          session,
          setHold: (on) => setHold(on),
          setRcs: (on) => setRcs(on),
          attitudeDeg: () => vnorm(attitude.error(data)) * DEG,
          pinDistance: () => (grapple.state === 'open' ? (grapple.approach(data)?.distance ?? null) : null),
          startMission: () => {
            setLastMission('solar');
            window.location.assign(missionUrl('solar'));
          },
        },
        coach,
      )
    : null;

  // ---- The landing page's backdrop: until the first run starts, the autopilot fits panel 1 over
  // and over (unscored) while the camera circles. No HUD and no guides, just the spacecraft.
  let attract = false;
  let attractPilot: Autopilot | null = null;
  let attractAgain = 0;
  /** Which landing layout the camera is framed for: 'wide', 'mid', 'narrow', or '' for not yet. */
  let landingLayout = '';
  const attractRun = () => {
    session.reset();
    attractPilot = assembly ? new Autopilot(session, panelLegs(session, 0)) : null;
    session.pilot = attractPilot;
    attractAgain = 0;
  };
  const enterAttract = () => {
    attract = true;
    mission.mode = 'sandbox';
    attractRun();
    view.controls.autoRotate = true;
    view.controls.autoRotateSpeed = LANDING_SPIN;
  };
  const leaveAttract = () => {
    if (!attract) return;
    attract = false;
    attractPilot = null;
    landingLayout = '';
    mission.mode = 'mission';
    view.controls.autoRotate = false;
    view.camera.clearViewOffset();
    const t = view.controls.target;
    view.camera.position.set(t.x + SCENE.camera[0], t.y + SCENE.camera[1], t.z + SCENE.camera[2]);
  };
  /**
   * The spacecraft sits in the gap the landing page leaves for it: between the menu and the info on
   * a wide screen, above the sheet on a phone. A lens shift moves it there, so the camera still
   * circles it; the camera backs off to make it fit.
   */
  const frameForLanding = () => {
    const w = window.innerWidth;
    const h = window.innerHeight;
    const layout = w >= 1180 ? 'wide' : w >= 900 ? 'mid' : 'narrow';
    if (layout !== landingLayout) {
      landingLayout = layout;
      const back = { wide: 1.5, mid: 1.6, narrow: 1.9 }[layout];
      const t = view.controls.target;
      view.camera.position.sub(t).setLength(Math.hypot(...SCENE.camera) * back).add(t);
    }
    if (layout === 'wide') view.camera.setViewOffset(w, h, -0.045 * w, 0.02 * h, w, h);
    else if (layout === 'mid') view.camera.setViewOffset(w, h, -0.07 * w, 0.02 * h, w, h);
    else view.camera.setViewOffset(w, h, 0, 0.21 * h, w, h);
  };

  /** Physics runs unless the player paused it, or the menu is open over a run. */
  const paused = () => userPaused || (landing.open && !attract);

  /** Back to the start: the sim, the readouts, and the guide. */
  const restart = () => {
    session.reset();
    reference = measureMomentum(mj, model, data);
    const b = servicer.bus;
    busGhost.position.set(...readV3(data.xpos, 3 * b));
    busGhost.quaternion.set(data.xquat[4 * b + 1], data.xquat[4 * b + 2], data.xquat[4 * b + 3], data.xquat[4 * b]);
    endCard.hide();
    lastNext = 0;
    lastPhase = 'assembling';
    lastState = 'running';
    missAt = -Infinity;
    callout.hide();
    tutor?.reset();
    training?.restartLesson();
  };

  /** Why a grab didn't happen, and what would make it: a headline and the numbers. */
  const notReady = (a: Approach | null): [string, string] => {
    const e = CAPTURE_ENVELOPE;
    if (!a) return ['Nothing in reach', ''];
    if (a.distance > e.distance) return ['Too far to grab', `${fixed(a.distance * 100, 1)} cm from the pin. Get within ${e.distance * 100} cm.`];
    if (a.angleDeg > e.angleDeg) return ['Not lined up', `${fixed(a.angleDeg, 1)}° off the pin. Get within ${e.angleDeg}°.`];
    if (a.speed > e.speed) return ['Moving too fast', `${fixed(a.speed * 100, 1)} cm/s. Slow to under ${e.speed * 100} cm/s.`];
    return ['Turning too fast', `${fixed(a.rateDeg, 1)}°/s. Slow to under ${e.rateDeg}°/s.`];
  };

  const grab = () => {
    if (runOver()) return;
    tutor?.takeOver();
    const result = session.grab();
    if (result === 'drawing') {
      callout.hide();
      toast.say(`Got ${theTarget(grapple.active)}.`, 'good');
    } else if (result === 'released') toast.say('Released.');
    else if (result === 'busy') toast.say(assembly?.phase === 'seating' ? 'The bay latch has it.' : 'Still drawing in.');
    else {
      // The jaws snap shut anyway, on nothing, and the callout says why.
      missAt = performance.now();
      callout.show(...notReady(grapple.approach(data)));
      placeCallout();
    }
  };
  const setHold = (on: boolean) => {
    attitude.enabled = on;
    keycaps.setOn('KeyH', on);
  };
  const toggleHold = () => {
    setHold(!attitude.enabled);
    toast.say(
      attitude.enabled ? 'Wheel hold on: the wheels keep the spacecraft pointed.' : 'Wheel hold off: nothing stops the spacecraft turning.',
      attitude.enabled ? 'good' : 'warn',
    );
  };
  const setRcs = (on: boolean) => {
    rcs.enabled = on;
    keycaps.setOn('KeyR', on);
  };
  const toggleRcs = () => {
    setRcs(!rcs.enabled);
    toast.say(rcs.enabled ? 'Thrusters on: they fire only when the wheels can’t cope. Fuel costs score.' : 'Thrusters off.', rcs.enabled ? 'good' : 'normal', 5000);
  };
  const setSteer = (frame: 'view' | 'tool') => {
    steer = frame;
    keycaps.setOn('KeyF', frame === 'tool');
  };
  const toggleSteer = () => {
    setSteer(steer === 'view' ? 'tool' : 'view');
    toast.say(steer === 'tool' ? 'Steering along the tool: W moves straight down its axis.' : 'Steering by your view.');
  };
  const setCams = (mode: typeof cams) => {
    cams = mode;
    insets.views.hidden = mode === 'off';
    insets.side.hidden = mode !== 'both';
    keycaps.setOn('KeyC', mode !== 'off');
  };
  const cycleCams = () => setCams(cams === 'both' ? 'boresight' : cams === 'boresight' ? 'off' : 'both');
  const toggleFine = () => {
    fineLock = !fineLock;
    keys.press('ShiftLeft', fineLock);
    keycaps.setOn('ShiftLeft', fineLock);
  };
  const toggleXray = () => {
    xray = !xray;
    for (const mesh of busMeshes) {
      mesh.material.transparent = xray;
      mesh.material.opacity = xray ? 0.16 : 1;
      mesh.material.depthWrite = !xray;
      mesh.material.needsUpdate = true;
    }
    toast.say(xray ? 'X-ray on: the wheels glow as they spin up.' : 'X-ray off.', 'normal', 2500);
  };
  const toggleHandles = () => {
    handlesWanted = !handlesWanted;
    toast.say(handlesWanted ? 'Drag handles on.' : 'Drag handles hidden. T brings them back.', 'normal', 2500);
  };
  const toggleOrbit = () => {
    session.setOrbit(!session.orbit.enabled);
    restart();
    toast.say(
      session.orbit.enabled ? 'In orbit, 400 km up: loose parts slowly drift and twist. Z for zero-g.' : 'Zero-g: nothing moves unless it’s pushed. Z for orbit.',
      'normal',
      6000,
    );
  };
  const toggleMode = () => {
    if (!assembly) return;
    mission.mode = mission.mode === 'mission' ? 'sandbox' : 'mission';
    restart();
    toast.say(
      mission.mode === 'sandbox' ? 'Sandbox: nothing fails and nothing is scored. N to switch back.' : 'Mission: scored, and a hit over 5 cm/s ends the run.',
      'normal',
      5000,
    );
  };
  const toggleMusic = () => {
    flipMusic();
    toast.say(musicOn ? 'Music on.' : 'Music off.', 'normal', 2000);
  };
  const togglePause = () => {
    userPaused = !userPaused;
    keycaps.setOn('KeyP', userPaused);
  };
  const toggleTips = () => {
    if (!tutor) return;
    tutor.tips = !tutor.tips;
    keycaps.setOn('KeyG', tutor.tips);
  };
  const openMenu = () => {
    help.toggle(false);
    if (!landing.open) landing.show(true, current?.id);
  };

  // ---- The keys on screen
  const ACTIONS: Action[] = [
    { code: 'Space', label: 'Space', text: 'grab', title: 'Grab, or let go (Space)', onPress: grab },
    { code: 'ShiftLeft', label: 'Shift', text: 'slow', title: 'Hold Shift to go slow (tap here to lock it on)', onPress: toggleFine },
    { code: 'KeyF', label: 'F', text: 'tool steering', title: 'Steer along the tool instead of by your view (F)', onPress: toggleSteer },
    { code: 'KeyH', label: 'H', text: 'wheels', title: 'Wheel hold on or off (H)', onPress: toggleHold },
    { code: 'KeyR', label: 'R', text: 'thrusters', title: 'Thrusters on or off (R)', onPress: toggleRcs },
    { code: 'KeyC', label: 'C', text: 'cameras', title: 'Camera insets: both, tool camera only, none (C)', onPress: cycleCams },
    ...(TRAINING
      ? DEMOS.map((d, i): Action => ({ code: `Digit${i + 1}`, label: String(i + 1), text: d.label.toLowerCase(), title: d.summary, onPress: () => session.play(d.id) }))
      : [{ code: 'KeyG', label: 'G', text: 'tips', title: 'Tips on or off (G)', onPress: toggleTips } as Action]),
    { code: 'KeyV', label: 'V', text: 'music', title: 'Ambient music on or off (V)', onPress: toggleMusic },
    { code: 'KeyP', label: 'P', text: 'pause', title: 'Pause or resume (P)', onPress: togglePause },
    { code: 'Backspace', label: '⌫', text: 'restart', title: 'Back to the start (Backspace)', onPress: restart },
    { code: 'KeyM', label: 'M', text: 'menu', title: 'Menu (M)', onPress: openMenu },
    { code: 'Slash', label: '?', text: 'help', title: 'Every control (?)', onPress: () => help.toggle() },
  ];
  const keycaps = new KeycapBar(document.getElementById('keycaps')!, {
    clusters: [MOVE_CLUSTER, TURN_CLUSTER],
    actions: ACTIONS,
    onHold: (code, down) => keys.press(code, down),
  });
  setHold(attitude.enabled);
  setRcs(rcs.enabled);
  setSteer('view');
  setCams(cams);
  keycaps.setOn('KeyG', true);
  keycaps.setOn('KeyV', musicOn);
  showMusic.push((on) => keycaps.setOn('KeyV', on));

  /** Starts what the landing page (or the URL) picked: the demo, the mission, or the lessons. */
  startLevel = (m: MissionSpec) => {
    current = m;
    setLastMission(m.id);
    landing.hide();
    leaveAttract();
    if (tutor) tutor.mode = m.id === 'demo' ? 'demo' : 'solo';
    restart();
    training?.start();
  };

  /** How the run went, over the scene. */
  const showEnd = () => {
    if (!assembly) return;
    const st = mission.stats;
    const complete = mission.state === 'complete';
    const scored = mission.mode === 'mission';
    const helped = (tutor?.demoPanels ?? 0) > 0;
    const content: EndCardContent = {
      title: complete ? 'Panels installed' : 'Mission failed',
      tone: complete ? 'good' : 'alarm',
      summary: complete
        ? helped
          ? 'The servicer has power again. The autopilot fitted panel 1, and you fitted panel 2.'
          : 'Both panels are in, and the servicer has power again.'
        : `${capitalize(mission.failure ?? 'the run ended')}.`,
      score: complete && scored ? mission.score().toLocaleString('en-US') : null,
      rows: [
        ['Time', clock(st.time)],
        ['Panels in', `${assembly.next} of ${assembly.count}`],
        ['Attitude error', `${fixed(st.rmsAttitudeDeg, 2)}° average, ${fixed(st.peakAttitudeDeg, 1)}° worst`],
        ...(st.tumbleTime > 0.05 ? ([['Tumbling', `${fixed(st.tumbleTime, 1)} s`]] as [string, string][]) : []),
        ['Thrusters', st.rcsImpulse > 0.01 ? `${fixed(st.rcsImpulse, 1)} N·s, ${fixed(st.propellant, 1)} g of fuel` : 'not used'],
        ['Energy', `${Math.round(st.energy).toLocaleString('en-US')} J`],
        ['Hardest bump', st.fastestImpact > 0.001 ? `${fixed(st.fastestImpact * 100, 1)} cm/s` : 'none'],
        ...(session.orbit.enabled ? ([['Physics', '400 km orbit']] as [string, string][]) : []),
      ],
      actions: [
        { label: 'Fly again', primary: true, onClick: () => restart() },
        { label: 'Menu', onClick: () => openMenu() },
      ],
    };
    if (complete && !scored) content.note = 'Sandbox runs aren’t scored.';
    endCard.show(content);
  };

  window.addEventListener('keydown', (event) => {
    if (event.target instanceof HTMLInputElement) return; // typing in a field
    if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
    if (event.code === 'KeyV') {
      toggleMusic();
      keycaps.flash(event.code, 250);
      event.preventDefault();
      return;
    }
    if (landing.open) {
      if (landing.key(event)) event.preventDefault();
      return;
    }
    const demo = TRAINING ? DEMOS[Number(event.key) - 1] : undefined;
    let handled = true;
    if (event.key === '?') help.toggle();
    else if (event.key === 'Escape' && help.open) help.toggle(false);
    else if (event.key === 'Escape' && endCard.open) endCard.hide();
    else if (demo) session.play(demo.id);
    else if (event.code === 'Space') grab();
    else if (event.code === 'KeyG') (assembly ? toggleTips : grab)();
    else if (event.code === 'KeyH') toggleHold();
    else if (event.code === 'KeyR') toggleRcs();
    else if (event.code === 'KeyF') toggleSteer();
    else if (event.code === 'KeyC') cycleCams();
    else if (event.code === 'KeyX') toggleXray();
    else if (event.code === 'KeyT') toggleHandles();
    else if (event.code === 'KeyZ') toggleOrbit();
    else if (event.code === 'KeyN' && assembly) toggleMode();
    else if (event.code === 'KeyP') togglePause();
    else if (event.code === 'Backspace') restart();
    else if (event.code === 'KeyM') openMenu();
    else if (event.code === 'KeyB') outline = !outline;
    else handled = false;
    if (!handled) return;
    keycaps.flash(event.code, 250);
    event.preventDefault();
  });

  // Debug handle for poking at the sim from the console.
  Object.assign(window, { sim: { mj, model, data, session, view, tutor, training, landing, music, measure: () => measureMomentum(mj, model, data) } });

  // ---- Loop
  const focus = new THREE.Vector3();
  const basis = new THREE.Matrix4();
  let carry = 0;
  let last = performance.now();
  let physicsMs = 0;
  let realtime = 1;
  let lastHud = 0;

  /** The axes the move keys steer along: right, up, forward (world frame). */
  const steerAxes = (): [V3, V3, V3] => {
    if (steer === 'tool') {
      // As the tool camera sees it: right is the tool's y, up its x, forward its z.
      const q = session.target.quat;
      return [qrotate(q, [0, 1, 0]), qrotate(q, [1, 0, 0]), qrotate(q, [0, 0, 1])];
    }
    // By the view, kept level: W and S along the ground track of where the camera looks, A and D
    // square to it, Q and E straight down and up, however steeply the camera looks down.
    const e = basis.extractRotation(view.camera.matrixWorld).elements; // columns: right, up, back
    let forward: V3 = [-e[8], -e[9], 0];
    if (vnorm(forward) < 0.2) forward = [e[4], e[5], 0]; // looking straight down: the top of the screen is forward
    forward = vscale(forward, 1 / vnorm(forward));
    return [vcross(forward, [0, 0, 1]), [0, 0, 1], forward];
  };

  /** Turns held keys into a jog, unless something else is flying the arm or the menu is up. */
  const updateJog = () => {
    if (!landing.open && tutor?.stage === 'demo' && (keys.active || target.dragged)) tutor.takeOver();
    if (landing.open || runOver() || session.pilot) {
      session.jog = { linear: ZERO, angular: ZERO };
      return;
    }
    const fine = keys.fine;
    const [right, up, forward] = keys.move;
    const axes = steerAxes();
    let linear: V3 = vadd(vadd(vscale(axes[0], right), vscale(axes[1], up)), vscale(axes[2], forward));
    const n = vnorm(linear);
    if (n > 1) linear = vscale(linear, 1 / n);
    session.jog = {
      linear: vscale(linear, fine ? MOVE_SPEED.fine : MOVE_SPEED.normal),
      angular: vscale(keys.turn, fine ? TURN_SPEED.fine : TURN_SPEED.normal),
    };
    if ((keys.active || target.dragged) && session.script) session.cancelScript();
    if (target.dragged && session.armFree) session.target = target.dragged;
  };

  /** The keys a player would be holding to make the autopilot's motion. */
  const demoKeys = (motion: Motion): string[] => {
    const axes = steerAxes();
    const v = motion.linear;
    const move: V3 = [vdot(v, axes[0]), vdot(v, axes[1]), vdot(v, axes[2])];
    const speed = vnorm(v);
    const fine = speed > 0.004 && speed < MOVE_SPEED.fine * 1.3;
    const codes = keysFor(vscale(move, 1 / (fine ? MOVE_SPEED.fine : MOVE_SPEED.normal)), vscale(motion.angular, 1 / TURN_SPEED.normal));
    if (fine) codes.push('ShiftLeft');
    return codes;
  };

  /** Mission 1: toasts as panels go in, and the end card when the run is over. */
  const noticeEvents = () => {
    if (!assembly) return;
    if (assembly.next > lastNext) {
      const done = assembly.order[assembly.next - 1].label;
      toast.say(assembly.next < assembly.count ? `${capitalize(done)} latched: ${assembly.next} of ${assembly.count}.` : 'Both panels are in!', 'good', 6000);
    }
    lastNext = assembly.next;
    if (assembly.phase !== lastPhase) {
      if (assembly.phase === 'seating') toast.say('Lined up. The latch is pulling it in…', 'good');
      lastPhase = assembly.phase;
    }
    if (mission.state !== lastState) {
      lastState = mission.state;
      if (mission.state !== 'running') showEnd();
    }
  };

  /** The mission panel's "next" line: what the player should be doing now. */
  const nextStep = (): [string, Tone] => {
    if (!assembly) return ['', 'normal'];
    if (mission.state === 'failed') return ['—', 'muted'];
    if (assembly.phase === 'complete') return ['Done', 'good'];
    const slot = assembly.order[assembly.next];
    if (assembly.phase === 'seating') return ['Latching', 'good'];
    if (grapple.state === 'drawing') return ['Grabbing', 'good'];
    if (assembly.holdingNext()) return [`To ${slot.bay}`, 'warn'];
    return [`Grab ${slot.label}`, 'normal'];
  };

  const rcsStatus = (): [string, Tone] => {
    const used = rcs.totalImpulse > 0.005 ? ` · ${fixed(rcs.totalImpulse, 1)} N·s` : '';
    switch (rcs.mode) {
      case 'off':
        return [`Off${used}`, 'muted'];
      case 'standby':
        return [`Standby${used}`, 'good'];
      case 'recovering':
        return [`Firing${used}`, 'warn'];
      case 'unloading':
        return [`Unloading${used}`, 'warn'];
      case 'fault':
        return ['Stuck open', 'alarm'];
    }
  };

  /** The banner under the coach card when the spacecraft is in trouble. */
  const updateAlert = () => {
    let text = '';
    let tone: Tone = 'warn';
    if (rcs.mode === 'fault') [text, tone] = ['A thruster is stuck open', 'alarm'];
    else if (rcs.mode === 'recovering') [text, tone] = ['Thrusters firing to stop the tumble', 'warn'];
    else if (mission.tumbling && !attitude.enabled) [text, tone] = ['Drifting: press H for the wheel hold', 'warn'];
    else if (mission.tumbling && !rcs.enabled) [text, tone] = ['Tumbling: press R for the thrusters', 'alarm'];
    else if (mission.tumbling) [text, tone] = ['Tumbling', 'alarm'];
    alert.hidden = !text || endCard.open;
    if (alert.textContent !== text) alert.textContent = text;
    if (alert.dataset.tone !== tone) alert.dataset.tone = tone;
  };

  /** Small pills, top left, for anything out of the ordinary: paused, in orbit, sandbox, sped up. */
  const updateModes = () => {
    const list: [string, Tone][] = [];
    if (userPaused) list.push(['Paused', 'warn']);
    if (session.orbit.enabled) list.push(['In orbit', 'normal']);
    if (assembly && mission.mode === 'sandbox') list.push(['Sandbox', 'muted']);
    if (warp > 1) list.push([`${warp}× speed`, 'warn']);
    const key = list.map(([text]) => text).join('|');
    if (modes.dataset.key === key) return;
    modes.dataset.key = key;
    modes.replaceChildren(
      ...list.map(([text, tone]) => {
        const pill = document.createElement('span');
        pill.className = 'pill';
        pill.dataset.tone = tone;
        pill.textContent = text;
        return pill;
      }),
    );
  };

  const updateHud = (momentum: Momentum | null, approach: Approach | null) => {
    updateModes();
    const wheels = attitude.wheels;
    const error = vnorm(attitude.error(data)) * DEG;
    attitudePanel.setBadge(
      rcs.mode === 'recovering' ? 'Thrusters' : attitude.enabled ? 'Hold' : 'Free',
      rcs.mode === 'recovering' ? 'warn' : attitude.enabled ? 'good' : 'warn',
    );
    attitudePanel.set('error', `${fixed(error, 2)}°`, error > 10 ? 'alarm' : error > 3 ? 'warn' : 'normal');
    attitudePanel.set('rate', `${fixed(servicer.busRate(data) * DEG, 2)}°/s`, mission.tumbling ? 'alarm' : 'normal');
    const limited = wheels.some((w) => w.speedLimited || w.torqueLimited);
    attitudePanel.setBars(
      'wheels',
      wheels.map((w) => w.speed / DEFAULT_ATTITUDE.maxSpeed),
      limited ? 'max' : `${Math.round(Math.max(...wheels.map((w) => w.fill)) * 100)}%`,
    );
    attitudePanel.set('rcs', ...rcsStatus());

    if (momentumPanel && momentum) {
      const lArm = subtreeAngularMomentum(model, data, servicer.armRoot);
      let lWheels: Vec3 = [0, 0, 0];
      for (const wheel of servicer.wheelBodies) lWheels = add(lWheels, subtreeAngularMomentum(model, data, wheel));
      const lBus = sub(sub(momentum.angular, lArm), lWheels);
      // Left alone, the total angular momentum can't change. The thrusters, and in orbit Earth's
      // pull, push from outside; what they add is booked, so the check becomes a balance: the
      // change, less theirs, should still be nothing.
      const fromOutside: Vec3 = add(session.orbit.enabled ? session.orbit.impulse().angular : [0, 0, 0], rcs.impulse(data.time).angular);
      const pushed = norm(fromOutside) > 0;
      const drift = norm(sub(sub(momentum.angular, reference.angular), fromOutside));
      momentumPanel.set('arm', fixed(norm(lArm), 3));
      momentumPanel.set('bus', fixed(norm(lBus), 3));
      momentumPanel.set('wheels', fixed(norm(lWheels), 3));
      momentumPanel.set('outside', pushed ? fixed(norm(fromOutside), 3) : '—', pushed ? 'normal' : 'muted');
      momentumPanel.setLabel('drift', pushed ? 'Unaccounted' : 'Drift');
      momentumPanel.set('drift', sci(drift), drift < 1e-5 ? 'muted' : 'warn');
      momentumPanel.setBadge(pushed ? 'Balanced' : 'Conserved', drift < 1e-5 ? 'muted' : 'warn');
    }

    if (missionPanel && assembly) {
      const st = mission.stats;
      const [badge, badgeTone]: [string, Tone] =
        mission.state === 'complete'
          ? ['Complete', 'good']
          : mission.state === 'failed'
            ? ['Failed', 'alarm']
            : mission.tumbling
              ? ['Tumbling', 'alarm']
              : tutor?.stage === 'demo'
                ? ['Demo', 'warn']
                : mission.mode === 'sandbox'
                  ? ['Sandbox', 'muted']
                  : ['', 'normal'];
      missionPanel.setBadge(badge, badgeTone);
      missionPanel.set('panels', `${assembly.next} of ${assembly.count}`, assembly.next === assembly.count ? 'good' : 'normal');
      missionPanel.set('next', ...nextStep());
      missionPanel.set('time', clock(st.time));
      const scored = mission.mode === 'mission' && mission.state !== 'failed';
      missionPanel.set('score', scored ? mission.score().toLocaleString('en-US') : mission.mode === 'mission' ? '—' : 'unscored', scored ? 'normal' : 'muted');
    }

    armPanel.setBadge(session.script ? `${Math.round(session.script.run.progress(data.time) * 100)}%` : session.pilot ? 'Autopilot' : '', session.pilot ? 'warn' : 'muted');
    if (grapple.state === 'latched') armPanel.set('grapple', 'Latched', 'good');
    else if (grapple.state === 'drawing') armPanel.set('grapple', 'Closing', 'good');
    else armPanel.set('grapple', approach?.ready ? 'Ready' : 'Open', approach?.ready ? 'good' : 'normal');
    const held = grapple.state !== 'open' ? targetName(grapple.active) : '';
    armPanel.setLabel('approach', held ? 'Holding' : 'Pin');
    const near = approach ? `${capitalize(targetName(approach.target))} · ${fixed(approach.distance * 100, approach.distance < 0.1 ? 1 : 0)} cm · ${fixed(approach.angleDeg, 0)}°` : '—';
    armPanel.set('approach', held ? capitalize(held) : near, approach?.ready ? 'good' : 'normal');

    if (DEBUG) perf.textContent = `${Math.round(1 / dt)} Hz · ${fixed(paused() ? 0 : realtime, 2)}× real time · ${fixed(physicsMs, 1)} ms/frame`;
    keycaps.setText('Space', grapple.state === 'latched' ? 'let go' : 'grab');
    keycaps.setOn('Space', grapple.state === 'latched' || !!approach?.ready);
  };

  /** Mission 1's guides: the next bay's ghost, the line from the held panel to it, tags on the panels. */
  const updateGuides = (alignment: BayAlignment | null) => {
    labels.begin();
    if (attract) {
      slotGhost?.update(null, 'waiting', 0);
      slotLine.update(ZERO, ZERO, null);
    } else if (assembly && slotGhost) {
      const a = alignment;
      const seating = assembly.phase === 'seating';
      const slotLevel: SlotLevel = seating || a?.ready ? 'ready' : a && a.distance < 0.3 ? 'near' : 'waiting';
      slotGhost.update(assembly.bayPose(data)?.panel ?? null, slotLevel, performance.now() / 1000);
      const points = assembly.holdingNext() ? assembly.bayPoints(data) : null;
      const lineLevel: ApproachLevel | null = !points || !a ? null : seating || a.ready ? 'ready' : a.distance < 0.15 ? 'near' : 'far';
      slotLine.update(points?.mount ?? ZERO, points?.bay ?? ZERO, lineLevel);
      assembly.order.forEach((o, k) => {
        const held = grapple.state !== 'open' && grapple.active === o.target;
        if (k < assembly.next || held) return;
        const pin = readV3(data.site_xpos, 3 * grapple.targets[o.target].fixture);
        labels.show(o.label, capitalize(o.label), pin, k === assembly.next ? 'warn' : 'normal');
      });
      if (points && assembly.phase === 'assembling') labels.show('bay', capitalize(assembly.order[assembly.next].bay), points.bay, 'warn');
    } else if (TRAINING && grapple.state === 'open') {
      labels.show('pin', 'Grapple pin', readV3(data.site_xpos, 3 * grapple.targets[0].fixture), 'warn');
    }
    labels.end();
  };

  /** The tutorial is taking the player to a pin: the target flashes, to show where the pin goes. */
  const guidingToPin = () => {
    if (attract || landing.open || runOver() || grapple.state !== 'open') return false;
    if (training) return training.pinLesson;
    return !!tutor && (tutor.stage === 'demo' || tutor.tips);
  };

  const calloutAt = new THREE.Vector3();
  const calloutUp = new THREE.Vector3();
  /** The callout goes just above the jaws (below, if there's no room), clear of their snap. */
  const placeCallout = () => {
    if (!callout.visible) return;
    const ceiling = top.getBoundingClientRect().bottom + 12;
    const camera = view.camera;
    const at = calloutAt.fromArray(readV3(data.site_xpos, 3 * servicer.seatSite));
    // The open jaws reach about 10 cm from their middle: that far on screen, and a little more.
    const up = calloutUp.set(0, 0.1, 0).applyQuaternion(camera.quaternion).add(at).project(camera);
    at.project(camera);
    if (at.z > 1) return callout.place(null, ceiling); // behind the camera
    const w = window.innerWidth;
    const h = window.innerHeight;
    const clear = Math.max(40, Math.hypot(((up.x - at.x) * w) / 2, ((up.y - at.y) * h) / 2) + 24);
    callout.place({ x: ((at.x + 1) / 2) * w, y: ((1 - at.y) / 2) * h, clear }, ceiling);
  };

  /**
   * The side view: square to whatever is being lined up, and to the main view, so it shows the
   * distance the main view can't. Lining up a grab, the pin's axis is up the picture; carrying a
   * panel, the view is from in front of the bus, along the bay's side.
   */
  const placeSideCam = (approach: Approach | null) => {
    const cam = view.camera.position;
    const eyeFrom = (mid: V3, axis: V3, distance: number): V3 => {
      let side = vcross(axis, vsub([cam.x, cam.y, cam.z], mid));
      if (vnorm(side) < 1e-6) side = vcross(axis, [1, 0, 0]);
      return vadd(mid, vscale(side, distance / vnorm(side)));
    };
    const frames = assembly?.bayFrames(data);
    if (frames) {
      const busQuat = attitude.busQuat(data);
      const front = qrotate(busQuat, [1, 0, 0]);
      const up = qrotate(busQuat, [0, 0, 1]);
      const out = qrotate(frames.bay.quat, [0, 1, 0]);
      const mid = vlerp(frames.mount.pos, frames.bay.pos, 0.5);
      const gap = vnorm(vsub(frames.mount.pos, frames.bay.pos));
      const eye = vadd(vadd(vadd(mid, vscale(front, 1.5 + gap)), vscale(up, 0.25)), vscale(out, 0.15));
      sideCam.look(eye, vadd(mid, vscale(out, 0.1)), up);
      return;
    }
    const tool = readV3(data.site_xpos, 3 * servicer.toolSite);
    if (approach && approach.distance < 0.8) {
      const fixture = grapple.targets[approach.target].fixture;
      const pin = readV3(data.site_xpos, 3 * fixture);
      const axis = qrotate(mat3ToQuat(data.site_xmat, 9 * fixture), [0, 0, 1]);
      const mid = vlerp(tool, pin, 0.5);
      sideCam.look(eyeFrom(mid, axis, Math.max(0.55, approach.distance * 1.6)), mid, axis);
      return;
    }
    sideCam.look(eyeFrom(tool, [0, 0, 1], 1.4), tool, [0, 0, 1]);
  };

  const frame = (now: number) => {
    const elapsed = Math.min((now - last) / 1000, 0.25);
    last = now;

    updateJog();
    if (!paused()) {
      const plan = planSteps(carry, elapsed * warp, dt, MAX_STEPS_PER_FRAME * warp);
      carry = plan.carry;
      const t0 = performance.now();
      for (let i = 0; i < plan.steps; i++) session.step();
      physicsMs += (performance.now() - t0 - physicsMs) * 0.1;
      if (elapsed > 0) realtime += ((plan.steps * dt) / elapsed - realtime) * 0.05;
    } else carry = 0;

    if (attract) {
      // Fit panel 1, rest a moment, start again.
      if (attractPilot && attractPilot.state !== 'running') {
        if (!attractAgain) attractAgain = now + 4000;
        else if (now > attractAgain) attractRun();
      }
      frameForLanding();
    }

    // Fresh positions and velocities for rendering, readouts and the guides.
    const momentum = momentumPanel ? measureMomentum(mj, model, data) : null;
    const toolPos = readV3(data.site_xpos, 3 * servicer.toolSite);
    const approach = grapple.state !== 'latched' ? grapple.approach(data) : null;
    const alignment = assembly?.alignment(data) ?? null;
    if (!landing.open) {
      tutor?.update(approach, alignment);
      training?.update(now / 1000);
      noticeEvents();
    }

    bodies.sync(data);
    // The jaws swing (about 0.4 s end to end), closing as the latch draws a ball in. A grab that
    // wasn't allowed snaps them shut on nothing, three times as fast, and they swing open again.
    const ballToSeat = grapple.state === 'drawing' ? vnorm(vsub(readV3(data.site_xpos, 3 * grapple.targets[grapple.active].fixture), readV3(data.site_xpos, 3 * servicer.seatSite))) : 0;
    const snapping = grapple.state === 'open' && now - missAt < 260;
    const swing = (snapping ? 7.5 : 2.5) * elapsed;
    jaws.open += THREE.MathUtils.clamp((snapping ? 0 : jawTarget(grapple.state, ballToSeat)) - jaws.open, -swing, swing);
    target.show(session.target);
    target.highlight(guidingToPin() ? now / 1000 : null);
    target.object.visible = !attract;
    busGhost.visible = outline && !attract;
    const showHandles = handlesWanted && !session.pilot && !runOver() && !landing.open;
    if (target.handles !== showHandles) target.handles = showHandles;
    plumes.update(rcs.nozzles);
    const approachLevel: ApproachLevel | null = !approach || attract ? null : approach.ready ? 'ready' : approach.distance < 0.15 ? 'near' : 'far';
    approachLine.update(
      toolPos,
      approach ? readV3(data.site_xpos, 3 * grapple.targets[approach.target].fixture) : toolPos,
      grapple.state === 'drawing' && !attract ? 'ready' : approachLevel,
    );
    // The tool camera's crosshair goes green when a grab would take.
    insets.boresight.classList.toggle('ready', grapple.state === 'drawing' || !!approach?.ready);

    // Wheels glow as they spin up toward their speed limit (visible in x-ray).
    attitude.wheels.forEach((w, i) => {
      for (const mesh of wheelMeshes[i]) mesh.material.emissive.setRGB(0, 0, 0).lerp(w.fill < 0.7 ? wheelBusy : wheelFull, Math.min(1, w.fill / 0.7));
    });

    // The keys on screen: the ones held, or the ones the demo would be holding.
    const lit = new Set(keys.codes);
    if (lit.has('ShiftRight')) lit.add('ShiftLeft');
    if (tutor?.stage === 'demo' && tutor.autopilot && !paused()) for (const code of demoKeys(tutor.autopilot.motion)) lit.add(code);
    keycaps.setPressed(lit);
    if (landing.open) landing.setPressed(lit);

    // Follow the system's centre of mass: with no external forces it never accelerates (in orbit,
    // it rides the chief's orbit), so the camera is an inertial observer and the bus's own motion
    // stays visible.
    const com = data.subtree_com;
    const o = SCENE.viewOffset;
    view.sky.setTime(data.time, session.orbit.enabled ? session.orbit.R : null);
    view.follow(focus.set(com[0] + o[0], com[1] + o[1], com[2] + o[2]));
    view.render();
    updateGuides(alignment);
    placeCallout();
    if (cams !== 'off' && !landing.open) {
      boresight.update();
      view.renderInset(boresight.camera, insets.boresight);
      if (cams === 'both') {
        placeSideCam(approach);
        view.renderInset(sideCam.camera, insets.side);
      }
    }

    if (now - lastHud > 100 && !landing.open) {
      lastHud = now;
      updateHud(momentum, approach);
      updateAlert();
    }
    requestAnimationFrame(frame);
  };

  restart();
  if (pending) startLevel(pending);
  else if (PICKED) {
    startLevel(PICKED);
    toast.say('Press ? for the controls, M for the menu.', 'normal', 6000);
  } else if (landing.open) enterAttract();

  requestAnimationFrame((now) => {
    last = now;
    status.classList.add('hidden');
    window.setTimeout(() => (status.hidden = true), 700); // gone for good once the fade is done
    frame(now);
  });
}

main().catch((error: unknown) => {
  console.error(error);
  const status = document.getElementById('status')!;
  status.hidden = false;
  status.classList.remove('hidden');
  status.textContent = `Couldn't start: ${error instanceof Error ? error.message : String(error)}`;
  status.classList.add('error');
});
