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
import type { Motion } from './sim/autopilot';
import { DEMOS } from './sim/demos';
import { mat3ToQuat, qangle, qrotate, readV3, vadd, vcross, vdot, vlerp, vnorm, vscale, vsub, type V3 } from './math';
import { DEFAULT_PROFILE } from './control/profile';
import { DEFAULT_ATTITUDE } from './control/attitude';
import { createView, mainCameraOnly } from './render/view';
import { hardwareMaterials } from './render/materials';
import { BodyMirror } from './render/bodies';
import { boxGhost } from './render/ghost';
import { SlotGhost, type SlotLevel } from './render/slotGhost';
import { TargetGhost } from './render/target';
import { Boresight, SideCam } from './render/toolCam';
import { ApproachLine, type ApproachLevel } from './render/approachLine';
import { Plumes } from './render/plumes';
import { MISSIONS, missionFromUrl, missionUrl, type MissionSpec } from './missions';
import { KeyboardJog, keysFor } from './ui/teleop';
import { KeycapBar, MOVE_CLUSTER, TURN_CLUSTER, type Action } from './ui/keycaps';
import { Coach } from './ui/coach';
import { AlignScope, type AlignReading } from './ui/align';
import { bayReading, pinReading } from './ui/readings';
import { IntroMenu } from './ui/intro';
import { EndCard } from './ui/endCard';
import { ScreenLabels } from './ui/labels';
import { Help, Panel, Toast, fixed, missionTime, sci, type Tone } from './ui/panels';
import { Training } from './tutor/training';
import { Level1Tutor, type Level1App } from './tutor/level1';

/** The mission the URL asks for (`?mission=training` or `?mission=solar`). With none, the menu opens over Mission 1. */
const PICKED = missionFromUrl();
const MISSION: MissionSpec = PICKED ?? MISSIONS.find((m) => m.id === 'solar')!;
const TRAINING = MISSION.id === 'training';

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

type Section = { title: string; keys: [string, string][] };
const HELP: Section[] = [
  {
    title: 'ARM',
    keys: [
      ['W A S D', 'move the tool target forward, left, back, right'],
      ['Q E', 'move it down, up'],
      ['F', 'move keys steer by your view, or by the tool (W goes straight along it)'],
      ['I K', 'tip the tool’s axis up, down'],
      ['J L', 'swing it left, right'],
      ['U O', 'roll it anticlockwise, clockwise'],
      ['Shift', 'fine control: a quarter of the speed'],
      ['Space', 'grab the pin when every ALIGN check is green, or let go'],
      ['mouse', 'drag the target’s arrows to move it, its rings to turn it · T hides them'],
    ],
  },
  {
    title: 'SPACECRAFT',
    keys: [
      ['H', 'reaction-wheel attitude hold on or off'],
      ['R', 'RCS thrusters on or off: they stop a tumble the wheels can’t'],
      ['Z', 'zero-g, or a 400 km orbit (restarts)'],
      ['X', 'x-ray: see the reaction wheels'],
      ['B', 'outline of the starting attitude'],
    ],
  },
  {
    title: 'VIEW AND SIM',
    keys: [
      ['C', 'camera insets: boresight and side view, boresight only, none'],
      ...(TRAINING ? ([['1 2', 'demo moves: sweep, loop']] as [string, string][]) : ([['G', 'tips on or off'], ['N', 'mission or sandbox (restarts)']] as [string, string][])),
      ['P', 'pause'],
      ['⌫', 'restart'],
      ['M', 'missions and controls'],
      ['drag · scroll', 'orbit the camera · zoom'],
    ],
  },
  ...(TRAINING
    ? []
    : [
        {
          title: 'MISSION 1 · SOLAR PANEL REPAIR',
          keys: [
            ['goal', 'panel 1 into bay 1 (right), then panel 2 into bay 2 (left)'],
            ['grab', `the tool down the panel’s pin: within ${CAPTURE_ENVELOPE.distance * 100} cm and ${CAPTURE_ENVELOPE.angleDeg}°, under ${CAPTURE_ENVELOPE.speed * 100} cm/s`],
            ['latch', `the panel within ${LEVEL1.latch.distance * 100} cm and ${LEVEL1.latch.angleDeg}° of its bay, under ${LEVEL1.latch.speed * 100} cm/s`],
            ['fail', 'hitting anything faster than 5 cm/s'],
            ['tumbling', 'doesn’t end the mission: R fires the thrusters to recover'],
            ['score', 'quicker, steadier, less energy and propellant'],
          ] as [string, string][],
        },
      ]),
];

/** Minutes and seconds, e.g. 4:07. */
const clock = (seconds: number) => `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`;
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);

async function main(): Promise<void> {
  const status = document.getElementById('status')!;

  // The menu goes up first, so there's something to read while the physics loads.
  let pick: ((mission: MissionSpec) => void) | null = null;
  const intro = new IntroMenu(document.getElementById('intro')!, {
    current: PICKED?.id ?? null,
    onPick: (m) => {
      if (m.file !== MISSION.file) {
        window.location.assign(missionUrl(m.id));
        return;
      }
      window.history.replaceState(null, '', missionUrl(m.id));
      intro.setCurrent(m.id);
      intro.hide();
      pick?.(m);
    },
    onClose: () => intro.hide(),
  });
  if (!PICKED) intro.show();

  const mj = await loadMujoco(wasmUrl);
  const model = loadModel(mj, modelFiles, MISSION.file!);
  const data = new mj.MjData(model);
  const dt: number = model.opt.timestep;
  const session = new Session(mj, model, data, TRAINING ? {} : { assembly: LEVEL1 });
  const { servicer, grapple, assembly, mission, rcs, attitude } = session;
  if (!assembly) mission.mode = 'sandbox'; // the training has no mission to fail
  /** What to call a grapple target: the panel's name, or the box. */
  const targetLabel = (t: number) => assembly?.order.find((o) => o.target === t)?.label ?? 'the box';

  // ---- Scene
  const view = createView(document.getElementById('app')!, {
    cameraPosition: [...SCENE.camera],
    sky: {
      // A 400 km, ISS-like orbit, starting over the Gulf of Mexico: the same orbit the physics uses.
      orbit: LEO_400,
      sunDirection: SCENE.sun,
      earthTexture: 'textures/earth_8k.jpg',
      starCatalog: 'stars.json',
    },
  });
  const bodies = new BodyMirror(mj, model, { frames: { bus: 0.9, link7: 0.22 }, materials: hardwareMaterials() });
  view.scene.add(bodies.root);
  for (const name of ['bus', 'link7']) bodies.group(name).children.filter((c) => c.type === 'LineSegments').forEach(mainCameraOnly);
  bodies.showFrames = false;
  const busGhost = boxGhost(servicer.busHalfSize);
  view.scene.add(busGhost);
  mainCameraOnly(busGhost);
  const target = new TargetGhost(view.camera, view.renderer.domElement, view.scene, view.controls);
  const boresight = new Boresight(bodies.group('link7'), readV3(model.site_pos, 3 * servicer.toolSite));
  const sideCam = new SideCam();
  const insets = {
    views: document.getElementById('views')!,
    boresight: document.getElementById('boresight')!,
    side: document.getElementById('sidecam')!,
    sideLabel: document.querySelector<HTMLElement>('#sidecam .inset-label')!,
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
  const mast = { clock: document.getElementById('clock')!, sub: document.getElementById('subtitle')! };
  const left = document.getElementById('hud-left')!;
  const right = document.getElementById('hud-right')!;
  const attitudePanel = new Panel(left, 'ATTITUDE', [
    { key: 'error', label: 'error', big: true },
    { key: 'rate', label: 'rate' },
    { key: 'wheels', label: 'wheels', bars: ['X', 'Y', 'Z'] },
    { key: 'rcs', label: 'thrusters' },
  ]);
  const momentumPanel = new Panel(left, 'MOMENTUM  N·m·s', [
    { key: 'arm', label: 'arm' },
    { key: 'bus', label: 'bus' },
    { key: 'wheels', label: 'wheels' },
    { key: 'outside', label: 'from outside' },
    { key: 'drift', label: 'total drift' },
  ]);
  const missionPanel = assembly
    ? new Panel(right, 'SOLAR PANELS', [
        { key: 'panels', label: 'panels in', big: true },
        { key: 'next', label: 'next' },
        { key: 'time', label: 'time' },
        { key: 'score', label: 'score' },
      ])
    : null;
  const armPanel = new Panel(right, 'ARM', [
    { key: 'grapple', label: 'grapple', big: true },
    { key: 'approach', label: 'target' },
    { key: 'tool', label: 'tool error' },
  ]);
  armPanel.element.classList.add('arm-panel');
  const alignNode = document.createElement('section');
  alignNode.className = 'panel align';
  alignNode.hidden = true;
  right.append(alignNode);
  const align = new AlignScope(alignNode);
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
  const toast = new Toast(document.getElementById('toast')!);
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

  /** Mission 1 is over (complete or failed): the arm no longer takes orders. */
  const runOver = () => !!assembly && mission.state !== 'running';

  const app: Level1App = {
    session,
    restart: () => restart(),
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
          startMission: () => window.location.assign(missionUrl('solar')),
        },
        coach,
      )
    : null;
  const paused = () => userPaused || intro.open || !!tutor?.blocking;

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
    tutor?.reset();
    training?.restartLesson();
  };

  /** Why a capture didn't start, in the player's terms. */
  const notReady = (a: Approach): string => {
    const e = CAPTURE_ENVELOPE;
    const what = assembly ? `${capitalize(targetLabel(a.target))}: ` : '';
    if (a.distance > e.distance) return `${what}too far, ${fixed(a.distance * 100, 1)} cm (grab within ${e.distance * 100} cm)`;
    if (a.angleDeg > e.angleDeg) return `${what}not lined up, ${fixed(a.angleDeg, 1)}° off the pin's axis (within ${e.angleDeg}°)`;
    if (a.speed > e.speed) return `${what}closing too fast, ${fixed(a.speed * 100, 1)} cm/s (under ${e.speed * 100} cm/s)`;
    return `${what}turning too fast against the pin, ${fixed(a.rateDeg, 1)}°/s (under ${e.rateDeg}°/s)`;
  };

  const grab = () => {
    if (runOver()) return;
    tutor?.takeOver();
    const result = session.grab();
    if (result === 'drawing') toast.say(`Got ${targetLabel(grapple.active)}. Drawing the pin into the seat…`, 'good');
    else if (result === 'released') toast.say('Let go.');
    else if (result === 'busy') toast.say(assembly?.phase === 'seating' ? 'The bay’s latch has it: drawing the panel in.' : 'Still drawing in.');
    else {
      const a = grapple.approach(data);
      toast.say(a ? notReady(a) : 'Nothing to grab.', 'warn');
    }
  };
  const setHold = (on: boolean) => {
    attitude.enabled = on;
    keycaps.setOn('KeyH', on);
  };
  const toggleHold = () => {
    setHold(!attitude.enabled);
    toast.say(
      attitude.enabled
        ? "Attitude hold on: the wheels take the arm's push-back and bring the bus home."
        : 'Attitude hold off: nothing stops the bus turning when the arm moves.',
      attitude.enabled ? 'good' : 'warn',
    );
  };
  const setRcs = (on: boolean) => {
    rcs.enabled = on;
    keycaps.setOn('KeyR', on);
  };
  const toggleRcs = () => {
    setRcs(!rcs.enabled);
    toast.say(
      rcs.enabled
        ? 'RCS on: the thrusters stay quiet while the wheels cope, and take over if the bus tumbles or the wheels fill up. Propellant costs score.'
        : 'RCS off: the wheels are on their own.',
      rcs.enabled ? 'good' : 'normal',
      6000,
    );
  };
  const setSteer = (frame: 'view' | 'tool') => {
    steer = frame;
    keycaps.setOn('KeyF', frame === 'tool');
    keycaps.setText('KeyF', frame === 'tool' ? 'steer: tool' : 'steer: view');
    keycaps.setTitle('move', frame === 'tool' ? 'MOVE · BY THE TOOL' : 'MOVE · BY YOUR VIEW');
  };
  const toggleSteer = () => {
    setSteer(steer === 'view' ? 'tool' : 'view');
    toast.say(
      steer === 'tool'
        ? 'Move keys steer by the tool, as the BORESIGHT camera sees it: W straight along the tool, A D left and right, Q E down and up.'
        : 'Move keys steer by your view: W away from you, A D left and right, Q E down and up.',
      'normal',
      5000,
    );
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
    toast.say(xray ? 'X-ray: the three reaction wheels glow as they spin up.' : 'X-ray off.', 'normal', 2500);
  };
  const toggleHandles = () => {
    handlesWanted = !handlesWanted;
    toast.say(handlesWanted ? 'Drag handles on the target: arrows to move it, rings to turn it.' : 'Drag handles hidden. T brings them back.', 'normal', 2500);
  };
  const toggleOrbit = () => {
    session.setOrbit(!session.orbit.enabled);
    restart();
    toast.say(
      session.orbit.enabled
        ? 'Orbit, 400 km up. Earth’s pull differs slightly across the spacecraft: loose parts drift apart, long ones twist toward Earth, and Earth goes round once an orbit. Z for zero-g.'
        : 'Zero-g: no orbit. Nothing moves that you don’t push. Z for orbit.',
      'normal',
      9000,
    );
  };
  const toggleMode = () => {
    if (!assembly) return;
    mission.mode = mission.mode === 'mission' ? 'sandbox' : 'mission';
    restart();
    toast.say(
      mission.mode === 'sandbox'
        ? 'Sandbox: nothing fails and nothing is scored. N for a real mission.'
        : 'Mission: don’t hit anything faster than 5 cm/s. Scored on time, steadiness, energy and propellant.',
      'normal',
      6000,
    );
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
    if (intro.open) intro.hide();
    else intro.show();
  };

  // ---- The keys on screen
  const ACTIONS: Action[] = [
    { code: 'Space', label: 'Space', text: 'grab', title: 'Grab the pin when every ALIGN check is green, or let go (Space)', onPress: grab },
    { code: 'ShiftLeft', label: 'Shift', text: 'fine', title: 'Hold Shift for fine control, a quarter of the speed (tap here to lock it on)', onPress: toggleFine },
    { code: 'KeyF', label: 'F', text: 'steer: view', title: 'Move keys steer by your view, or by the tool (F)', onPress: toggleSteer },
    { code: 'KeyH', label: 'H', text: 'wheels', title: 'Reaction-wheel attitude hold on or off (H)', onPress: toggleHold },
    { code: 'KeyR', label: 'R', text: 'RCS', title: 'RCS thrusters on or off (R)', onPress: toggleRcs },
    { code: 'KeyC', label: 'C', text: 'cameras', title: 'Camera insets: boresight and side view, boresight only, none (C)', onPress: cycleCams },
    ...(TRAINING
      ? DEMOS.map((d, i): Action => ({ code: `Digit${i + 1}`, label: String(i + 1), text: d.label.toLowerCase(), title: d.summary, onPress: () => session.play(d.id) }))
      : [{ code: 'KeyG', label: 'G', text: 'tips', title: 'Tips on or off (G)', onPress: toggleTips } as Action]),
    { code: 'KeyP', label: 'P', text: 'pause', title: 'Pause or resume (P)', onPress: togglePause },
    { code: 'Backspace', label: '⌫', text: 'restart', title: 'Back to the start (Backspace)', onPress: restart },
    { code: 'KeyM', label: 'M', text: 'menu', title: 'Missions and controls (M)', onPress: openMenu },
    { code: 'Slash', label: '?', text: 'help', title: 'All the controls (?)', onPress: () => help.toggle() },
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

  restart();
  pick = () => {
    restart();
    training?.start();
  };
  training?.start();
  if (PICKED && !tutor) toast.say('? for every control, M for the missions.', 'normal', 6000);

  /** How the run went, over the scene. */
  const showEnd = () => {
    if (!assembly) return;
    const st = mission.stats;
    const complete = mission.state === 'complete';
    const scored = mission.mode === 'mission';
    const byDemo = tutor && tutor.demoPanels > 0 ? ` (the autopilot fitted panel 1)` : '';
    endCard.show({
      title: complete ? 'PANELS INSTALLED' : 'MISSION FAILED',
      tone: complete ? 'good' : 'alarm',
      summary: complete ? `Both new panels are latched in their bays${byDemo}. The servicer has power again.` : `${mission.failure}.`,
      rows: [
        ['time', clock(st.time)],
        ['panels in', `${assembly.next} of ${assembly.count}`],
        ['attitude error, rms · peak', `${fixed(st.rmsAttitudeDeg, 2)}° · ${fixed(st.peakAttitudeDeg, 1)}°`],
        ['time tumbling', st.tumbleTime > 0.05 ? `${fixed(st.tumbleTime, 1)} s` : 'none'],
        ['thrusters', st.rcsImpulse > 0.01 ? `${fixed(st.rcsImpulse, 1)} N·s · ${fixed(st.propellant, 1)} g` : 'not used'],
        ['actuator energy', `${Math.round(st.energy).toLocaleString('en-US')} J`],
        ['fullest wheel', `${Math.round(st.peakWheel * 100)}%`],
        ['fastest contact', st.fastestImpact > 0.001 ? `${fixed(st.fastestImpact * 100, 1)} cm/s` : 'none'],
        ['physics', session.orbit.enabled ? '400 km orbit' : 'zero-g'],
      ],
      score: !scored ? { label: 'SANDBOX', value: 'unscored' } : complete ? { label: 'SCORE', value: mission.score().toLocaleString('en-US') } : { label: 'SCORE', value: '—' },
      foot: '⌫ to fly again · M for the missions · N for mission or sandbox · click outside to look around',
    });
  };

  window.addEventListener('keydown', (event) => {
    if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
    if (intro.open) {
      if (event.key === 'Escape' || event.code === 'KeyM') {
        intro.hide();
        event.preventDefault();
      }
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
    else if (event.code === 'KeyB') busGhost.visible = !busGhost.visible;
    else handled = false;
    if (!handled) return;
    keycaps.flash(event.code, 250);
    event.preventDefault();
  });

  // Debug handle for poking at the sim from the console.
  Object.assign(window, { sim: { mj, model, data, session, view, tutor, training, measure: () => measureMomentum(mj, model, data) } });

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
      // As the boresight camera sees it: right is the tool's y, up its x, forward its z.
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

  /** Turns held keys into a jog, unless something else is flying the arm. */
  const updateJog = () => {
    if (tutor?.stage === 'demo' && (keys.active || target.dragged)) tutor.takeOver();
    if (runOver() || session.pilot || intro.open) {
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
      toast.say(
        assembly.next < assembly.count ? `${capitalize(done)} latched: ${assembly.next} of ${assembly.count}.` : `${capitalize(done)} latched. Both panels are in!`,
        'good',
        6000,
      );
    }
    lastNext = assembly.next;
    if (assembly.phase !== lastPhase) {
      if (assembly.phase === 'seating') toast.say('Lined up: the bay’s latch is drawing the panel in…', 'good');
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
    if (assembly.phase === 'complete') return ['done', 'good'];
    const slot = assembly.order[assembly.next];
    if (assembly.phase === 'seating') return ['latching', 'good'];
    if (grapple.state === 'drawing') return ['grabbing', 'good'];
    if (assembly.holdingNext()) return [`to ${slot.bay}`, 'warn'];
    return [`grab ${slot.label}`, 'normal'];
  };

  const rcsStatus = (): [string, Tone] => {
    const impulse = rcs.totalImpulse > 0.005 ? ` · ${fixed(rcs.totalImpulse, 1)} N·s` : '';
    switch (rcs.mode) {
      case 'off':
        return [`off${impulse}`, 'muted'];
      case 'standby':
        return [`standby${impulse}`, 'good'];
      case 'recovering':
        return [`FIRING${impulse}`, 'warn'];
      case 'unloading':
        return [`unloading${impulse}`, 'warn'];
      case 'fault':
        return ['STUCK VALVE', 'alarm'];
    }
  };

  /** The banner under the coach card when the bus is in trouble. */
  const updateAlert = () => {
    let text = '';
    let tone: Tone = 'warn';
    if (rcs.mode === 'fault') [text, tone] = ['THRUSTER FAULT · A VALVE IS STUCK OPEN', 'alarm'];
    else if (rcs.mode === 'recovering') [text, tone] = ['RCS FIRING · STOPPING THE TUMBLE', 'warn'];
    else if (mission.tumbling && !attitude.enabled) [text, tone] = ['BUS ADRIFT · H TURNS THE ATTITUDE HOLD ON', 'warn'];
    else if (mission.tumbling && !rcs.enabled) [text, tone] = ['TUMBLING · TOO MUCH FOR THE WHEELS · R FIRES THE RCS', 'alarm'];
    else if (mission.tumbling) [text, tone] = ['TUMBLING', 'alarm'];
    alert.hidden = !text || endCard.open;
    if (alert.textContent !== text) alert.textContent = text;
    if (alert.dataset.tone !== tone) alert.dataset.tone = tone;
  };

  const updateHud = (momentum: Momentum, approach: Approach | null, toolPos: V3) => {
    const wheels = attitude.wheels;
    mast.clock.textContent = missionTime(data.time);
    const physics = session.orbit.enabled ? ' · ORBIT' : '';
    const speed = warp > 1 ? ` · ${warp}× SPEED` : '';
    const what = TRAINING
      ? session.script
        ? `TRAINING · DEMO: ${session.script.label.toUpperCase()}`
        : 'TRAINING · FLIGHT SCHOOL'
      : `MISSION 1 · SOLAR PANEL REPAIR${mission.mode === 'sandbox' ? ' · SANDBOX' : ''}`;
    mast.sub.textContent = userPaused ? 'PAUSED' : `${what}${physics}${speed}`;

    const error = vnorm(attitude.error(data)) * DEG;
    attitudePanel.setBadge(rcs.mode === 'recovering' ? 'RCS' : attitude.enabled ? 'HOLD' : 'FREE', rcs.mode === 'recovering' ? 'warn' : attitude.enabled ? 'good' : 'warn');
    attitudePanel.set('error', `${fixed(error, 2)}°`, error > 10 ? 'alarm' : error > 3 ? 'warn' : 'normal');
    attitudePanel.set('rate', `${fixed(servicer.busRate(data) * DEG, 2)} °/s`, mission.tumbling ? 'alarm' : 'normal');
    const limited = wheels.some((w) => w.speedLimited) ? 'SPEED LIMIT' : wheels.some((w) => w.torqueLimited) ? 'TORQUE LIMIT' : '';
    attitudePanel.setBars(
      'wheels',
      wheels.map((w) => w.speed / DEFAULT_ATTITUDE.maxSpeed),
      limited || `${Math.round(Math.max(...wheels.map((w) => w.fill)) * 100)}%`,
    );
    attitudePanel.set('rcs', ...rcsStatus());

    const lArm = subtreeAngularMomentum(model, data, servicer.armRoot);
    let lWheels: Vec3 = [0, 0, 0];
    for (const wheel of servicer.wheelBodies) lWheels = add(lWheels, subtreeAngularMomentum(model, data, wheel));
    const lBus = sub(sub(momentum.angular, lArm), lWheels);
    // Left alone, the total angular momentum can't change. The thrusters, and in orbit Earth's pull,
    // push from outside; what they add is booked, so the check becomes a balance: the change, less
    // theirs, should still be nothing.
    const fromOutside: Vec3 = add(session.orbit.enabled ? session.orbit.impulse().angular : [0, 0, 0], rcs.impulse(data.time).angular);
    const pushed = norm(fromOutside) > 0;
    const drift = norm(sub(sub(momentum.angular, reference.angular), fromOutside));
    momentumPanel.set('arm', fixed(norm(lArm), 3));
    momentumPanel.set('bus', fixed(norm(lBus), 3));
    momentumPanel.set('wheels', fixed(norm(lWheels), 3));
    momentumPanel.set('outside', pushed ? fixed(norm(fromOutside), 3) : '—', pushed ? 'normal' : 'muted');
    momentumPanel.setLabel('drift', pushed ? 'unaccounted' : 'total drift');
    momentumPanel.set('drift', sci(drift), drift < 1e-5 ? 'muted' : 'warn');
    momentumPanel.setBadge(pushed ? 'BALANCED' : 'CONSERVED', drift < 1e-5 ? 'muted' : 'warn');

    if (missionPanel && assembly) {
      const st = mission.stats;
      const [badge, badgeTone]: [string, Tone] =
        mission.state === 'complete'
          ? ['COMPLETE', 'good']
          : mission.state === 'failed'
            ? ['FAILED', 'alarm']
            : mission.tumbling
              ? ['TUMBLING', 'alarm']
              : tutor?.stage === 'demo'
                ? ['DEMO', 'warn']
                : mission.mode === 'mission'
                  ? ['MISSION', 'good']
                  : ['SANDBOX', 'muted'];
      missionPanel.setBadge(badge, badgeTone);
      missionPanel.set('panels', `${assembly.next} of ${assembly.count}`, assembly.next === assembly.count ? 'good' : 'normal');
      missionPanel.set('next', ...nextStep());
      missionPanel.set('time', clock(st.time));
      const scored = mission.mode === 'mission' && mission.state !== 'failed';
      missionPanel.set('score', scored ? mission.score().toLocaleString('en-US') : mission.mode === 'mission' ? '—' : 'unscored', scored ? 'normal' : 'muted');
    }

    armPanel.setBadge(
      session.script
        ? `${Math.round(session.script.run.progress(data.time) * 100)}%`
        : session.pilot
          ? 'AUTOPILOT'
          : grapple.state === 'drawing' || assembly?.phase === 'seating'
            ? 'AUTO'
            : 'TELEOP',
      session.pilot ? 'warn' : 'muted',
    );
    if (grapple.state === 'latched') armPanel.set('grapple', 'LATCHED', 'good');
    else if (grapple.state === 'drawing') armPanel.set('grapple', 'DRAWING IN', 'good');
    else armPanel.set('grapple', approach?.ready ? 'READY' : 'OPEN', approach?.ready ? 'good' : 'normal');
    const held = grapple.state !== 'open' ? targetLabel(grapple.active) : '';
    const near = approach ? `${fixed(approach.distance * 100, approach.distance < 0.1 ? 1 : 0)} cm · ${fixed(approach.angleDeg, 0)}°` : '—';
    armPanel.set('approach', held ? `holding ${held}` : approach ? `${targetLabel(approach.target)} · ${near}` : near, approach?.ready ? 'good' : 'normal');
    const toolQuat = mat3ToQuat(data.site_xmat, 9 * servicer.toolSite);
    armPanel.set('tool', session.script ? '—' : `${fixed(vnorm(vsub(session.target.pos, toolPos)) * 1000, 0)} mm · ${fixed(qangle(session.target.quat, toolQuat) * DEG, 1)}°`);

    perf.textContent = `${Math.round(1 / dt)} Hz · ${fixed(paused() ? 0 : realtime, 2)}× real time · ${fixed(physicsMs, 1)} ms/frame`;
    keycaps.setText('Space', grapple.state === 'latched' ? 'let go' : 'grab');
    keycaps.setOn('Space', grapple.state === 'latched' || !!approach?.ready);
  };

  /** Mission 1's guides: the next bay's ghost, the line from the held panel to it, tags on the panels. */
  const updateGuides = (alignment: BayAlignment | null) => {
    labels.begin();
    if (assembly && slotGhost) {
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
        const next = k === assembly.next;
        labels.show(o.label, next ? `${o.label} · next` : o.label, pin, next ? 'warn' : 'normal');
      });
      if (points && assembly.phase === 'assembling') labels.show('bay', assembly.order[assembly.next].bay, points.bay, 'warn');
    } else if (TRAINING && grapple.state === 'open') {
      labels.show('pin', 'grapple pin', readV3(data.site_xpos, 3 * grapple.targets[0].fixture), 'warn');
    }
    labels.end();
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
      insets.sideLabel.textContent = `SIDE · ${assembly!.order[assembly!.next].bay.toUpperCase()}`;
      return;
    }
    const tool = readV3(data.site_xpos, 3 * servicer.toolSite);
    if (approach && approach.distance < 0.8) {
      const fixture = grapple.targets[approach.target].fixture;
      const pin = readV3(data.site_xpos, 3 * fixture);
      const axis = qrotate(mat3ToQuat(data.site_xmat, 9 * fixture), [0, 0, 1]);
      const mid = vlerp(tool, pin, 0.5);
      sideCam.look(eyeFrom(mid, axis, Math.max(0.55, approach.distance * 1.6)), mid, axis);
      insets.sideLabel.textContent = `SIDE · ${targetLabel(approach.target).toUpperCase()} PIN`;
      return;
    }
    sideCam.look(eyeFrom(tool, [0, 0, 1], 1.4), tool, [0, 0, 1]);
    insets.sideLabel.textContent = 'SIDE · TOOL';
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

    // Fresh positions and velocities for rendering, readouts and the guides.
    const momentum = measureMomentum(mj, model, data);
    const toolPos = readV3(data.site_xpos, 3 * servicer.toolSite);
    const approach = grapple.state !== 'latched' ? grapple.approach(data) : null;
    const alignment = assembly?.alignment(data) ?? null;
    tutor?.update(approach, alignment);
    training?.update(now / 1000);
    noticeEvents();

    bodies.sync(data);
    target.show(session.target);
    const showHandles = handlesWanted && !session.pilot && !runOver();
    if (target.handles !== showHandles) target.handles = showHandles;
    plumes.update(rcs.nozzles);
    const approachLevel: ApproachLevel | null = !approach ? null : approach.ready ? 'ready' : approach.distance < 0.15 ? 'near' : 'far';
    approachLine.update(
      toolPos,
      approach ? readV3(data.site_xpos, 3 * grapple.targets[approach.target].fixture) : toolPos,
      grapple.state === 'drawing' ? 'ready' : approachLevel,
    );
    const reading: AlignReading | null = grapple.state === 'latched' ? bayReading(session) : approach ? pinReading(session, approach, targetLabel(approach.target)) : null;
    align.update(reading);
    right.classList.toggle('aligning', reading !== null);

    // Wheels glow as they spin up toward their speed limit (visible in x-ray).
    attitude.wheels.forEach((w, i) => {
      for (const mesh of wheelMeshes[i]) mesh.material.emissive.setRGB(0, 0, 0).lerp(w.fill < 0.7 ? wheelBusy : wheelFull, Math.min(1, w.fill / 0.7));
    });

    // The keys on screen: the ones held, or the ones the demo would be holding.
    const lit = new Set(keys.codes);
    if (lit.has('ShiftRight')) lit.add('ShiftLeft');
    if (tutor?.stage === 'demo' && tutor.autopilot && !paused()) for (const code of demoKeys(tutor.autopilot.motion)) lit.add(code);
    keycaps.setPressed(lit);

    // Follow the system's centre of mass: with no external forces it never accelerates (in orbit,
    // it rides the chief's orbit), so the camera is an inertial observer and the bus's own motion
    // stays visible.
    const com = data.subtree_com;
    const o = SCENE.viewOffset;
    view.sky.setTime(data.time, session.orbit.enabled ? session.orbit.R : null);
    view.follow(focus.set(com[0] + o[0], com[1] + o[1], com[2] + o[2]));
    view.render();
    updateGuides(alignment);
    if (cams !== 'off') {
      boresight.update();
      view.renderInset(boresight.camera, insets.boresight);
      if (cams === 'both') {
        placeSideCam(approach);
        view.renderInset(sideCam.camera, insets.side);
      }
    }

    if (now - lastHud > 100) {
      lastHud = now;
      updateHud(momentum, approach, toolPos);
      updateAlert();
    }
    requestAnimationFrame(frame);
  };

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
  status.textContent = `Couldn't start the simulator: ${error instanceof Error ? error.message : String(error)}`;
  status.classList.add('error');
});
