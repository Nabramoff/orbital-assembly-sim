import './style.css';
import * as THREE from 'three';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import { loadModel, loadMujoco } from './sim/mujoco';
import { modelFiles } from './sim/models';
import { add, measureMomentum, norm, sub, subtreeAngularMomentum, type Momentum, type Vec3 } from './sim/momentum';
import { planSteps } from './sim/loop';
import { Session } from './sim/session';
import { CAPTURE_ENVELOPE, type Approach } from './sim/grapple';
import { LEVEL1_WING } from './sim/level';
import { LEO_400 } from './sim/orbit';
import type { WingPhase } from './sim/wing';
import type { MissionState } from './sim/mission';
import { DEMOS } from './sim/demos';
import { mat3ToQuat, qangle, readV3, vadd, vnorm, vscale, vsub, type V3 } from './math';
import { DEFAULT_PROFILE } from './control/profile';
import { DEFAULT_ATTITUDE } from './control/attitude';
import { createView, mainCameraOnly } from './render/view';
import { hardwareMaterials } from './render/materials';
import { BodyMirror } from './render/bodies';
import { boxGhost } from './render/ghost';
import { SlotGhost, type SlotLevel } from './render/slotGhost';
import { TargetGhost } from './render/target';
import { ToolCam } from './render/toolCam';
import { ApproachLine, type ApproachLevel } from './render/approachLine';
import { Controls } from './ui/controls';
import { KeyboardJog } from './ui/teleop';
import { EndCard } from './ui/endCard';
import { ScreenLabels } from './ui/labels';
import { Help, Panel, Toast, fixed, missionTime, sci, type Tone } from './ui/panels';

/** `?scene=training`: the floating box from milestones 3 to 5, with the demo moves. Otherwise, Level 1. */
const TRAINING = new URLSearchParams(window.location.search).get('scene') === 'training';

const SCENE = TRAINING
  ? {
      file: 'scene.xml',
      camera: [3.6, -3.9, 2.4] as const,
      /** Offset from the system's centre of mass to the point the camera orbits: the arm's workspace. */
      viewOffset: [0.45, 0.1, 0.1] as V3,
      // The sun sits 18° above the local horizon, off to the camera's left, so the hardware is
      // side-lit with long shadows and the day/night line shows near the far horizon.
      sun: new THREE.Vector3(-0.36, -0.88, 0.31),
    }
  : {
      file: 'level1.xml',
      // From the front and the wing's side (+y), so the slots and every panel are in view.
      camera: [3.5, 2.9, 2.3] as const,
      viewOffset: [0.3, -0.1, 0.3] as V3,
      // The same low sun, but from the wing's side, so the slots aren't in the bus's shadow.
      sun: new THREE.Vector3(-0.36, 0.88, 0.31),
    };

/** At 1 kHz this is 50 ms of simulated time per frame; below ~20 fps the sim runs in slow motion. */
const MAX_STEPS_PER_FRAME = 50;
/** Jog speeds: normal and with Shift held (the motion profile caps the arm at the same speed). */
const MOVE_SPEED = { normal: DEFAULT_PROFILE.speed, fine: DEFAULT_PROFILE.speed / 4 }; // m/s
const TURN_SPEED = { normal: (20 * Math.PI) / 180, fine: (5 * Math.PI) / 180 }; // rad/s
const DEG = 180 / Math.PI;

const HELP: { title: string; keys: [string, string][] }[] = [
  ...(TRAINING
    ? []
    : [
        {
          title: 'LEVEL 1 · SOLAR WING',
          keys: [
            ['goal', 'latch the four panels onto the wing, in order'],
            ['grab', 'fly the tool down onto a panel’s pin, line up, G'],
            ['latch', `its bottom edge within ${LEVEL1_WING.latch.distance * 100} cm and ${LEVEL1_WING.latch.angleDeg}° of the slot, under ${LEVEL1_WING.latch.speed * 100} cm/s`],
            ['fail', 'bus over 10° off for 3 s, or a contact over 80 N'],
            ['score', 'quicker, steadier, less wheel energy'],
          ] as [string, string][],
        },
      ]),
  {
    title: 'ARM',
    keys: [
      ['W A S D', 'move the target forward, left, back, right (relative to the view)'],
      ['Q E', 'move it down, up'],
      ['I K · J L · U O', 'turn it about the tool’s axes'],
      ['Shift', 'fine control, a quarter of the speed'],
      ['G', 'grab the pin, or let go'],
      ['T', 'drag handles on the target: move, turn, hidden'],
    ],
  },
  {
    title: 'SPACECRAFT',
    keys: [
      ['H', 'attitude hold on or off'],
      ['Z', 'zero-g, or a 400 km orbit (restarts)'],
      ...(TRAINING ? ([['1  2', 'demo moves: sweep, loop']] as [string, string][]) : []),
      ['X', 'x-ray: see the reaction wheels'],
      ['C', 'tool camera'],
      ['B · F', 'start-attitude outline · axes'],
    ],
  },
  {
    title: 'SIM',
    keys: [
      ...(TRAINING ? [] : ([['M', 'mission or sandbox (restarts the level)']] as [string, string][])),
      ['Space', 'pause'],
      ['R', TRAINING ? 'reset' : 'restart'],
      ['drag · scroll', 'orbit the camera · zoom'],
    ],
  },
];

/** Minutes and seconds, e.g. 4:07. */
const clock = (seconds: number) => `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`;
const capitalize = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);

async function main(): Promise<void> {
  const status = document.getElementById('status')!;
  const mj = await loadMujoco(wasmUrl);
  const model = loadModel(mj, modelFiles, SCENE.file);
  const data = new mj.MjData(model);
  const dt: number = model.opt.timestep;
  const session = new Session(mj, model, data, TRAINING ? {} : { wing: LEVEL1_WING });
  const { servicer, grapple, wing, mission } = session;
  if (!wing) mission.mode = 'sandbox'; // the training scene has no mission to fail
  /** What to call a grapple target: the wing's name for a panel, or the box. */
  const targetLabel = (t: number) => wing?.order.find((o) => o.target === t)?.label ?? 'the box';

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
  const toolCam = new ToolCam(bodies.group('link7'));
  const toolCamFrame = document.getElementById('toolcam')!;
  const approachLine = new ApproachLine();
  view.scene.add(approachLine.line);
  const keys = new KeyboardJog(window);
  const busMeshes = bodies.meshes('bus');
  const wheelMeshes = ['rw_x', 'rw_y', 'rw_z'].map((name) => bodies.meshes(name));
  const wheelBusy = new THREE.Color(0xe8c27a).multiplyScalar(0.8);
  const wheelFull = new THREE.Color(0xff6a4d);

  // Level 1 guides: a ghost of the next slot, a line from the held panel's edge to it, panel tags.
  let slotGhost: SlotGhost | null = null;
  const slotLine = new ApproachLine();
  if (wing) {
    const g = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM.value, LEVEL1_WING.slots[0].panel);
    const size = model.geom_size;
    slotGhost = new SlotGhost([size[3 * g], size[3 * g + 1], size[3 * g + 2]]);
    view.scene.add(slotGhost.group, slotLine.line);
  }
  const labels = new ScreenLabels(document.getElementById('labels')!, view.camera);

  // ---- HUD
  const mast = {
    clock: document.getElementById('clock')!,
    sub: document.getElementById('subtitle')!,
  };
  const left = document.getElementById('hud-left')!;
  const right = document.getElementById('hud-right')!;
  const attitudePanel = new Panel(left, 'ATTITUDE', [
    { key: 'error', label: 'error', big: true },
    { key: 'rate', label: 'rate' },
    { key: 'wheels', label: 'wheels', bars: ['X', 'Y', 'Z'] },
  ]);
  const momentumPanel = new Panel(left, 'MOMENTUM  N·m·s', [
    { key: 'arm', label: 'arm' },
    { key: 'bus', label: 'bus' },
    { key: 'wheels', label: 'wheels' },
    { key: 'orbit', label: 'from orbit' },
    { key: 'drift', label: 'total drift' },
  ]);
  const missionPanel = wing
    ? new Panel(right, 'SOLAR WING', [
        { key: 'panels', label: 'panels on', big: true },
        { key: 'next', label: 'next' },
        { key: 'slot', label: 'slot' },
        { key: 'time', label: 'time' },
        { key: 'score', label: 'score' },
      ])
    : null;
  const armPanel = new Panel(right, 'ARM', [
    { key: 'grapple', label: 'grapple', big: true },
    { key: 'approach', label: 'pin' },
    { key: 'tool', label: 'tool error' },
  ]);
  const perf = document.getElementById('perf')!;
  const toast = new Toast(document.getElementById('toast')!);
  const help = new Help(document.getElementById('help')!, HELP);
  const endCard = new EndCard(document.getElementById('endcard')!);

  // ---- Actions
  let reference: Momentum;
  let paused = false;
  let xray = false;
  let showFrames = false;
  // Level 1 events are noticed by comparing with the last frame.
  let lastNext = 0;
  let lastPhase: WingPhase = 'assembling';
  let lastState: MissionState = 'running';

  /** The level is over (complete or failed): the arm no longer takes orders. */
  const runOver = () => !!wing && mission.state !== 'running';

  const reset = () => {
    session.reset();
    reference = measureMomentum(mj, model, data);
    const b = servicer.bus;
    const q = data.xquat;
    const p = data.xpos;
    busGhost.position.set(p[3 * b], p[3 * b + 1], p[3 * b + 2]);
    busGhost.quaternion.set(q[4 * b + 1], q[4 * b + 2], q[4 * b + 3], q[4 * b]);
    endCard.hide();
    lastNext = 0;
    lastPhase = 'assembling';
    lastState = 'running';
  };

  /** Why a capture didn't start, in the player's terms. */
  const notReady = (a: Approach): string => {
    const e = CAPTURE_ENVELOPE;
    const what = wing ? `${capitalize(targetLabel(a.target))}: ` : '';
    if (a.distance > e.distance) return `${what}too far, ${fixed(a.distance * 100, 1)} cm (capture within ${e.distance * 100} cm)`;
    if (a.angleDeg > e.angleDeg) return `${what}not lined up, ${fixed(a.angleDeg, 1)}° off the pin's axis (within ${e.angleDeg}°)`;
    if (a.speed > e.speed) return `${what}closing too fast, ${fixed(a.speed * 100, 1)} cm/s (under ${e.speed * 100} cm/s)`;
    return `${what}turning too fast relative to the pin, ${fixed(a.rateDeg, 1)}°/s (under ${e.rateDeg}°/s)`;
  };

  const grab = () => {
    if (runOver()) return;
    if (session.stowed) {
      toast.say('The arm is stowed for the deploy.');
      return;
    }
    const result = session.grab();
    if (result === 'drawing') toast.say(`Captured ${targetLabel(grapple.active)}. Drawing the pin into the seat…`, 'good');
    else if (result === 'released') toast.say('Released.');
    else if (result === 'busy') toast.say(wing?.phase === 'seating' ? 'The latch has it: drawing the panel in.' : 'Still drawing in.');
    else {
      const a = grapple.approach(data);
      toast.say(a ? notReady(a) : 'Nothing to grab.', 'warn');
    }
  };
  const togglePause = () => {
    paused = !paused;
    controls.setActive('pause', paused);
  };
  const toggleToolCam = () => {
    toolCam.enabled = !toolCam.enabled;
    toolCamFrame.hidden = !toolCam.enabled;
    controls.setActive('cam', toolCam.enabled);
  };
  const toggleHold = () => {
    session.attitude.enabled = !session.attitude.enabled;
    controls.setActive('hold', session.attitude.enabled);
    toast.say(
      session.attitude.enabled
        ? "Attitude hold on: the wheels take the arm's push-back and bring the bus home."
        : 'Attitude hold off: nothing stops the bus turning when the arm moves.',
      session.attitude.enabled ? 'good' : 'warn',
    );
  };
  const toggleXray = () => {
    xray = !xray;
    for (const mesh of busMeshes) {
      mesh.material.transparent = xray;
      mesh.material.opacity = xray ? 0.16 : 1;
      mesh.material.depthWrite = !xray;
      mesh.material.needsUpdate = true;
    }
    controls.setActive('xray', xray);
  };
  const toggleGizmo = () => {
    const mode = target.cycleMode();
    controls.setActive('gizmo', mode !== 'off');
    toast.say(mode === 'translate' ? 'Drag the arrows to move the target.' : mode === 'rotate' ? 'Drag the rings to turn the target.' : 'Drag handles hidden.', 'normal', 2500);
  };
  const toggleOrbit = () => {
    session.setOrbit(!session.orbit.enabled);
    reset();
    controls.setActive('orbit', session.orbit.enabled);
    toast.say(
      session.orbit.enabled
        ? 'Orbit, 400 km up. Earth’s pull differs slightly across the spacecraft: loose parts drift apart, long ones twist toward Earth, and Earth goes round once an orbit. Z for zero-g.'
        : 'Zero-g: no orbit. Nothing moves that you don’t push. Z for orbit.',
      'normal',
      9000,
    );
  };
  const toggleMode = () => {
    if (!wing) return;
    mission.mode = mission.mode === 'mission' ? 'sandbox' : 'mission';
    reset();
    controls.setActive('sandbox', mission.mode === 'sandbox');
    toast.say(
      mission.mode === 'sandbox'
        ? 'Sandbox: nothing fails and nothing is scored. M for a real mission.'
        : 'Mission: keep the bus within 10° and don’t ram anything. Scored on time, steadiness and energy.',
      'normal',
      6000,
    );
  };

  const controls = new Controls(document.getElementById('controls')!, [
    { id: 'grab', label: 'Grab', title: 'Capture the pin, or let go (G)', onClick: grab },
    { id: 'hold', label: 'Hold', title: 'Reaction-wheel attitude hold on or off (H)', onClick: toggleHold },
    { id: 'cam', label: 'Tool cam', title: 'End-effector camera (C)', onClick: toggleToolCam },
    { id: 'xray', label: 'X-ray', title: 'See through the bus to the reaction wheels (X)', onClick: toggleXray },
    { id: 'orbit', label: 'Orbit', title: 'Zero-g, or a 400 km orbit: differential gravity and gravity-gradient torque. Restarts (Z)', onClick: toggleOrbit },
    { id: 'gizmo', label: 'Handles', title: 'Drag handles on the target: move, turn, or hidden (T)', onClick: toggleGizmo },
    ...(TRAINING ? DEMOS.map((demo) => ({ id: demo.id, label: demo.label, title: demo.summary, onClick: () => session.play(demo.id) })) : []),
    ...(wing ? [{ id: 'sandbox', label: 'Sandbox', title: 'Sandbox: no fail conditions, unscored. Restarts the level (M)', onClick: toggleMode }] : []),
    { id: 'pause', label: 'Pause', title: 'Pause or resume (Space)', onClick: togglePause },
    { id: 'reset', label: TRAINING ? 'Reset' : 'Restart', title: 'Back to the start (R)', onClick: reset },
    { id: 'help', label: '?', title: 'Controls (?)', onClick: () => help.toggle() },
  ]);
  controls.setActive('cam', true);
  controls.setActive('hold', true);

  reset();
  toast.say(
    TRAINING
      ? 'Fly the tool to the pin on the floating box until the line turns green, then press G.  ? for controls.'
      : 'Latch the four drifting panels onto the wing, in order. Fly the tool down onto panel 1’s pin and press G, then slide its bottom edge onto the glowing slot.  ? for controls.',
    'normal',
    14000,
  );

  /** How the run went, over the scene. */
  const showEnd = () => {
    if (!wing) return;
    const st = mission.stats;
    const complete = mission.state === 'complete';
    const scored = mission.mode === 'mission';
    endCard.show({
      title: complete ? 'WING DEPLOYED' : 'MISSION FAILED',
      tone: complete ? 'good' : 'alarm',
      summary: complete ? `All ${wing.count} panels latched, and the wing swung out.` : `${mission.failure}.`,
      rows: [
        ['time', clock(st.time)],
        ['panels on', `${wing.next} of ${wing.count}`],
        ['attitude error, rms · peak', `${fixed(st.rmsAttitudeDeg, 2)}° · ${fixed(st.peakAttitudeDeg, 1)}°`],
        ['actuator energy', `${Math.round(st.energy).toLocaleString('en-US')} J`],
        ['fullest wheel', `${Math.round(st.peakWheel * 100)}%`],
        ['hardest contact', st.hardestContact > 0.5 ? `${Math.round(st.hardestContact)} N` : 'none'],
        ['physics', session.orbit.enabled ? '400 km orbit' : 'zero-g'],
      ],
      score: !scored ? { label: 'SANDBOX', value: 'unscored' } : complete ? { label: 'SCORE', value: mission.score().toLocaleString('en-US') } : { label: 'SCORE', value: '—' },
      foot: 'R to fly again · M for mission or sandbox · click outside to look around',
    });
  };

  window.addEventListener('keydown', (event) => {
    if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
    const demo = TRAINING ? DEMOS[Number(event.key) - 1] : undefined;
    if (event.key === '?') help.toggle();
    else if (event.key === 'Escape' && help.open) help.toggle(false);
    else if (event.key === 'Escape' && endCard.open) endCard.hide();
    else if (demo) session.play(demo.id);
    else if (event.code === 'KeyG') grab();
    else if (event.code === 'KeyH') toggleHold();
    else if (event.code === 'KeyX') toggleXray();
    else if (event.code === 'KeyC') toggleToolCam();
    else if (event.code === 'KeyT') toggleGizmo();
    else if (event.code === 'KeyM' && wing) toggleMode();
    else if (event.code === 'KeyZ') toggleOrbit();
    else if (event.code === 'Space') togglePause();
    else if (event.code === 'KeyR') reset();
    else if (event.code === 'KeyB') busGhost.visible = !busGhost.visible;
    else if (event.code === 'KeyF') bodies.showFrames = showFrames = !showFrames;
    else return;
    event.preventDefault();
  });

  // Debug handle for poking at the sim from the console.
  Object.assign(window, { sim: { mj, model, data, session, view, measure: () => measureMomentum(mj, model, data) } });

  // ---- Loop
  const focus = new THREE.Vector3();
  const basis = new THREE.Matrix4();
  let carry = 0;
  let last = performance.now();
  let physicsMs = 0;
  let realtime = 1;
  let lastHud = 0;

  /** Turns held keys into a jog: translation along the camera's axes, rotation about the tool's. */
  const updateJog = () => {
    if (runOver()) {
      session.jog = { linear: [0, 0, 0], angular: [0, 0, 0] };
      return;
    }
    const fine = keys.fine;
    const [right, up, forward] = keys.move;
    const e = basis.extractRotation(view.camera.matrixWorld).elements; // columns: right, up, back
    let linear: V3 = vadd(vadd(vscale([e[0], e[1], e[2]], right), vscale([e[4], e[5], e[6]], up)), vscale([-e[8], -e[9], -e[10]], forward));
    const n = vnorm(linear);
    if (n > 1) linear = vscale(linear, 1 / n);
    session.jog = {
      linear: vscale(linear, fine ? MOVE_SPEED.fine : MOVE_SPEED.normal),
      angular: vscale(keys.turn, fine ? TURN_SPEED.fine : TURN_SPEED.normal),
    };
    if ((keys.active || target.dragged) && session.script) session.cancelScript();
    if (target.dragged && session.armFree) session.target = target.dragged;
  };

  /** Level 1: toasts for latches and the deploy, and the end card when the run is over. */
  const noticeEvents = () => {
    if (!wing) return;
    if (wing.next > lastNext) {
      const done = wing.order[wing.next - 1].label;
      toast.say(
        wing.next < wing.count
          ? `${capitalize(done)} latched: ${wing.next} of ${wing.count}. Next, ${wing.order[wing.next].label}.`
          : `All ${wing.count} panels on. The arm stows itself, then the wing deploys.`,
        'good',
        7000,
      );
    }
    lastNext = wing.next;
    if (wing.phase !== lastPhase) {
      if (wing.phase === 'seating') toast.say('Lined up: the latch is drawing the panel in…', 'good');
      else if (wing.phase === 'deploying') toast.say('Arm stowed. Deploying the wing…', 'good', 8000);
      lastPhase = wing.phase;
    }
    if (mission.state !== lastState) {
      lastState = mission.state;
      if (mission.state !== 'running') showEnd();
    }
  };

  /** The mission panel's "next" line: what the player should be doing now. */
  const nextStep = (): [string, Tone] => {
    if (!wing) return ['', 'normal'];
    if (mission.state === 'failed') return ['—', 'muted'];
    if (wing.phase === 'seating') return ['latching', 'good'];
    if (wing.phase === 'stowing') return ['stowing arm', 'normal'];
    if (wing.phase === 'deploying') return [`deploying ${Math.round(wing.deployProgress(data.time) * 100)}%`, 'normal'];
    if (wing.phase === 'deployed') return ['done', 'good'];
    if (grapple.state === 'drawing') return ['drawing in', 'good'];
    if (grapple.state === 'latched') return wing.holdingNext() ? ['to the slot', 'warn'] : ['let go (G)', 'warn'];
    return [`grab ${wing.order[wing.next].label}`, 'normal'];
  };

  const updateHud = (momentum: Momentum, approach: Approach | null, toolPos: V3) => {
    const att = session.attitude;
    const wheels = att.wheels;
    mast.clock.textContent = missionTime(data.time);
    const physics = session.orbit.enabled ? ' · ORBIT' : '';
    mast.sub.textContent = paused
      ? 'PAUSED'
      : TRAINING
        ? session.script
          ? `DEMO · ${session.script.label.toUpperCase()}${physics}`
          : `TRAINING · FLOATING BOX${physics}`
        : `LEVEL 1 · ${mission.mode === 'mission' ? 'MISSION' : 'SANDBOX'}${physics}`;

    const error = vnorm(att.error(data)) * DEG;
    attitudePanel.setBadge(att.enabled ? 'HOLD' : 'FREE', att.enabled ? 'good' : 'warn');
    attitudePanel.set('error', `${fixed(error, 2)}°`, error > 10 ? 'alarm' : error > 3 ? 'warn' : 'normal');
    attitudePanel.set('rate', `${fixed(servicer.busRate(data) * DEG, 2)} °/s`);
    const limited = wheels.some((w) => w.speedLimited) ? 'SPEED LIMIT' : wheels.some((w) => w.torqueLimited) ? 'TORQUE LIMIT' : '';
    attitudePanel.setBars(
      'wheels',
      wheels.map((w) => w.speed / DEFAULT_ATTITUDE.maxSpeed),
      limited || `${Math.round(Math.max(...wheels.map((w) => w.fill)) * 100)}%`,
    );

    const lArm = subtreeAngularMomentum(model, data, servicer.armRoot);
    let lWheels: Vec3 = [0, 0, 0];
    for (const wheel of servicer.wheelBodies) lWheels = add(lWheels, subtreeAngularMomentum(model, data, wheel));
    const lBus = sub(sub(momentum.angular, lArm), lWheels);
    // Zero-g: total angular momentum is conserved. In orbit it changes, but only by what the orbital
    // terms add, so the check becomes a balance: the change, less theirs, should still be nothing.
    const inOrbit = session.orbit.enabled;
    const fromOrbit: Vec3 = inOrbit ? session.orbit.impulse().angular : [0, 0, 0];
    const drift = norm(sub(sub(momentum.angular, reference.angular), fromOrbit));
    momentumPanel.set('arm', fixed(norm(lArm), 3));
    momentumPanel.set('bus', fixed(norm(lBus), 3));
    momentumPanel.set('wheels', fixed(norm(lWheels), 3));
    momentumPanel.set('orbit', inOrbit ? fixed(norm(fromOrbit), 4) : '—', inOrbit ? 'normal' : 'muted');
    momentumPanel.setLabel('drift', inOrbit ? 'unaccounted' : 'total drift');
    momentumPanel.set('drift', sci(drift), drift < 1e-5 ? 'muted' : 'warn');
    momentumPanel.setBadge(inOrbit ? 'BALANCED' : 'CONSERVED', drift < 1e-5 ? 'muted' : 'warn');

    if (missionPanel && wing) {
      const st = mission.stats;
      const countdown = mission.mode === 'mission' ? mission.abortCountdown : null;
      const [badge, badgeTone]: [string, Tone] =
        mission.state === 'complete'
          ? ['COMPLETE', 'good']
          : mission.state === 'failed'
            ? ['FAILED', 'alarm']
            : countdown !== null
              ? [`ABORT ${fixed(countdown, 1)} S`, 'alarm']
              : mission.mode === 'mission'
                ? ['MISSION', 'good']
                : ['SANDBOX', 'muted'];
      missionPanel.setBadge(badge, badgeTone);
      missionPanel.set('panels', `${wing.next} of ${wing.count}`, wing.next === wing.count ? 'good' : 'normal');
      missionPanel.set('next', ...nextStep());
      const a = wing.alignment(data);
      missionPanel.set('slot', a ? `${fixed(a.distance * 100, 1)} cm · ${fixed(a.angleDeg, 0)}°` : '—', wing.phase === 'seating' || a?.ready ? 'good' : a ? 'warn' : 'muted');
      missionPanel.set('time', clock(st.time));
      const scored = mission.mode === 'mission' && mission.state !== 'failed';
      missionPanel.set('score', scored ? mission.score().toLocaleString('en-US') : mission.mode === 'mission' ? '—' : 'unscored', scored ? 'normal' : 'muted');
    }

    armPanel.setBadge(
      session.stowed
        ? 'STOWED'
        : session.script
          ? `${Math.round(session.script.run.progress(data.time) * 100)}%`
          : grapple.state === 'drawing' || wing?.phase === 'seating'
            ? 'AUTO'
            : 'TELEOP',
      'muted',
    );
    if (grapple.state === 'latched') armPanel.set('grapple', 'LATCHED', 'good');
    else if (grapple.state === 'drawing') armPanel.set('grapple', 'DRAWING IN', 'good');
    else armPanel.set('grapple', approach?.ready ? 'READY' : 'OPEN', approach?.ready ? 'good' : 'normal');
    const held = grapple.state !== 'open' ? targetLabel(grapple.active) : '';
    const near = approach ? `${fixed(approach.distance * 100, approach.distance < 0.1 ? 1 : 0)} cm · ${fixed(approach.angleDeg, 0)}°` : '—';
    armPanel.set('approach', held ? `holding ${held}` : wing && approach ? `${targetLabel(approach.target)} · ${near}` : near, approach?.ready ? 'good' : 'normal');
    const toolQuat = mat3ToQuat(data.site_xmat, 9 * servicer.toolSite);
    armPanel.set(
      'tool',
      session.script || session.stowed ? '—' : `${fixed(vnorm(vsub(session.target.pos, toolPos)) * 1000, 0)} mm · ${fixed(qangle(session.target.quat, toolQuat) * DEG, 1)}°`,
    );

    perf.textContent = `${Math.round(1 / dt)} Hz · ${fixed(paused ? 0 : realtime, 2)}× real time · ${fixed(physicsMs, 1)} ms/frame`;
    for (const demo of TRAINING ? DEMOS : []) controls.setActive(demo.id, session.script?.id === demo.id);
    controls.setActive('grab', grapple.state !== 'open');
  };

  /** Level 1's guides: the next slot's ghost, the line from the held panel's edge to it, panel tags. */
  const updateGuides = () => {
    labels.begin();
    if (wing && slotGhost) {
      const a = wing.alignment(data);
      const seating = wing.phase === 'seating';
      const slotLevel: SlotLevel = seating || a?.ready ? 'ready' : a && a.distance < 0.3 ? 'near' : 'waiting';
      slotGhost.update(wing.slotPose(data)?.panel ?? null, slotLevel, performance.now() / 1000);
      const points = wing.holdingNext() ? wing.slotPoints(data) : null;
      const lineLevel: ApproachLevel | null = !points || !a ? null : seating || a.ready ? 'ready' : a.distance < 0.15 ? 'near' : 'far';
      slotLine.update(points?.edge ?? [0, 0, 0], points?.slot ?? [0, 0, 0], lineLevel);
      wing.order.forEach((o, k) => {
        const held = grapple.state !== 'open' && grapple.active === o.target;
        if (k < wing.next || held) return;
        const pin = readV3(data.site_xpos, 3 * grapple.targets[o.target].fixture);
        const next = k === wing.next && wing.phase === 'assembling';
        labels.show(o.label, next ? `${o.label} · next` : o.label, pin, next ? 'warn' : 'normal');
      });
    }
    labels.end();
  };

  const frame = (now: number) => {
    const elapsed = Math.min((now - last) / 1000, 0.25);
    last = now;

    updateJog();
    if (!paused) {
      const plan = planSteps(carry, elapsed, dt, MAX_STEPS_PER_FRAME);
      carry = plan.carry;
      const t0 = performance.now();
      for (let i = 0; i < plan.steps; i++) session.step();
      physicsMs += (performance.now() - t0 - physicsMs) * 0.1;
      if (elapsed > 0) realtime += ((plan.steps * dt) / elapsed - realtime) * 0.05;
    }
    noticeEvents();

    // Fresh positions and velocities for rendering and readouts.
    const momentum = measureMomentum(mj, model, data);
    bodies.sync(data);
    target.show(session.target);
    const toolPos = readV3(data.site_xpos, 3 * servicer.toolSite);
    const approach = grapple.state === 'open' && !session.stowed ? grapple.approach(data) : null;
    const approachLevel: ApproachLevel | null = !approach ? null : approach.ready ? 'ready' : approach.distance < 0.15 ? 'near' : 'far';
    approachLine.update(
      toolPos,
      approach ? readV3(data.site_xpos, 3 * grapple.targets[approach.target].fixture) : toolPos,
      grapple.state === 'drawing' ? 'ready' : approachLevel,
    );

    // Wheels glow as they spin up toward their speed limit (visible in x-ray).
    session.attitude.wheels.forEach((w, i) => {
      for (const mesh of wheelMeshes[i]) mesh.material.emissive.setRGB(0, 0, 0).lerp(w.fill < 0.7 ? wheelBusy : wheelFull, Math.min(1, w.fill / 0.7));
    });

    // Follow the system's centre of mass: with no external forces it never accelerates (in orbit,
    // it rides the chief's orbit), so the camera is an inertial observer and the bus's own motion
    // stays visible.
    const com = data.subtree_com;
    const o = SCENE.viewOffset;
    view.sky.setTime(data.time, session.orbit.enabled ? session.orbit.R : null);
    view.follow(focus.set(com[0] + o[0], com[1] + o[1], com[2] + o[2]));
    view.render();
    updateGuides();
    if (toolCam.enabled) {
      toolCam.update();
      view.renderInset(toolCam.camera, toolCamFrame);
    }

    if (now - lastHud > 100) {
      lastHud = now;
      updateHud(momentum, approach, toolPos);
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
  status.textContent = `Couldn't start the simulator: ${error instanceof Error ? error.message : String(error)}`;
  status.classList.add('error');
});
