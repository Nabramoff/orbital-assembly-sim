import './style.css';
import * as THREE from 'three';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import { loadModel, loadMujoco } from './sim/mujoco';
import { modelFiles } from './sim/models';
import { add, measureMomentum, norm, sub, subtreeAngularMomentum, type Momentum, type Vec3 } from './sim/momentum';
import { planSteps } from './sim/loop';
import { Session } from './sim/session';
import { CAPTURE_ENVELOPE, type Approach } from './sim/grapple';
import { DEMOS } from './sim/demos';
import { mat3ToQuat, qangle, readV3, vadd, vnorm, vscale, vsub, type V3 } from './math';
import { DEFAULT_PROFILE } from './control/profile';
import { DEFAULT_ATTITUDE } from './control/attitude';
import { createView, mainCameraOnly } from './render/view';
import { hardwareMaterials } from './render/materials';
import { BodyMirror } from './render/bodies';
import { boxGhost } from './render/ghost';
import { TargetGhost } from './render/target';
import { ToolCam } from './render/toolCam';
import { ApproachLine } from './render/approachLine';
import { Controls } from './ui/controls';
import { KeyboardJog } from './ui/teleop';
import { Help, Panel, Toast, fixed, missionTime, sci } from './ui/panels';

/** At 1 kHz this is 50 ms of simulated time per frame; below ~20 fps the sim runs in slow motion. */
const MAX_STEPS_PER_FRAME = 50;
/** Offset from the system's centre of mass to the point the camera orbits: the arm's workspace. */
const VIEW_OFFSET: V3 = [0.45, 0.1, 0.1];
/** Jog speeds: normal and with Shift held (the motion profile caps the arm at the same speed). */
const MOVE_SPEED = { normal: DEFAULT_PROFILE.speed, fine: DEFAULT_PROFILE.speed / 4 }; // m/s
const TURN_SPEED = { normal: (20 * Math.PI) / 180, fine: (5 * Math.PI) / 180 }; // rad/s
const DEG = 180 / Math.PI;

const HELP = [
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
      ['1  2', 'demo moves: sweep, loop'],
      ['X', 'x-ray: see the reaction wheels'],
      ['C', 'tool camera'],
      ['B · F', 'start-attitude outline · axes'],
    ],
  },
  {
    title: 'SIM',
    keys: [
      ['Space', 'pause'],
      ['R', 'reset'],
      ['drag · scroll', 'orbit the camera · zoom'],
    ],
  },
] as const;

async function main(): Promise<void> {
  const status = document.getElementById('status')!;
  const mj = await loadMujoco(wasmUrl);
  const model = loadModel(mj, modelFiles, 'scene.xml');
  const data = new mj.MjData(model);
  const dt: number = model.opt.timestep;
  const session = new Session(mj, model, data);
  const { servicer, grapple } = session;
  const fixtureSite = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE.value, 'grapple');

  // ---- Scene
  const view = createView(document.getElementById('app')!, {
    cameraPosition: [3.6, -3.9, 2.4],
    sky: {
      // A 400 km, ISS-like orbit, starting over the Gulf of Mexico. The sun sits 18° above the local
      // horizon, off to the camera's left, so the hardware is side-lit with long shadows and the
      // day/night line shows near the far horizon.
      altitudeKm: 400,
      inclinationDeg: 51.6,
      startLatDeg: 25,
      startLonDeg: -85,
      sunDirection: new THREE.Vector3(-0.36, -0.88, 0.31),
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

  // ---- HUD
  const mast = {
    clock: document.getElementById('clock')!,
    sub: document.getElementById('subtitle')!,
  };
  const left = document.getElementById('hud-left')!;
  const attitudePanel = new Panel(left, 'ATTITUDE', [
    { key: 'error', label: 'error', big: true },
    { key: 'rate', label: 'rate' },
    { key: 'wheels', label: 'wheels', bars: ['X', 'Y', 'Z'] },
  ]);
  const momentumPanel = new Panel(left, 'MOMENTUM  N·m·s', [
    { key: 'arm', label: 'arm' },
    { key: 'bus', label: 'bus' },
    { key: 'wheels', label: 'wheels' },
    { key: 'drift', label: 'total drift' },
  ]);
  const armPanel = new Panel(document.getElementById('hud-right')!, 'ARM', [
    { key: 'grapple', label: 'grapple', big: true },
    { key: 'approach', label: 'approach' },
    { key: 'tool', label: 'tool error' },
  ]);
  const perf = document.getElementById('perf')!;
  const toast = new Toast(document.getElementById('toast')!);
  const help = new Help(document.getElementById('help')!, HELP as unknown as { title: string; keys: [string, string][] }[]);

  // ---- Actions
  let reference: Momentum;
  let paused = false;
  let xray = false;
  let showFrames = false;

  const reset = () => {
    session.reset();
    reference = measureMomentum(mj, model, data);
    const b = servicer.bus;
    const q = data.xquat;
    const p = data.xpos;
    busGhost.position.set(p[3 * b], p[3 * b + 1], p[3 * b + 2]);
    busGhost.quaternion.set(q[4 * b + 1], q[4 * b + 2], q[4 * b + 3], q[4 * b]);
  };

  /** Why a capture didn't start, in the player's terms. */
  const notReady = (a: Approach): string => {
    const e = CAPTURE_ENVELOPE;
    if (a.distance > e.distance) return `Too far: ${fixed(a.distance * 100, 1)} cm (capture within ${e.distance * 100} cm)`;
    if (a.angleDeg > e.angleDeg) return `Not lined up: ${fixed(a.angleDeg, 1)}° off the pin's axis (within ${e.angleDeg}°)`;
    if (a.speed > e.speed) return `Closing too fast: ${fixed(a.speed * 100, 1)} cm/s (under ${e.speed * 100} cm/s)`;
    return `Turning too fast relative to the pin: ${fixed(a.rateDeg, 1)}°/s (under ${e.rateDeg}°/s)`;
  };

  const grab = () => {
    const result = session.grab();
    if (result === 'drawing') toast.say('Captured. Drawing the pin into the seat…', 'good');
    else if (result === 'released') toast.say('Released.');
    else if (result === 'busy') toast.say('Still drawing in.');
    else toast.say(notReady(grapple.approach(data)), 'warn');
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

  const controls = new Controls(document.getElementById('controls')!, [
    { id: 'grab', label: 'Grab', title: 'Capture the pin, or let go (G)', onClick: grab },
    { id: 'hold', label: 'Hold', title: 'Reaction-wheel attitude hold on or off (H)', onClick: toggleHold },
    { id: 'cam', label: 'Tool cam', title: 'End-effector camera (C)', onClick: toggleToolCam },
    { id: 'xray', label: 'X-ray', title: 'See through the bus to the reaction wheels (X)', onClick: toggleXray },
    { id: 'gizmo', label: 'Handles', title: 'Drag handles on the target: move, turn, or hidden (T)', onClick: toggleGizmo },
    ...DEMOS.map((demo) => ({ id: demo.id, label: demo.label, title: demo.summary, onClick: () => session.play(demo.id) })),
    { id: 'pause', label: 'Pause', title: 'Pause or resume (Space)', onClick: togglePause },
    { id: 'reset', label: 'Reset', title: 'Back to the start (R)', onClick: reset },
    { id: 'help', label: '?', title: 'Controls (?)', onClick: () => help.toggle() },
  ]);
  controls.setActive('cam', true);
  controls.setActive('hold', true);

  reset();
  toast.say('Fly the tool to the pin on the floating box until the line turns green, then press G.  ? for controls.', 'normal', 12000);

  window.addEventListener('keydown', (event) => {
    if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
    const demo = DEMOS[Number(event.key) - 1];
    if (event.key === '?') help.toggle();
    else if (event.key === 'Escape' && help.open) help.toggle(false);
    else if (demo) session.play(demo.id);
    else if (event.code === 'KeyG') grab();
    else if (event.code === 'KeyH') toggleHold();
    else if (event.code === 'KeyX') toggleXray();
    else if (event.code === 'KeyC') toggleToolCam();
    else if (event.code === 'KeyT') toggleGizmo();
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
    if (target.dragged) session.target = target.dragged;
  };

  const updateHud = (momentum: Momentum, approach: Approach | null, toolPos: V3) => {
    const att = session.attitude;
    const wheels = att.wheels;
    mast.clock.textContent = missionTime(data.time);
    mast.sub.textContent = paused ? 'PAUSED' : session.script ? `DEMO · ${session.script.demo.label.toUpperCase()}` : 'M5 · VISUAL PASS';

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
    const drift = norm(sub(momentum.angular, reference.angular));
    momentumPanel.set('arm', fixed(norm(lArm), 3));
    momentumPanel.set('bus', fixed(norm(lBus), 3));
    momentumPanel.set('wheels', fixed(norm(lWheels), 3));
    momentumPanel.set('drift', sci(drift), drift < 1e-5 ? 'muted' : 'warn');
    momentumPanel.setBadge('CONSERVED', drift < 1e-5 ? 'muted' : 'warn');

    armPanel.setBadge(session.script ? `${Math.round(session.script.run.progress(data.time) * 100)}%` : grapple.state === 'drawing' ? 'AUTO' : 'TELEOP', 'muted');
    if (grapple.state === 'latched') armPanel.set('grapple', 'LATCHED', 'good');
    else if (grapple.state === 'drawing') armPanel.set('grapple', 'DRAWING IN', 'good');
    else armPanel.set('grapple', approach!.ready ? 'READY' : 'OPEN', approach!.ready ? 'good' : 'normal');
    armPanel.set('approach', approach ? `${fixed(approach.distance * 100, 1)} cm · ${fixed(approach.angleDeg, 0)}°` : '—', approach?.ready ? 'good' : 'normal');
    const toolQuat = mat3ToQuat(data.site_xmat, 9 * servicer.toolSite);
    armPanel.set(
      'tool',
      session.script ? '—' : `${fixed(vnorm(vsub(session.target.pos, toolPos)) * 1000, 0)} mm · ${fixed(qangle(session.target.quat, toolQuat) * DEG, 1)}°`,
    );

    perf.textContent = `${Math.round(1 / dt)} Hz · ${fixed(paused ? 0 : realtime, 2)}× real time · ${fixed(physicsMs, 1)} ms/frame`;
    for (const demo of DEMOS) controls.setActive(demo.id, session.script?.demo.id === demo.id);
    controls.setActive('grab', grapple.state !== 'open');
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

    // Fresh positions and velocities for rendering and readouts.
    const momentum = measureMomentum(mj, model, data);
    bodies.sync(data);
    target.show(session.target);
    const toolPos = readV3(data.site_xpos, 3 * servicer.toolSite);
    const approach = grapple.state === 'open' ? grapple.approach(data) : null;
    approachLine.update(
      toolPos,
      readV3(data.site_xpos, 3 * fixtureSite),
      grapple.state === 'latched' ? null : grapple.state === 'drawing' || approach?.ready ? 'ready' : approach!.distance < 0.15 ? 'near' : 'far',
    );

    // Wheels glow as they spin up toward their speed limit (visible in x-ray).
    session.attitude.wheels.forEach((w, i) => {
      for (const mesh of wheelMeshes[i]) mesh.material.emissive.setRGB(0, 0, 0).lerp(w.fill < 0.7 ? wheelBusy : wheelFull, Math.min(1, w.fill / 0.7));
    });

    // Follow the system's centre of mass: with no external forces it never accelerates, so the
    // camera is an inertial observer and the bus's own motion stays visible.
    const com = data.subtree_com;
    view.follow(focus.set(com[0] + VIEW_OFFSET[0], com[1] + VIEW_OFFSET[1], com[2] + VIEW_OFFSET[2]));
    view.sky.setTime(data.time);
    view.render();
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
