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
import { createView, mainCameraOnly } from './render/view';
import { BodyMirror } from './render/bodies';
import { boxGhost } from './render/ghost';
import { TargetGhost } from './render/target';
import { ToolCam } from './render/toolCam';
import { ApproachLine } from './render/approachLine';
import { Hud, fixed, missionTime, sci } from './ui/hud';
import { Controls } from './ui/controls';
import { KeyboardJog } from './ui/teleop';
import { DEFAULT_PROFILE } from './control/profile';
import { DEFAULT_ATTITUDE } from './control/attitude';

/** At 1 kHz this is 50 ms of simulated time per frame; below ~20 fps the sim runs in slow motion. */
const MAX_STEPS_PER_FRAME = 50;
/** Offset from the system's centre of mass to the point the camera orbits: the arm's workspace. */
const VIEW_OFFSET: V3 = [0.45, 0.1, 0.1];
/** Jog speeds: normal and with Shift held. */
const MOVE_SPEED = { normal: DEFAULT_PROFILE.speed, fine: DEFAULT_PROFILE.speed / 4 }; // m/s
const TURN_SPEED = { normal: (20 * Math.PI) / 180, fine: (5 * Math.PI) / 180 }; // rad/s

async function main(): Promise<void> {
  const status = document.getElementById('status')!;
  const mj = await loadMujoco(wasmUrl);
  const model = loadModel(mj, modelFiles, 'scene.xml');
  const data = new mj.MjData(model);
  const dt: number = model.opt.timestep;
  const session = new Session(mj, model, data);
  const { servicer, grapple } = session;
  const fixtureSite = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE.value, 'grapple');

  const view = createView(document.getElementById('app')!, { cameraPosition: [3.6, -3.9, 2.4] });
  const bodies = new BodyMirror(mj, model, { frames: { bus: 0.9, link7: 0.22 } });
  view.scene.add(bodies.root);
  for (const name of ['bus', 'link7']) bodies.group(name).children.filter((c) => c.type === 'LineSegments').forEach(mainCameraOnly);
  const busGhost = boxGhost(servicer.busHalfSize);
  view.scene.add(busGhost);
  mainCameraOnly(busGhost);
  const target = new TargetGhost(view.camera, view.renderer.domElement, view.scene, view.controls);
  const toolCam = new ToolCam(bodies.group('link7'));
  const toolCamFrame = document.getElementById('toolcam')!;
  const approachLine = new ApproachLine();
  view.scene.add(approachLine.line);
  const keys = new KeyboardJog(window);

  const hud = new Hud(
    document.getElementById('hud')!,
    'ORBITAL ASSEMBLY',
    [
      { key: 'clock', label: 'CLOCK' },
      { key: 'rate', label: 'PHYSICS' },
      { key: 'hold', label: 'ATTITUDE HOLD' },
      { key: 'att', label: 'ATT ERROR' },
      { key: 'spin', label: 'BUS RATE' },
      { key: 'wheels', label: 'WHEEL SPEED', bars: ['X', 'Y', 'Z'] },
      { key: 'tool', label: 'TOOL ERROR' },
      { key: 'grapple', label: 'GRAPPLE' },
      { key: 'Larm', label: 'L ARM  N·m·s' },
      { key: 'Lbus', label: 'L BUS  N·m·s' },
      { key: 'Lwheels', label: 'L WHEELS  N·m·s' },
      { key: 'dL', label: 'ΔL TOTAL  N·m·s' },
      { key: 'mode', label: 'ARM' },
    ],
    'WASD QE move · IJKL UO turn · SHIFT fine · G grab · H hold\ndrag the ghost · T move/turn · C tool cam · X x-ray · 1 2 demos · SPACE pause · R reset',
  );

  let reference: Momentum;
  let paused = false;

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
    if (result === 'drawing') hud.say('Captured. Drawing the pin into the seat…', 'good');
    else if (result === 'released') hud.say('Released.', 'info');
    else if (result === 'busy') hud.say('Still drawing in.', 'info');
    else hud.say(notReady(grapple.approach(data)), 'warn');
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
    hud.say(
      session.attitude.enabled
        ? 'Attitude hold on: the wheels take the arm\'s push-back and bring the bus home.'
        : 'Attitude hold off: nothing stops the bus turning when the arm moves.',
      session.attitude.enabled ? 'good' : 'warn',
    );
  };
  let xray = false;
  const busMeshes = bodies.meshes('bus');
  const wheelMeshes = servicer.wheelBodies.map((_, i) => bodies.meshes(['rw_x', 'rw_y', 'rw_z'][i]));
  const wheelIdle = new THREE.Color(0x000000);
  const wheelBusy = new THREE.Color(0xe8c27a).multiplyScalar(0.8);
  const wheelFull = new THREE.Color(0xff6a4d);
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
    const mode = target.toggleMode();
    hud.say(mode === 'rotate' ? 'Drag the rings to turn the target.' : 'Drag the arrows to move the target.', 'info', 2500);
  };

  const controls = new Controls(document.getElementById('controls')!, [
    { id: 'grab', label: 'Grab', title: 'Capture the pin, or let go (G)', onClick: grab },
    { id: 'hold', label: 'Hold', title: 'Turn reaction-wheel attitude hold on or off (H)', onClick: toggleHold },
    { id: 'cam', label: 'Tool cam', title: 'Show or hide the end-effector camera (C)', onClick: toggleToolCam },
    { id: 'xray', label: 'X-ray', title: 'See through the bus to the reaction wheels (X)', onClick: toggleXray },
    { id: 'gizmo', label: 'Move/Turn', title: 'Switch the target handles between moving and turning (T)', onClick: toggleGizmo },
    ...DEMOS.map((demo) => ({ id: demo.id, label: demo.label, title: demo.summary, onClick: () => session.play(demo.id) })),
    { id: 'pause', label: 'Pause', title: 'Pause or resume (Space)', onClick: togglePause },
    { id: 'reset', label: 'Reset', title: 'Back to the start (R)', onClick: reset },
  ]);
  controls.setActive('cam', true);
  controls.setActive('hold', true);

  reset();
  hud.say('Fly the tool to the pin on the floating box, line it up until the line turns green, then press G.', 'info', 12000);

  let showFrames = true;
  window.addEventListener('keydown', (event) => {
    if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
    const demo = DEMOS[Number(event.key) - 1];
    if (demo) session.play(demo.id);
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
  Object.assign(window, { sim: { mj, model, data, session, measure: () => measureMomentum(mj, model, data) } });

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
    const pinPos = readV3(data.site_xpos, 3 * fixtureSite);
    const approach = grapple.state === 'open' ? grapple.approach(data) : null;
    approachLine.update(
      toolPos,
      pinPos,
      grapple.state === 'latched' ? null : grapple.state === 'drawing' || approach?.ready ? 'ready' : approach!.distance < 0.15 ? 'near' : 'far',
    );

    // Wheels glow as they spin up toward their speed limit (visible in x-ray).
    session.attitude.wheels.forEach((w, i) => {
      for (const mesh of wheelMeshes[i]) {
        mesh.material.emissive.copy(wheelIdle).lerp(w.fill < 0.7 ? wheelBusy : wheelFull, Math.min(1, w.fill / 0.7));
      }
    });

    // Follow the system's centre of mass: with no external forces it never accelerates, so the
    // camera is an inertial observer and the bus's own motion stays visible.
    const com = data.subtree_com;
    view.follow(focus.set(com[0] + VIEW_OFFSET[0], com[1] + VIEW_OFFSET[1], com[2] + VIEW_OFFSET[2]));
    view.render();
    if (toolCam.enabled) {
      toolCam.update();
      view.renderInset(toolCam.camera, toolCamFrame);
    }

    if (now - lastHud > 100) {
      lastHud = now;
      const lArm = subtreeAngularMomentum(model, data, servicer.armRoot);
      let lWheels: Vec3 = [0, 0, 0];
      for (const wheel of servicer.wheelBodies) lWheels = add(lWheels, subtreeAngularMomentum(model, data, wheel));
      const lBus = sub(sub(momentum.angular, lArm), lWheels);
      const toolQuat = mat3ToQuat(data.site_xmat, 9 * servicer.toolSite);

      const att = session.attitude;
      const wheels = att.wheels;
      hud.setSubtitle(paused ? 'PAUSED' : 'M4 · ATTITUDE HOLD');
      hud.set('clock', missionTime(data.time));
      hud.set('rate', `${Math.round(1 / dt)} Hz · ${fixed(paused ? 0 : realtime, 2)}× · ${fixed(physicsMs, 2)} ms`);
      hud.set(
        'hold',
        !att.enabled
          ? 'OFF'
          : wheels.some((w) => w.speedLimited)
            ? 'ON · WHEEL AT SPEED LIMIT'
            : wheels.some((w) => w.torqueLimited)
              ? 'ON · TORQUE-LIMITED'
              : 'ON',
      );
      hud.set('att', `${fixed((vnorm(att.error(data)) * 180) / Math.PI, 2)}°`);
      hud.set('spin', `${fixed((servicer.busRate(data) * 180) / Math.PI, 2)} °/s`);
      hud.setBars(
        'wheels',
        wheels.map((w) => w.speed / DEFAULT_ATTITUDE.maxSpeed),
        `${Math.round(Math.max(...wheels.map((w) => w.fill)) * 100)}%`,
      );
      hud.set(
        'tool',
        session.script
          ? '—' // scripted moves drive the joints directly, not the tool target
          : `${fixed(vnorm(vsub(session.target.pos, toolPos)) * 1000, 0)} mm · ${fixed((qangle(session.target.quat, toolQuat) * 180) / Math.PI, 1)}°`,
      );
      hud.set(
        'grapple',
        grapple.state === 'latched'
          ? 'LATCHED'
          : grapple.state === 'drawing'
            ? 'DRAWING IN'
            : `${fixed(approach!.distance * 100, 1)} cm · ${fixed(approach!.angleDeg, 0)}° · ${approach!.ready ? 'READY' : 'OPEN'}`,
      );
      hud.set('Larm', fixed(norm(lArm), 3));
      hud.set('Lbus', fixed(norm(lBus), 3));
      hud.set('Lwheels', fixed(norm(lWheels), 3));
      hud.set('dL', sci(norm(sub(momentum.angular, reference.angular))));
      hud.set(
        'mode',
        session.script
          ? `${session.script.demo.label.toUpperCase()} ${Math.round(session.script.run.progress(data.time) * 100)}%`
          : grapple.state === 'drawing'
            ? 'AUTO'
            : 'TELEOP',
      );
      for (const demo of DEMOS) controls.setActive(demo.id, session.script?.demo.id === demo.id);
      controls.setActive('grab', grapple.state !== 'open');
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
