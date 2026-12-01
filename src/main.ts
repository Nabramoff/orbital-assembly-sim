import './style.css';
import * as THREE from 'three';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import { loadModel, loadMujoco, resetToKey } from './sim/mujoco';
import { modelFiles } from './sim/models';
import { add, measureMomentum, norm, sub, subtreeAngularMomentum, type Momentum, type Vec3 } from './sim/momentum';
import { planSteps } from './sim/loop';
import { Servicer } from './sim/servicer';
import { JointScript } from './sim/jointScript';
import { DEMOS, type Demo } from './sim/demos';
import { quatAngleDeg } from './sim/attitude';
import { createView } from './render/view';
import { BodyMirror } from './render/bodies';
import { boxGhost } from './render/ghost';
import { Hud, fixed, missionTime, sci } from './ui/hud';
import { Controls } from './ui/controls';

/** At 1 kHz this is 50 ms of simulated time per frame; below ~20 fps the sim runs in slow motion. */
const MAX_STEPS_PER_FRAME = 50;
const START_KEY = 'ready';
/** On first load, play this demo after a short pause so the coupling is visible straight away. */
const AUTOPLAY_DEMO = 'sweep';
const AUTOPLAY_AT = 1.5; // s of sim time

async function main(): Promise<void> {
  const status = document.getElementById('status')!;
  const mj = await loadMujoco(wasmUrl);
  const model = loadModel(mj, modelFiles, 'scene.xml');
  const data = new mj.MjData(model);
  const dt: number = model.opt.timestep;
  const servicer = new Servicer(mj, model);

  const view = createView(document.getElementById('app')!, { cameraPosition: [4.4, -4.8, 2.7] });
  const bodies = new BodyMirror(mj, model, { frames: ['bus'], frameLength: 0.9 });
  view.scene.add(bodies.root);
  const ghost = boxGhost(servicer.busHalfSize);
  view.scene.add(ghost);

  const hud = new Hud(
    document.getElementById('hud')!,
    'ORBITAL ASSEMBLY',
    [
      { key: 'clock', label: 'CLOCK' },
      { key: 'rate', label: 'PHYSICS' },
      { key: 'att', label: 'BUS TURNED' },
      { key: 'spin', label: 'BUS RATE' },
      { key: 'Larm', label: 'L ARM  N·m·s' },
      { key: 'Lbus', label: 'L BUS  N·m·s' },
      { key: 'Lwheels', label: 'L WHEELS  N·m·s' },
      { key: 'dL', label: 'ΔL TOTAL  N·m·s' },
      { key: 'dP', label: 'ΔP TOTAL  N·s' },
      { key: 'arm', label: 'ARM' },
    ],
    '1 sweep · 2 loop · SPACE pause · R reset · G ghost · F axes',
  );

  let reference: Momentum;
  const busQuat0 = [1, 0, 0, 0];
  const targets: number[] = new Array(servicer.armActuators.length).fill(0);
  let script: { demo: Demo; run: JointScript } | null = null;
  let autoplayAt: number | null = null;
  let paused = false;

  const reset = () => {
    resetToKey(mj, model, data, START_KEY);
    reference = measureMomentum(mj, model, data);
    const b = servicer.bus;
    const q = data.xquat;
    const p = data.xpos;
    for (let i = 0; i < 4; i++) busQuat0[i] = q[4 * b + i];
    ghost.position.set(p[3 * b], p[3 * b + 1], p[3 * b + 2]);
    ghost.quaternion.set(q[4 * b + 1], q[4 * b + 2], q[4 * b + 3], q[4 * b]);
    script = null;
    autoplayAt = null;
  };

  const play = (id: string) => {
    const demo = DEMOS.find((d) => d.id === id);
    if (!demo) return;
    const start = servicer.armTargets(data);
    script = { demo, run: new JointScript(start, demo.build(start), data.time) };
    autoplayAt = null;
  };

  const togglePause = () => {
    paused = !paused;
    controls.setActive('pause', paused);
  };

  const controls = new Controls(document.getElementById('controls')!, [
    ...DEMOS.map((demo) => ({ id: demo.id, label: demo.label, title: demo.summary, onClick: () => play(demo.id) })),
    { id: 'pause', label: 'Pause', title: 'Pause or resume the simulation (Space)', onClick: togglePause },
    { id: 'reset', label: 'Reset', title: 'Back to the start (R)', onClick: reset },
  ]);

  reset();
  autoplayAt = AUTOPLAY_AT;

  let showFrames = true;
  window.addEventListener('keydown', (event) => {
    if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
    const demo = DEMOS[Number(event.key) - 1];
    if (demo) play(demo.id);
    else if (event.code === 'Space') togglePause();
    else if (event.code === 'KeyR') reset();
    else if (event.code === 'KeyG') ghost.visible = !ghost.visible;
    else if (event.code === 'KeyF') bodies.showFrames = showFrames = !showFrames;
    else return;
    event.preventDefault();
  });

  // Debug handle for poking at the sim from the console.
  Object.assign(window, { sim: { mj, model, data, servicer, measure: () => measureMomentum(mj, model, data) } });

  const focus = new THREE.Vector3();
  let carry = 0;
  let last = performance.now();
  let physicsMs = 0;
  let realtime = 1;
  let lastHud = 0;

  const frame = (now: number) => {
    const elapsed = Math.min((now - last) / 1000, 0.25);
    last = now;

    if (!paused) {
      const plan = planSteps(carry, elapsed, dt, MAX_STEPS_PER_FRAME);
      carry = plan.carry;
      const ctrl = data.ctrl;
      const t0 = performance.now();
      for (let i = 0; i < plan.steps; i++) {
        const t: number = data.time;
        if (autoplayAt !== null && t >= autoplayAt) play(AUTOPLAY_DEMO);
        if (script) {
          const running = script.run.sample(t, targets);
          servicer.setArmTargets(ctrl, targets);
          if (!running) script = null;
        }
        mj.mj_step(model, data);
      }
      physicsMs += (performance.now() - t0 - physicsMs) * 0.1;
      if (elapsed > 0) realtime += ((plan.steps * dt) / elapsed - realtime) * 0.05;
    }

    // Also refreshes body poses to the end-of-step state for rendering.
    const momentum = measureMomentum(mj, model, data);
    bodies.sync(data);
    // Follow the system's centre of mass: with no external forces it is the one point that never
    // accelerates, so the camera is an inertial observer and the bus's own motion stays visible.
    const com = data.subtree_com;
    view.follow(focus.set(com[0], com[1], com[2]));
    view.render();

    if (now - lastHud > 100) {
      lastHud = now;
      const lArm = subtreeAngularMomentum(model, data, servicer.armRoot);
      let lWheels: Vec3 = [0, 0, 0];
      for (const wheel of servicer.wheelBodies) lWheels = add(lWheels, subtreeAngularMomentum(model, data, wheel));
      const lBus = sub(sub(momentum.angular, lArm), lWheels);

      hud.setSubtitle(paused ? 'PAUSED' : 'M2 · FREE-FLOATING ARM');
      hud.set('clock', missionTime(data.time));
      hud.set('rate', `${Math.round(1 / dt)} Hz · ${fixed(paused ? 0 : realtime, 2)}× · ${fixed(physicsMs, 2)} ms`);
      hud.set('att', `${fixed(quatAngleDeg(busQuat0, 0, data.xquat, 4 * servicer.bus), 2)}°`);
      hud.set('spin', `${fixed((servicer.busRate(data) * 180) / Math.PI, 2)} °/s`);
      hud.set('Larm', fixed(norm(lArm), 3));
      hud.set('Lbus', fixed(norm(lBus), 3));
      hud.set('Lwheels', fixed(norm(lWheels), 3));
      hud.set('dL', sci(norm(sub(momentum.angular, reference.angular))));
      hud.set('dP', sci(norm(sub(momentum.linear, reference.linear))));
      hud.set(
        'arm',
        script
          ? `${script.demo.label.toUpperCase()} ${Math.round(script.run.progress(data.time) * 100)}%`
          : autoplayAt !== null
            ? 'STARTING'
            : 'HOLDING',
      );
      for (const demo of DEMOS) controls.setActive(demo.id, script?.demo.id === demo.id);
    }

    requestAnimationFrame(frame);
  };

  requestAnimationFrame((now) => {
    last = now;
    status.classList.add('hidden');
    frame(now);
  });
}

main().catch((error: unknown) => {
  console.error(error);
  const status = document.getElementById('status')!;
  status.textContent = `Couldn't start the simulator: ${error instanceof Error ? error.message : String(error)}`;
  status.classList.add('error');
});
