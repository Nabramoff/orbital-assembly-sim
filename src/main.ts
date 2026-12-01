import './style.css';
import * as THREE from 'three';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import { loadModel, loadMujoco, resetToKey } from './sim/mujoco';
import { modelFiles } from './sim/models';
import { measureMomentum, norm, relDrift, type Momentum } from './sim/momentum';
import { planSteps } from './sim/loop';
import { createView } from './render/view';
import { BodyMirror } from './render/bodies';
import { Hud, fixed, missionTime, sci } from './ui/hud';

/** At 1 kHz this is 50 ms of simulated time per frame; below ~20 fps the sim runs in slow motion. */
const MAX_STEPS_PER_FRAME = 50;
const ENTRY_MODEL = 'scene.xml';
const START_KEY = 'spin';

async function main(): Promise<void> {
  const status = document.getElementById('status')!;
  const mj = await loadMujoco(wasmUrl);
  const model = loadModel(mj, modelFiles, ENTRY_MODEL);
  const data = new mj.MjData(model);
  const dt: number = model.opt.timestep;
  const busId = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, 'bus');

  const view = createView(document.getElementById('app')!);
  const bodies = new BodyMirror(mj, model);
  view.scene.add(bodies.root);

  const hud = new Hud(
    document.getElementById('hud')!,
    'ORBITAL ASSEMBLY',
    [
      { key: 'clock', label: 'CLOCK' },
      { key: 'rate', label: 'PHYSICS' },
      { key: 'L', label: '|L| N·m·s' },
      { key: 'Ldrift', label: 'ΔL / L' },
      { key: 'P', label: '|P| N·s' },
      { key: 'KE', label: 'KE J' },
      { key: 'KEdrift', label: 'ΔKE / KE' },
    ],
    'SPACE pause · R reset · F frames · drag orbit · wheel zoom',
  );

  let reference: Momentum;
  const reset = () => {
    resetToKey(mj, model, data, START_KEY);
    reference = measureMomentum(mj, model, data);
  };
  reset();

  let paused = false;
  let showFrames = true;
  window.addEventListener('keydown', (event) => {
    if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
    if (event.code === 'Space') paused = !paused;
    else if (event.code === 'KeyR') reset();
    else if (event.code === 'KeyF') bodies.showFrames = showFrames = !showFrames;
    else return;
    event.preventDefault();
  });

  // Debug handle for poking at the sim from the console.
  Object.assign(window, { sim: { mj, model, data, measure: () => measureMomentum(mj, model, data) } });

  const busPos = new THREE.Vector3();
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
      const t0 = performance.now();
      for (let i = 0; i < plan.steps; i++) mj.mj_step(model, data);
      physicsMs += (performance.now() - t0 - physicsMs) * 0.1;
      if (elapsed > 0) realtime += ((plan.steps * dt) / elapsed - realtime) * 0.05;
    }

    // Also refreshes body poses to the end-of-step state for rendering.
    const momentum = measureMomentum(mj, model, data);
    bodies.sync(data);
    const xpos = data.xpos;
    view.follow(busPos.set(xpos[3 * busId], xpos[3 * busId + 1], xpos[3 * busId + 2]));
    view.render();

    if (now - lastHud > 100) {
      lastHud = now;
      hud.setSubtitle(paused ? 'PAUSED' : 'M1 · ZERO-G CHECK');
      hud.set('clock', missionTime(data.time));
      hud.set('rate', `${Math.round(1 / dt)} Hz · ${fixed(paused ? 0 : realtime, 2)}× · ${fixed(physicsMs, 2)} ms`);
      hud.set('L', fixed(norm(momentum.angular), 3));
      hud.set('Ldrift', sci(relDrift(momentum.angular, reference.angular)));
      hud.set('P', sci(norm(momentum.linear)));
      hud.set('KE', fixed(momentum.kinetic, 3));
      hud.set('KEdrift', sci(Math.abs(momentum.kinetic - reference.kinetic) / Math.max(reference.kinetic, 1e-12)));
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
