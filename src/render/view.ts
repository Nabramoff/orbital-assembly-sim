import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { Sky, type SkyOptions } from './sky';

export interface View {
  /** The spacecraft's scene (metres). The sky has its own scene and camera at planetary scale. */
  readonly scene: THREE.Scene;
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  readonly renderer: THREE.WebGLRenderer;
  readonly sky: Sky;
  /** Moves the orbit pivot (and the camera, sun and shadow box with it) to `target`. */
  follow(target: THREE.Vector3): void;
  render(): void;
  /** Renders `camera` into the screen rectangle covered by `frame` (an overlay element). */
  renderInset(camera: THREE.PerspectiveCamera, frame: HTMLElement): void;
}

/** Render layer for overlays only the main camera draws (gizmos, ghosts, axes), not the tool camera. */
export const MAIN_ONLY_LAYER = 1;

/** Puts an object and its children on the main-camera-only layer. */
export function mainCameraOnly(object: THREE.Object3D): void {
  object.traverse((o) => o.layers.set(MAIN_ONLY_LAYER));
}

const BACKGROUND = 0x0b0a12;
/** Half-width of the box the sun's shadow map covers around the focus (m). */
const SHADOW_EXTENT = 2.6;

export function createView(
  container: HTMLElement,
  options: { cameraPosition?: [number, number, number]; sky: SkyOptions },
): View {
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(container.clientWidth, container.clientHeight);
  renderer.setClearColor(BACKGROUND, 1);
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap; // hard sunlight: crisp shadow edges
  renderer.autoClear = false; // two passes per frame: the sky, then the spacecraft over it
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const sky = new Sky(options.sky);

  // MuJoCo is z-up, so the camera is too.
  const camera = new THREE.PerspectiveCamera(40, container.clientWidth / container.clientHeight, 0.05, 200);
  camera.up.set(0, 0, 1);
  camera.position.set(...(options.cameraPosition ?? [3.4, -2.8, 1.7]));
  camera.layers.enable(MAIN_ONLY_LAYER);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 1.2;
  controls.maxDistance = 40;

  // Hard sun with a tight shadow box that travels with the focus; blue earthshine from below; a soft
  // fill from the viewer's side, as a crew's floodlight would give, so the faces you're looking at
  // read even in the bus's shadow; and a little ambient. Shadows stay dark, but not black.
  const sun = new THREE.DirectionalLight(0xfff3e4, 3.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -SHADOW_EXTENT, right: SHADOW_EXTENT, top: SHADOW_EXTENT, bottom: -SHADOW_EXTENT, near: 0.5, far: 16 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.02;
  const earthshine = new THREE.DirectionalLight(0x7da2e6, 0.8);
  const fill = new THREE.DirectionalLight(0xe6ebff, 0.55);
  scene.add(sun, sun.target, earthshine, earthshine.target, fill, fill.target, new THREE.AmbientLight(0x2a3048, 0.55));

  // Reflections for the metal and foil: the sky itself (Earth below, sun, stars), prefiltered. In
  // orbit the Earth goes round, so they're rebuilt every few degrees it moves.
  const pmrem = new THREE.PMREMGenerator(renderer);
  let environment: THREE.WebGLRenderTarget | null = null;
  const builtFor = new THREE.Vector3(0, 0, -1);
  const buildEnvironment = () => {
    const previous = environment;
    builtFor.copy(sky.earthDirection);
    sky.camera.updateMatrixWorld();
    environment = pmrem.fromScene(sky.scene, 0.02, 1, 2e6);
    scene.environment = environment.texture;
    scene.environmentIntensity = 1.1;
    previous?.dispose();
  };
  buildEnvironment();
  sky.onEarthLoaded = buildEnvironment;

  const resize = () => {
    const w = container.clientWidth;
    const h = container.clientHeight;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  };
  window.addEventListener('resize', resize);

  const delta = new THREE.Vector3();
  const facing = new THREE.Vector3();
  const place = (focus: THREE.Vector3) => {
    sun.target.position.copy(focus);
    sun.position.copy(focus).addScaledVector(sky.sunDirection, 7);
    earthshine.target.position.copy(focus);
    earthshine.position.copy(focus).addScaledVector(sky.earthDirection, 5);
  };
  place(controls.target);

  const draw = (cam: THREE.PerspectiveCamera) => {
    // The fill shines from whichever camera is drawing, toward what it looks at.
    fill.position.copy(cam.position);
    fill.target.position.copy(cam.position).add(cam.getWorldDirection(facing));
    sky.sync(cam);
    renderer.clear();
    renderer.render(sky.scene, sky.camera);
    renderer.clearDepth();
    renderer.render(scene, cam);
  };

  return {
    scene,
    camera,
    controls,
    renderer,
    sky,
    follow(target) {
      delta.subVectors(target, controls.target);
      camera.position.add(delta);
      controls.target.add(delta);
      place(controls.target);
    },
    render() {
      controls.update();
      if (sky.earthDirection.angleTo(builtFor) > THREE.MathUtils.degToRad(3)) buildEnvironment();
      draw(camera);
    },
    renderInset(inset, frame) {
      const canvas = renderer.domElement.getBoundingClientRect();
      const r = frame.getBoundingClientRect();
      if (r.width < 2 || r.height < 2) return;
      const x = r.left - canvas.left;
      const y = canvas.bottom - r.bottom; // WebGL viewports start at the bottom
      inset.aspect = r.width / r.height;
      inset.updateProjectionMatrix();
      renderer.setScissorTest(true);
      renderer.setViewport(x, y, r.width, r.height);
      renderer.setScissor(x, y, r.width, r.height);
      draw(inset);
      renderer.setScissorTest(false);
      renderer.setViewport(0, 0, canvas.width, canvas.height);
    },
  };
}
