import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

export interface View {
  readonly scene: THREE.Scene;
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  readonly renderer: THREE.WebGLRenderer;
  /** Moves the orbit pivot (and the camera with it) to `target`, keeping the current view offset. */
  follow(target: THREE.Vector3): void;
  render(): void;
  /** Renders `camera` into the screen rectangle covered by `frame` (an overlay element). */
  renderInset(camera: THREE.PerspectiveCamera, frame: HTMLElement): void;
}

const BACKGROUND = 0x0b0a12;

/** Render layer for overlays only the main camera draws (gizmos, ghosts, axes), not the tool camera. */
export const MAIN_ONLY_LAYER = 1;

/** Puts an object and its children on the main-camera-only layer. */
export function mainCameraOnly(object: THREE.Object3D): void {
  object.traverse((o) => o.layers.set(MAIN_ONLY_LAYER));
}

export function createView(container: HTMLElement, options: { cameraPosition?: [number, number, number] } = {}): View {
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(container.clientWidth, container.clientHeight);
  renderer.setClearColor(BACKGROUND, 1);
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();

  // MuJoCo is z-up, so the camera is too.
  const camera = new THREE.PerspectiveCamera(40, container.clientWidth / container.clientHeight, 0.05, 5000);
  camera.up.set(0, 0, 1);
  camera.position.set(...(options.cameraPosition ?? [3.4, -2.8, 1.7]));
  camera.layers.enable(MAIN_ONLY_LAYER);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 1.2;
  controls.maxDistance = 40;

  // Placeholder lighting until the visual pass: a hard sun, a faint blue "earthshine" from below,
  // and a little ambient so the shadow side isn't pure black.
  const sun = new THREE.DirectionalLight(0xfff3e0, 3.2);
  sun.position.set(4, -3, 5);
  const earthshine = new THREE.DirectionalLight(0x5b7bbf, 0.45);
  earthshine.position.set(0, 0, -5);
  scene.add(sun, earthshine, new THREE.AmbientLight(0x30304a, 0.6));

  const stars = placeholderStars(2500, 1500);
  scene.add(stars);

  const resize = () => {
    const w = container.clientWidth;
    const h = container.clientHeight;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  };
  window.addEventListener('resize', resize);

  const delta = new THREE.Vector3();
  return {
    scene,
    camera,
    controls,
    renderer,
    follow(target) {
      delta.subVectors(target, controls.target);
      camera.position.add(delta);
      controls.target.add(delta);
    },
    render() {
      controls.update();
      stars.position.copy(camera.position); // stars sit at infinity: no parallax
      renderer.render(scene, camera);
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
      renderer.render(scene, inset);
      renderer.setScissorTest(false);
      renderer.setViewport(0, 0, canvas.width, canvas.height);
    },
  };
}

/** Random stars on a sphere, as a stand-in until the real catalogue lands in the visual pass. */
function placeholderStars(count: number, radius: number): THREE.Points {
  const rand = mulberry32(7);
  const positions = new Float32Array(count * 3);
  const colors = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    const z = rand() * 2 - 1;
    const phi = rand() * Math.PI * 2;
    const r = Math.sqrt(1 - z * z);
    positions.set([r * Math.cos(phi) * radius, r * Math.sin(phi) * radius, z * radius], i * 3);
    const brightness = 0.08 + 0.85 * rand() ** 4; // mostly faint, a few bright
    const warmth = rand();
    colors.set([brightness * (0.9 + 0.1 * warmth), brightness * 0.95, brightness * (1 - 0.15 * warmth)], i * 3);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  const material = new THREE.PointsMaterial({ size: 1.6, sizeAttenuation: false, vertexColors: true, depthWrite: false });
  const points = new THREE.Points(geometry, material);
  points.frustumCulled = false;
  points.renderOrder = -1;
  return points;
}

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
