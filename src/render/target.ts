import * as THREE from 'three';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import type { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { CAPTURE_ENVELOPE } from '../sim/grapple';
import type { Pose } from '../sim/session';
import { MAIN_ONLY_LAYER, mainCameraOnly } from './view';

const ACCENT = new THREE.Color(0x9fb4ff);
const FLASH = new THREE.Color(0xffd27a);
const RADIUS = 0.07; // the tube round where the claw goes
const BACK = 0.06; // from the grab point back to the wrist face
const FRONT = 0.09; // and on to the open fingertips
const PULSE = 1; // tutorial flashes a second

/** A gold ring on a dark halo (so it shows on cloud as well as space), for the ripple. */
function rippleTexture(): { texture: THREE.Texture; fraction: number } {
  const size = 128;
  const radius = 50;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const g = canvas.getContext('2d')!;
  g.beginPath();
  g.arc(size / 2, size / 2, radius, 0, Math.PI * 2);
  g.strokeStyle = 'rgba(12, 8, 0, 0.5)';
  g.lineWidth = 12;
  g.stroke();
  g.strokeStyle = '#ffd27a';
  g.lineWidth = 5;
  g.stroke();
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  return { texture, fraction: radius / (size / 2) };
}

/**
 * The tool target: a translucent tube drawn where the claw should go, from the wrist face to the
 * open fingertips, with handles to drag it: arrows to move it (world axes) and rings to turn it (the
 * tool's own axes), both at once. Its origin is the tool point, the grab point between the fingers,
 * where a ring inside the tube marks how close a handle's bar has to be for a grab. In the tutorial
 * it flashes gold, and a ripple spreads from the ring each flash, to show where the bar goes even
 * from across the scene.
 */
export class TargetGhost {
  readonly object = new THREE.Group();
  /** Set while the player is dragging a handle; holds the pose they dragged to. */
  dragged: Pose | null = null;
  private readonly move: TransformControls;
  private readonly turn: TransformControls;
  private dragging = false;
  private on = true;
  private readonly fill = new THREE.MeshBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.12, depthWrite: false, side: THREE.DoubleSide });
  private readonly edges = new THREE.LineBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.7, toneMapped: false });
  /** The front ring and its ticks: drawn over everything, like a sight. */
  private readonly sight = new THREE.LineBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.9, toneMapped: false, depthTest: false });
  private readonly hoop = new THREE.MeshBasicMaterial({ color: ACCENT, transparent: true, depthTest: false, depthWrite: false, toneMapped: false });
  private readonly bullseye = new THREE.Group();
  private readonly ripple: THREE.Sprite;
  /** Where the tutorial's flash is, 0 to 1: each flash starts at 0. */
  private phase = 0;

  constructor(camera: THREE.Camera, dom: HTMLElement, scene: THREE.Scene, orbit: OrbitControls) {
    const ring = (radius: number, z: number, material: THREE.LineBasicMaterial) =>
      new THREE.LineLoop(
        new THREE.BufferGeometry().setFromPoints(Array.from({ length: 64 }, (_, i) => new THREE.Vector3(radius * Math.cos((i / 32) * Math.PI), radius * Math.sin((i / 32) * Math.PI), z))),
        material,
      );
    const tube = new THREE.Mesh(new THREE.CylinderGeometry(RADIUS, RADIUS, BACK + FRONT, 48, 1, true).rotateX(Math.PI / 2), this.fill);
    tube.position.z = (FRONT - BACK) / 2;
    // Where the bar has to be for a grab: within the capture distance of the tool point. Ticks
    // round the ring, and the approach axis out of it, dashed.
    const r = CAPTURE_ENVELOPE.distance;
    const ticks = new THREE.LineSegments(
      new THREE.BufferGeometry().setFromPoints(
        [0, 1, 2, 3].flatMap((k) => {
          const [c, s] = [Math.cos((k * Math.PI) / 2), Math.sin((k * Math.PI) / 2)];
          return [new THREE.Vector3(c * r * 0.55, s * r * 0.55, 0), new THREE.Vector3(c * r * 1.3, s * r * 1.3, 0)];
        }),
      ),
      this.sight,
    );
    const axis = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, FRONT + 0.12)]),
      new THREE.LineDashedMaterial({ color: ACCENT, dashSize: 0.015, gapSize: 0.01, toneMapped: false }),
    );
    axis.computeLineDistances();
    // The ring is solid, so it keeps its width seen from any side.
    this.bullseye.add(new THREE.Mesh(new THREE.TorusGeometry(r, 0.003, 8, 64), this.hoop), ticks);
    this.bullseye.traverse((o) => (o.renderOrder = 10));

    // The tutorial's ripple: it faces the camera and spreads from the ring out to a size that still
    // shows from afar (a share of the distance to the camera), so it's sized as it's drawn.
    const { texture, fraction } = rippleTexture();
    this.ripple = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, depthTest: false, depthWrite: false, toneMapped: false }));
    this.ripple.renderOrder = 11;
    this.ripple.frustumCulled = false;
    this.ripple.visible = false;
    const here = new THREE.Vector3();
    const eye = new THREE.Vector3();
    this.ripple.onBeforeRender = (_renderer, _scene, camera) => {
      here.setFromMatrixPosition(this.object.matrixWorld);
      eye.setFromMatrixPosition(camera.matrixWorld);
      const far = Math.max(4 * r, 0.06 * here.distanceTo(eye));
      const reach = r + (far - r) * (1 - (1 - this.phase) ** 3);
      this.ripple.scale.setScalar((2 * reach) / fraction);
      this.ripple.updateMatrixWorld();
    };
    this.object.add(tube, ring(RADIUS, FRONT, this.edges), ring(RADIUS, -BACK, this.edges), this.bullseye, axis, this.ripple);
    scene.add(this.object);
    mainCameraOnly(this.object);

    // Two sets of handles on the one ghost: the rings sit outside the arrows' reach, so a press
    // lands on one or the other.
    const handles = (mode: 'translate' | 'rotate', size: number) => {
      const g = new TransformControls(camera, dom);
      g.setMode(mode);
      g.setSpace(mode === 'rotate' ? 'local' : 'world');
      g.size = size;
      // Just the arrows and the three rings: no plane squares, no free-turn ball or view ring, which
      // crowd the arm and are easy to grab by mistake.
      g.showXY = g.showYZ = g.showXZ = false;
      g.showE = g.showXYZE = false;
      g.attach(this.object);
      scene.add(g.getHelper());
      // Overlays for the main view only; the picking ray has to see that layer too.
      mainCameraOnly(g.getHelper());
      g.getRaycaster().layers.enable(MAIN_ONLY_LAYER);
      g.addEventListener('dragging-changed', (e) => {
        const on = Boolean(e.value);
        this.dragging = on;
        orbit.enabled = !on;
        // Whichever got the press keeps it: the other stands down until it's let go.
        (g === this.move ? this.turn : this.move).enabled = this.on && !on;
        if (!on) this.dragged = null;
      });
      g.addEventListener('objectChange', () => {
        if (!this.dragging) return;
        const p = this.object.position;
        const q = this.object.quaternion;
        this.dragged = { pos: [p.x, p.y, p.z], quat: [q.w, q.x, q.y, q.z] };
      });
      return g;
    };
    this.move = handles('translate', 0.55);
    this.turn = handles('rotate', 0.8);
  }

  /**
   * Flashes the target gold while the tutorial is taking the player to a pin (`time` in seconds
   * drives the flashes), or keeps it its usual blue (null).
   */
  highlight(time: number | null): void {
    const on = time !== null;
    this.phase = on ? (time * PULSE) % 1 : 0;
    // Brightest as each ripple leaves the ring, fading until the next.
    const k = on ? (1 - this.phase) ** 2 : 0;
    const lit = on ? 0.5 + 0.5 * k : 0;
    for (const m of [this.fill, this.edges, this.sight, this.hoop]) m.color.copy(ACCENT).lerp(FLASH, lit);
    this.fill.opacity = 0.12 + 0.22 * k;
    this.edges.opacity = 0.7 + 0.3 * k;
    this.sight.opacity = 0.9 + 0.1 * k;
    this.bullseye.scale.setScalar(1 + 0.25 * k);
    this.ripple.visible = on;
    this.ripple.material.opacity = 0.9 * (1 - this.phase) ** 1.5;
  }

  /** Shows the target pose, unless the player is dragging it. */
  show(target: Pose): void {
    if (this.dragging) return;
    this.object.position.set(...target.pos);
    this.object.quaternion.set(target.quat[1], target.quat[2], target.quat[3], target.quat[0]);
  }

  get handles(): boolean {
    return this.on;
  }

  /** Shows or hides the drag handles. */
  set handles(on: boolean) {
    this.on = on;
    for (const g of [this.move, this.turn]) {
      g.enabled = on;
      g.getHelper().visible = on;
    }
  }
}
