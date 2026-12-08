import * as THREE from 'three';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import type { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import type { Pose } from '../sim/session';
import { Clamshell } from './clamshell';
import { MAIN_ONLY_LAYER, mainCameraOnly } from './view';

const ACCENT = 0x9fb4ff;

/**
 * The tool target: a translucent end effector drawn where the tool should go, with handles to drag
 * it: arrows to move it (world axes) and rings to turn it (the tool's own axes), both at once. Its
 * origin is the tool point; the jaws sit behind it, as on the real arm, and open and shut with them.
 */
export class TargetGhost {
  readonly object = new THREE.Group();
  /** Set while the player is dragging a handle; holds the pose they dragged to. */
  dragged: Pose | null = null;
  private readonly move: TransformControls;
  private readonly turn: TransformControls;
  private dragging = false;
  private on = true;
  private readonly jaws: Clamshell;

  constructor(camera: THREE.Camera, dom: HTMLElement, scene: THREE.Scene, orbit: OrbitControls) {
    const material = new THREE.MeshBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.18, depthWrite: false, side: THREE.DoubleSide });
    const lines = new THREE.LineBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.7, toneMapped: false });
    this.jaws = new Clamshell({ shell: material, lining: material, frame: material, metal: material, ram: material }, { detail: false, lines });
    this.jaws.object.position.z = -0.17; // built in the last link's frame, where the tool point is at z = 0.17
    this.jaws.object.traverse((o) => {
      if (o instanceof THREE.Mesh) o.castShadow = o.receiveShadow = false;
    });
    // The approach axis: a short line out of the tool point.
    const axis = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, 0.12)]),
      new THREE.LineDashedMaterial({ color: ACCENT, dashSize: 0.015, gapSize: 0.01, toneMapped: false }),
    );
    axis.computeLineDistances();
    this.object.add(this.jaws.object, axis);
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

  /** Opens or shuts the ghost's jaws (0 shut, 1 open), to match the real ones. */
  set open(value: number) {
    this.jaws.open = value;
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
