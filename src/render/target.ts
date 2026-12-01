import * as THREE from 'three';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import type { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import type { Pose } from '../sim/session';
import { MAIN_ONLY_LAYER, mainCameraOnly } from './view';

const ACCENT = 0x9fb4ff;

/**
 * The tool target: a translucent end effector drawn where the tool should go, with a gizmo to drag
 * or turn it. Its origin is the tool point; the canister sits behind it, as on the real arm.
 */
export class TargetGhost {
  readonly object = new THREE.Group();
  readonly gizmo: TransformControls;
  /** Set while the player is dragging the gizmo; holds the pose they dragged to. */
  dragged: Pose | null = null;
  private dragging = false;

  constructor(camera: THREE.Camera, dom: HTMLElement, scene: THREE.Scene, orbit: OrbitControls) {
    const material = new THREE.MeshBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.18, depthWrite: false });
    const canister = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.07, 0.1, 32, 1, true).rotateX(Math.PI / 2), material);
    canister.position.z = -0.06;
    const rim = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.CylinderGeometry(0.07, 0.07, 0.1, 32).rotateX(Math.PI / 2), 30),
      new THREE.LineBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.7, toneMapped: false }),
    );
    rim.position.z = -0.06;
    // The approach axis: a short line out of the tool point.
    const axis = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, 0.12)]),
      new THREE.LineDashedMaterial({ color: ACCENT, dashSize: 0.015, gapSize: 0.01, toneMapped: false }),
    );
    axis.computeLineDistances();
    this.object.add(canister, rim, axis);
    scene.add(this.object);

    this.gizmo = new TransformControls(camera, dom);
    this.gizmo.size = 0.7;
    this.gizmo.attach(this.object);
    scene.add(this.gizmo.getHelper());
    // Overlays for the main view only; the gizmo's picking ray has to see that layer too.
    mainCameraOnly(this.object);
    mainCameraOnly(this.gizmo.getHelper());
    this.gizmo.getRaycaster().layers.enable(MAIN_ONLY_LAYER);
    // Handles start hidden; the keys move the target, and T brings the handles up.
    this.gizmo.enabled = false;
    this.gizmo.getHelper().visible = false;
    this.gizmo.addEventListener('dragging-changed', (e) => {
      this.dragging = Boolean(e.value);
      orbit.enabled = !this.dragging;
      if (!this.dragging) this.dragged = null;
    });
    this.gizmo.addEventListener('objectChange', () => {
      if (!this.dragging) return;
      const p = this.object.position;
      const q = this.object.quaternion;
      this.dragged = { pos: [p.x, p.y, p.z], quat: [q.w, q.x, q.y, q.z] };
    });
  }

  /** Shows the target pose, unless the player is dragging it. */
  show(target: Pose): void {
    if (this.dragging) return;
    this.object.position.set(...target.pos);
    this.object.quaternion.set(target.quat[1], target.quat[2], target.quat[3], target.quat[0]);
  }

  /** Cycles the drag handles: hidden → move → turn → hidden. */
  cycleMode(): 'off' | 'translate' | 'rotate' {
    const helper = this.gizmo.getHelper();
    const next = !this.gizmo.enabled ? 'translate' : this.gizmo.mode === 'translate' ? 'rotate' : 'off';
    this.gizmo.enabled = helper.visible = next !== 'off';
    if (next !== 'off') {
      this.gizmo.setMode(next);
      this.gizmo.setSpace(next === 'rotate' ? 'local' : 'world');
    }
    return next;
  }
}
