import * as THREE from 'three';

/**
 * A camera mounted on the end effector, beside the canister, looking out along the tool axis: the
 * view an operator uses to line up a capture.
 */
export class ToolCam {
  readonly camera = new THREE.PerspectiveCamera(55, 16 / 10, 0.02, 5000);
  enabled = true;
  private readonly eye = new THREE.Vector3();
  private readonly look = new THREE.Vector3();
  private readonly up = new THREE.Vector3();

  /** `mount` is the end link's group; the tool axis is its local z. */
  constructor(private readonly mount: THREE.Object3D) {}

  update(): void {
    const m = this.mount;
    m.updateWorldMatrix(true, false);
    this.eye.set(0.1, 0, 0.1).applyMatrix4(m.matrixWorld);
    this.look.set(0, 0, 0.7).applyMatrix4(m.matrixWorld);
    this.up.set(1, 0, 0).transformDirection(m.matrixWorld);
    this.camera.position.copy(this.eye);
    this.camera.up.copy(this.up);
    this.camera.lookAt(this.look);
    this.camera.updateMatrixWorld();
  }
}
