import * as THREE from 'three';
import type { V3 } from '../math';

/**
 * The boresight camera: the claw's own camera, in its palm on the tool's axis, looking straight out
 * along it between the fingers. Whatever sits in the middle of its picture is exactly where the tool
 * is headed. Its up is
 * the tool's x axis and its right the tool's y, which is how the turn keys and the ALIGN scope are named.
 * The near plane is close, because a captured bar ends up only 2 cm in front of the lens.
 */
export class Boresight {
  readonly camera = new THREE.PerspectiveCamera(50, 16 / 10, 0.002, 5000);
  private readonly eye = new THREE.Vector3();
  private readonly look = new THREE.Vector3();
  private readonly up = new THREE.Vector3();

  /** `mount` is the end link's group; `tool` is the tool point in it (the tool axis is its local z); the lens is at `lensZ` on that axis. */
  constructor(
    private readonly mount: THREE.Object3D,
    private readonly tool: V3,
    private readonly lensZ: number,
  ) {}

  update(): void {
    const m = this.mount;
    m.updateWorldMatrix(true, false);
    this.eye.set(this.tool[0], this.tool[1], this.lensZ).applyMatrix4(m.matrixWorld);
    this.look.set(this.tool[0], this.tool[1], this.tool[2] + 1).applyMatrix4(m.matrixWorld);
    this.up.set(1, 0, 0).transformDirection(m.matrixWorld);
    this.camera.position.copy(this.eye);
    this.camera.up.copy(this.up);
    this.camera.lookAt(this.look);
    this.camera.updateMatrixWorld();
  }
}

/** A camera that looks at a point from a point: the side view of whatever is being lined up. */
export class SideCam {
  readonly camera = new THREE.PerspectiveCamera(38, 16 / 10, 0.05, 5000);

  look(eye: V3, at: V3, up: V3): void {
    this.camera.position.set(...eye);
    this.camera.up.set(...up);
    this.camera.lookAt(at[0], at[1], at[2]);
    this.camera.updateMatrixWorld();
  }
}
