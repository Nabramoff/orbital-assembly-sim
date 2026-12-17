import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import type { V3 } from '../math';

/**
 * Where the tool camera sits on the wrist, in the last link's frame (m; the tool axis is z, the
 * wrist face at z = 0.06, the grab point at 0.12): on a bracket off the side of the wrist, 10 cm out
 * along the tool's −y (the way a bar lies across the fingers), looking in past the claw at the
 * tool's axis 10 cm beyond the grab point. Being off the axis, as wrist cameras are, it sees the claw
 * itself: the fingers down the right of its picture, the single one above the grab point and the
 * pair below, with the way ahead on the left. Its line of sight to the grab point clears the palm
 * and passes between the fingers.
 */
export const WRIST_CAMERA = {
  lens: [0, -0.1, 0.07] as V3,
  /** The point on the tool's axis it looks at. */
  look: [0, 0, 0.22] as V3,
  /** Vertical field of view (°). */
  fov: 60,
};

export interface WristCameraMaterials {
  body: THREE.Material;
  trim: THREE.Material;
  glass: THREE.Material;
}

/** A point of the picture: 0..1 across from the left, 0..1 down from the top. */
export interface PicturePoint {
  x: number;
  y: number;
}

/**
 * The tool camera, on the wrist. Its up is the tool's x axis and its right (nearly) the tool's y,
 * which is how the turn keys, the instrument's scope and steering along the tool (F) are named. Off
 * the axis, it sees the grab point well off the middle of its picture, and the tool's axis running
 * from there to the left: `aim` and `ahead` say where, for the crosshair and the line along the axis.
 */
export class WristCamera {
  readonly camera = new THREE.PerspectiveCamera(WRIST_CAMERA.fov, 16 / 10, 0.004, 5000);
  /** The camera's body and its bracket, drawn on the wrist. */
  readonly object = new THREE.Group();
  private readonly eye = new THREE.Vector3();
  private readonly at = new THREE.Vector3();
  private readonly up = new THREE.Vector3();
  private readonly point = new THREE.Vector3();

  /** `mount` is the last link's group; `tool` the grab point in it. */
  constructor(
    private readonly mount: THREE.Object3D,
    private readonly tool: V3,
    m: WristCameraMaterials,
  ) {
    const add = (parent: THREE.Object3D, geometry: THREE.BufferGeometry, material: THREE.Material, x = 0, y = 0, z = 0) => {
      const mesh = new THREE.Mesh(geometry, material);
      mesh.position.set(x, y, z);
      mesh.castShadow = mesh.receiveShadow = true;
      parent.add(mesh);
      return mesh;
    };
    // The head, turned to look where the camera looks (its +z), with the tool's x up: the body
    // behind the lens, the lens's ring and glass on its front.
    const head = new THREE.Group();
    head.position.set(...WRIST_CAMERA.lens);
    head.up.set(1, 0, 0);
    head.lookAt(new THREE.Vector3(...WRIST_CAMERA.look));
    add(head, new RoundedBoxGeometry(0.03, 0.028, 0.032, 2, 0.005), m.body, 0, 0, -0.018);
    add(head, new THREE.CylinderGeometry(0.0085, 0.0095, 0.005, 32).rotateX(Math.PI / 2), m.trim, 0, 0, -0.0005);
    add(head, new THREE.SphereGeometry(0.0072, 24, 8, 0, Math.PI * 2, 0, Math.PI / 2).rotateX(Math.PI / 2).scale(1, 1, 0.4), m.glass, 0, 0, 0.001);
    // The bracket: a short arm from the side of the wrist out under the head.
    add(this.object, new RoundedBoxGeometry(0.02, 0.06, 0.012, 2, 0.003), m.body, 0, -0.075, 0.036);
    this.object.add(head);
  }

  update(): void {
    const m = this.mount;
    m.updateWorldMatrix(true, false);
    this.eye.set(...WRIST_CAMERA.lens).applyMatrix4(m.matrixWorld);
    this.at.set(...WRIST_CAMERA.look).applyMatrix4(m.matrixWorld);
    this.up.set(1, 0, 0).transformDirection(m.matrixWorld);
    this.camera.position.copy(this.eye);
    this.camera.up.copy(this.up);
    this.camera.lookAt(this.at);
    this.camera.updateMatrixWorld();
  }

  /** Where the grab point is in the picture. After `update`, with the projection as drawn. */
  aim(): PicturePoint {
    return this.picture(this.tool[0], this.tool[1], this.tool[2]);
  }

  /** Where the tool's axis heads, far ahead: its vanishing point in the picture. After `update`. */
  ahead(): PicturePoint {
    return this.picture(this.tool[0], this.tool[1], this.tool[2] + 1000);
  }

  private picture(x: number, y: number, z: number): PicturePoint {
    this.point.set(x, y, z).applyMatrix4(this.mount.matrixWorld).project(this.camera);
    return { x: (this.point.x + 1) / 2, y: (1 - this.point.y) / 2 };
  }
}
