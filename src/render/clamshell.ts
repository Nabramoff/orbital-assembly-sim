import * as THREE from 'three';

/**
 * The end effector: a clamshell. Two gold half-shells, hinged together at the back, open like a
 * mouth and shut round a grapple pin's ball. Open, they show their red insides; shut, they make one
 * gold ball with the pin's neck coming out of the front.
 *
 * Drawn only: the physics holds what it grabs with a weld, and a hidden cylinder in models/arm.xml
 * carries the jaws' mass and stands in for them in collisions. Built in the last link's frame (m):
 * the tool axis is z, the wrist face is at z = 0.06, the tool point (the front of the shut ball) at
 * z = 0.17, and a captured ball's centre ends up at the seat, z = 0.12. The jaws meet in the y–z
 * plane and turn about one hinge along y, at the back of the ball.
 */

const CENTRE_Z = 0.125; // the shut ball's centre, just in front of the seat
const OUTER = 0.05; // shell radii; the pin's ball is 0.025 and its neck 0.015
const INNER = 0.042;
const MOUTH = THREE.MathUtils.degToRad(25); // half-angle of the hole the neck leaves by: smaller than the ball
const HINGE_Z = 0.078; // just inside the back of the shells
const SWING = THREE.MathUtils.degToRad(45); // how far each jaw opens: as far as clears the wrist

export interface ClamshellMaterials {
  /** The jaws' outsides and edges. */
  shell: THREE.Material;
  /** Inside the jaws: seen only while they're open. */
  lining: THREE.Material;
  /** The neck and hinge. */
  frame: THREE.Material;
}

export class Clamshell {
  readonly object = new THREE.Group();
  private readonly jaws: { side: 1 | -1; hinge: THREE.Group }[] = [];
  private openness = 1;

  constructor(m: ClamshellMaterials) {
    // The shells are open surfaces, seen from both sides once the jaws swing apart.
    const twoSided = (material: THREE.Material) => Object.assign(material.clone(), { side: THREE.DoubleSide });
    const shell = twoSided(m.shell);
    const lining = twoSided(m.lining);
    const arc = (r: number, from: number, to: number, n = 24) =>
      Array.from({ length: n + 1 }, (_, i) => {
        const t = from + ((to - from) * i) / n;
        return new THREE.Vector2(r * Math.sin(t), r * Math.cos(t));
      });
    // A profile turned half a revolution about the tool axis: x ≥ 0 for the right jaw, x ≤ 0 for the left.
    const lathe = (points: THREE.Vector2[], side: 1 | -1) =>
      new THREE.LatheGeometry(points, 24, side > 0 ? 0 : Math.PI, Math.PI).rotateX(Math.PI / 2);
    // The flat faces where the two jaws meet: the shell's cross-section, in the y–z plane.
    const section = new THREE.ShapeGeometry(new THREE.Shape([...arc(OUTER, MOUTH, Math.PI), ...arc(INNER, Math.PI, MOUTH)]), 1);
    const faces = [
      section.clone().applyMatrix4(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, -1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0))),
      section.clone().applyMatrix4(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(-1, 0, 0))),
    ];
    const add = (parent: THREE.Object3D, geometry: THREE.BufferGeometry, material: THREE.Material, at?: THREE.Vector3) => {
      const mesh = new THREE.Mesh(geometry, material);
      if (at) mesh.position.copy(at);
      mesh.castShadow = mesh.receiveShadow = true;
      parent.add(mesh);
      return mesh;
    };

    // A slim neck from the wrist to the hinge (thin, so the jaws' backs swing clear of it), and the
    // hinge itself.
    add(this.object, new THREE.BoxGeometry(0.005, 0.026, HINGE_Z - 0.058), m.frame, new THREE.Vector3(0, 0, (HINGE_Z + 0.058) / 2));
    add(this.object, new THREE.CylinderGeometry(0.007, 0.007, 0.036, 24), m.frame, new THREE.Vector3(0, 0, HINGE_Z));

    for (const side of [1, -1] as const) {
      const hinge = new THREE.Group();
      hinge.position.z = HINGE_Z;
      this.object.add(hinge);
      // The shell, centred on the ball's centre while shut.
      const half = new THREE.Group();
      half.position.z = CENTRE_Z - HINGE_Z;
      hinge.add(half);
      add(half, lathe(arc(OUTER, MOUTH, Math.PI), side), shell);
      add(half, lathe(arc(INNER, MOUTH, Math.PI), side), lining);
      add(half, lathe([new THREE.Vector2(INNER * Math.sin(MOUTH), INNER * Math.cos(MOUTH)), new THREE.Vector2(OUTER * Math.sin(MOUTH), OUTER * Math.cos(MOUTH))], side), shell);
      for (const face of faces) add(half, face, shell);
      this.jaws.push({ side, hinge });
    }
    this.open = 1;
  }

  /** How far open the jaws are: 0 shut, 1 wide open. */
  get open(): number {
    return this.openness;
  }

  set open(value: number) {
    this.openness = THREE.MathUtils.clamp(value, 0, 1);
    for (const jaw of this.jaws) jaw.hinge.rotation.y = jaw.side * this.openness * SWING;
  }
}

/**
 * How far open the jaws should be: wide while nothing's held, shutting as the latch draws a ball in
 * (over its last 3 cm to the seat, which keeps the closing shells clear of it), and shut once it's
 * latched.
 */
export function jawTarget(state: 'open' | 'drawing' | 'latched', ballToSeat: number): number {
  if (state === 'latched') return 0;
  if (state === 'open') return 1;
  return THREE.MathUtils.smoothstep(ballToSeat, 0.002, 0.03);
}
