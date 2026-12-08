import * as THREE from 'three';

/**
 * The end effector: a clamshell. Two cupped jaws on hinges swing in and shut round a grapple pin's
 * ball, each driven by a hydraulic ram on its back. Open, they splay wide and show their red
 * linings; shut, they make one gold pod with the pin's neck coming out of the front.
 *
 * Drawn only: the physics holds what it grabs with a weld, and the collision shapes in
 * models/arm.xml are those of the shut jaws. Built in the last link's frame (m): the tool axis is z,
 * the wrist face is at z = 0.06, and a captured ball's centre ends up at the seat, z = 0.12. The
 * jaws meet in the y–z plane and turn on axles along y.
 */

const SEAT_Z = 0.12;
const OUTER = 0.036; // jaw shell radii; the ball is 0.025
const INNER = 0.029;
const MOUTH = THREE.MathUtils.degToRad(38); // half-angle of the hole the pin's neck leaves by
const BACK = THREE.MathUtils.degToRad(125); // where the shells end, toward the wrist
const SWING = THREE.MathUtils.degToRad(75); // how far each jaw opens
const PIVOT = new THREE.Vector3(0.026, 0, 0.085); // the right jaw's axle; the left mirrors it
const EAR_Y = 0.024; // the arms from each shell to its axle
const ANCHOR = new THREE.Vector3(0.068, 0, 0.035); // the right ram's fixed end, beside the wrist
const LUG_AT = THREE.MathUtils.degToRad(100); // its other end, on the shell just behind the equator
const LUG = new THREE.Vector3(OUTER * Math.sin(LUG_AT), 0, SEAT_Z + OUTER * Math.cos(LUG_AT));
// Ram length runs from 5 cm (open) to 8.5 cm (shut): the rod stays inside the barrel at both ends.
const BARREL = 0.045;
const ROD = 0.044;
const Y = new THREE.Vector3(0, 1, 0);

export interface ClamshellMaterials {
  /** The jaws' outsides and edges. */
  shell: THREE.Material;
  /** Inside the jaws: seen only while they're open. */
  lining: THREE.Material;
  /** Wrist plate and brackets. */
  frame: THREE.Material;
  /** Axles and ram rods. */
  metal: THREE.Material;
  /** Ram barrels. */
  ram: THREE.Material;
}

interface Jaw {
  side: 1 | -1;
  hinge: THREE.Group;
  barrel?: THREE.Mesh;
  rod?: THREE.Mesh;
}

export class Clamshell {
  readonly object = new THREE.Group();
  private readonly jaws: Jaw[] = [];
  private openness = 1;

  /**
   * `detail` adds the linings, rams and brackets; without it (for a ghost) there are just the shells,
   * the wrist plate and, given `lines`, outlines of the jaws' edges.
   */
  constructor(m: ClamshellMaterials, options: { detail?: boolean; lines?: THREE.LineBasicMaterial } = {}) {
    const detail = options.detail ?? true;
    // The shells are open surfaces, seen from both sides once the jaws swing apart.
    const twoSided = (material: THREE.Material) => Object.assign(material.clone(), { side: THREE.DoubleSide });
    m = { ...m, shell: twoSided(m.shell), lining: twoSided(m.lining) };
    const arc = (r: number, from: number, to: number, n = 16) =>
      Array.from({ length: n + 1 }, (_, i) => {
        const t = from + ((to - from) * i) / n;
        return new THREE.Vector2(r * Math.sin(t), r * Math.cos(t));
      });
    // A profile turned half a revolution about the tool axis: x ≥ 0 for the right jaw, x ≤ 0 for the left.
    const lathe = (points: THREE.Vector2[], side: 1 | -1) =>
      new THREE.LatheGeometry(points, 20, side > 0 ? 0 : Math.PI, Math.PI).rotateX(Math.PI / 2);
    // The flat faces where the two jaws meet: the shell's cross-section, in the y–z plane.
    const crescent = new THREE.ShapeGeometry(new THREE.Shape([...arc(OUTER, MOUTH, BACK), ...arc(INNER, BACK, MOUTH)]), 1);
    const faces = [
      crescent.clone().applyMatrix4(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, -1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0))),
      crescent.clone().applyMatrix4(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(-1, 0, 0))),
    ];
    const add = (parent: THREE.Object3D, geometry: THREE.BufferGeometry, material: THREE.Material, at?: THREE.Vector3) => {
      const mesh = new THREE.Mesh(geometry, material);
      if (at) mesh.position.copy(at);
      mesh.castShadow = mesh.receiveShadow = true;
      parent.add(mesh);
      return mesh;
    };

    // Wrist plate.
    add(this.object, new THREE.CylinderGeometry(0.042, 0.042, 0.015, 40).rotateX(Math.PI / 2), m.frame, new THREE.Vector3(0, 0, 0.0675));

    for (const side of [1, -1] as const) {
      const pivot = PIVOT.clone().setX(side * PIVOT.x);
      const hinge = new THREE.Group();
      hinge.position.copy(pivot);
      this.object.add(hinge);
      // The shell, centred on the seat while shut.
      const shell = new THREE.Group();
      shell.position.set(-pivot.x, 0, SEAT_Z - pivot.z);
      hinge.add(shell);
      add(shell, lathe(arc(OUTER, MOUTH, BACK), side), m.shell);
      add(shell, lathe([new THREE.Vector2(INNER * Math.sin(MOUTH), INNER * Math.cos(MOUTH)), new THREE.Vector2(OUTER * Math.sin(MOUTH), OUTER * Math.cos(MOUTH))], side), m.shell);
      add(shell, lathe([new THREE.Vector2(INNER * Math.sin(BACK), INNER * Math.cos(BACK)), new THREE.Vector2(OUTER * Math.sin(BACK), OUTER * Math.cos(BACK))], side), m.shell);
      for (const face of faces) {
        add(shell, face, m.shell);
        if (options.lines) shell.add(new THREE.LineSegments(new THREE.EdgesGeometry(face, 20), options.lines));
      }
      // Axle, fixed to the wrist (it's round, so it can stay put while the jaw turns on it).
      add(this.object, new THREE.CylinderGeometry(0.005, 0.005, 0.062, 16), m.metal, pivot);
      const jaw: Jaw = { side, hinge };
      this.jaws.push(jaw);
      if (!detail) continue;

      add(shell, lathe(arc(INNER, MOUTH, BACK), side), m.lining);
      // Arms from the back of the shell to the axle, and the brackets holding the axle.
      const rimX = side * Math.sqrt((OUTER * Math.sin(BACK)) ** 2 - EAR_Y ** 2);
      for (const y of [-EAR_Y, EAR_Y]) {
        const from = new THREE.Vector3(rimX, y, SEAT_Z + OUTER * Math.cos(BACK));
        const to = new THREE.Vector3(pivot.x, y, pivot.z);
        const ear = add(hinge, new THREE.BoxGeometry(0.007, 0.005, from.distanceTo(to) + 0.01), m.shell, from.clone().add(to).multiplyScalar(0.5).sub(pivot));
        ear.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), to.clone().sub(from).normalize());
        add(this.object, new THREE.BoxGeometry(0.014, 0.005, 0.02), m.frame, new THREE.Vector3(pivot.x, y + Math.sign(y) * 0.007, 0.08));
      }
      // The ram: a barrel pinned to a bracket on the wrist, its rod pinned to a lug on the shell.
      const anchor = ANCHOR.clone().setX(side * ANCHOR.x);
      add(this.object, new THREE.BoxGeometry(0.022, 0.012, 0.012), m.frame, new THREE.Vector3(side * 0.061, 0, ANCHOR.z));
      add(this.object, new THREE.CylinderGeometry(0.003, 0.003, 0.016, 10), m.metal, anchor);
      add(hinge, new THREE.BoxGeometry(0.008, 0.012, 0.01), m.frame, LUG.clone().setX(side * LUG.x).sub(pivot));
      jaw.barrel = add(this.object, new THREE.CylinderGeometry(0.0065, 0.0065, BARREL, 16), m.ram);
      jaw.rod = add(this.object, new THREE.CylinderGeometry(0.0032, 0.0032, ROD, 12), m.metal);
    }
    this.open = 1;
  }

  /** How far open the jaws are: 0 shut, 1 wide open. */
  get open(): number {
    return this.openness;
  }

  set open(value: number) {
    this.openness = THREE.MathUtils.clamp(value, 0, 1);
    const angle = this.openness * SWING;
    for (const jaw of this.jaws) {
      jaw.hinge.rotation.y = jaw.side * angle;
      if (!jaw.barrel || !jaw.rod) continue;
      // The ram runs from its anchor to the lug, which swings with the jaw.
      const pivot = PIVOT.clone().setX(jaw.side * PIVOT.x);
      const anchor = ANCHOR.clone().setX(jaw.side * ANCHOR.x);
      const lug = LUG.clone().setX(jaw.side * LUG.x).sub(pivot).applyAxisAngle(Y, jaw.side * angle).add(pivot);
      const along = lug.clone().sub(anchor).normalize();
      jaw.barrel.quaternion.setFromUnitVectors(Y, along);
      jaw.barrel.position.copy(anchor).addScaledVector(along, BARREL / 2);
      jaw.rod.quaternion.copy(jaw.barrel.quaternion);
      jaw.rod.position.copy(lug).addScaledVector(along, -ROD / 2);
    }
  }
}

/**
 * How far open the jaws should be: wide while nothing's held, shutting as the latch draws a ball in
 * (by how far the ball still is from the seat), and shut once it's latched.
 */
export function jawTarget(state: 'open' | 'drawing' | 'latched', ballToSeat: number): number {
  if (state === 'latched') return 0;
  if (state === 'open') return 1;
  return THREE.MathUtils.smoothstep(ballToSeat, 0.004, 0.05);
}
