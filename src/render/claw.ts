import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

/**
 * The end effector: a robot claw. Three jointed fingers on a round palm, two on one side and one on
 * the other, curl shut round a grab handle's bar, the single finger closing between the pair so they
 * clasp it from both sides. A rubber pad on the palm is where a bar pushed in too far stops.
 *
 * Drawn only: the physics holds what it grabs with a weld, and hidden cylinders in models/arm.xml
 * carry the claw's mass and stand in for it, and its palm, in collisions. Built in the last link's
 * frame (m): the tool axis is z, the wrist face is at z = 0.06, the palm pad's face at 0.092, and the
 * grab point, where a held bar's middle sits, at z = 0.12. The fingers hinge about axes along y, so
 * they clasp a bar lying along y, across them, and nothing else: they don't turn to meet a bar.
 */

/** Finger joint angles (degrees, base to tip; positive curls in): wide open, round a seated bar, and shut on nothing. */
const POSE = { open: [-25, 15, 15], grip: [10, 74, 35], shut: [20, 84, 55] };
/** How far open the claw is while it holds a bar, on the scale `open` uses: 0 shut, 1 wide open. */
export const GRIP = 0.3;

const PIVOT = { x: 0.042, z: 0.094 }; // each finger's base joint: out from the axis on its side, just off the palm
const SEGMENTS = [0.05, 0.038, 0.034]; // finger segment lengths, base to tip
const THICK = 0.021; // a finger's thickness, the way it curls
const WIDE = 0.026; // and across it
const KNUCKLE = 0.0125; // the joints' radius: a little proud of the segments
/** The fingers: the side each is on (x), and where it sits along the hinge (y). The single one closes between the pair. */
const FINGERS = [
  { side: 1, y: 0 },
  { side: -1, y: 0.031 },
  { side: -1, y: -0.031 },
] as const;

/** How far the fingers get, closing on a bar between them that isn't lined up, before it stops them (on `open`'s scale). */
export const BUMP = 0.6;

/** Whether a handle's bar is between the fingers, where closing them would hit it: from the palm to a little past the grab point, near the axis. */
export function barInClaw(a: { along: number; lateralMiss: number } | null): boolean {
  return !!a && a.along > -0.035 && a.along < 0.05 && a.lateralMiss < 0.05;
}

export interface ClawMaterials {
  /** The palm and the knuckles. */
  palm: THREE.Material;
  /** The finger segments. */
  finger: THREE.Material;
  /** The grip pads inside the fingertips, and on the palm. */
  pad: THREE.Material;
}

export class Claw {
  readonly object = new THREE.Group();
  private readonly fingers: { side: number; joints: THREE.Group[] }[] = [];
  private openness = 1;

  constructor(m: ClawMaterials) {
    const add = (parent: THREE.Object3D, geometry: THREE.BufferGeometry, material: THREE.Material, x = 0, y = 0, z = 0) => {
      const mesh = new THREE.Mesh(geometry, material);
      mesh.position.set(x, y, z);
      mesh.castShadow = mesh.receiveShadow = true;
      parent.add(mesh);
      return mesh;
    };
    const along = (geometry: THREE.BufferGeometry) => geometry.rotateX(Math.PI / 2); // a cylinder's axis, y, to the tool's, z

    // The palm: a round hub on the wrist face, and a rubber pad on it between the fingers, 1.8 cm
    // short of where a held bar's middle sits. A bar pushed in further stops on the pad.
    add(this.object, along(new THREE.CylinderGeometry(0.056, 0.058, 0.024, 48)), m.palm, 0, 0, 0.072);
    add(this.object, new RoundedBoxGeometry(0.05, 0.08, 0.012, 2, 0.003), m.pad, 0, 0, 0.086);

    // Each finger: three segments, each on a joint that turns about y. A joint's group sits at the
    // joint, its segment running out along its z; turning a group by −side·angle curls the finger in
    // toward the axis.
    const knuckle = new THREE.CylinderGeometry(KNUCKLE, KNUCKLE, WIDE + 0.002, 24);
    const segments = SEGMENTS.map((length) => new RoundedBoxGeometry(THICK, WIDE, length, 2, 0.006));
    const pad = new RoundedBoxGeometry(0.004, WIDE - 0.005, SEGMENTS[2] - 0.012, 1, 0.0015);
    const mount = new THREE.BoxGeometry(0.02, WIDE + 0.002, 0.014);
    for (const { side, y } of FINGERS) {
      add(this.object, mount, m.palm, side * PIVOT.x, y, PIVOT.z - 0.007);
      const joints: THREE.Group[] = [];
      let parent: THREE.Object3D = this.object;
      SEGMENTS.forEach((length, i) => {
        const joint = new THREE.Group();
        if (i === 0) joint.position.set(side * PIVOT.x, y, PIVOT.z);
        else joint.position.z = SEGMENTS[i - 1];
        parent.add(joint);
        add(joint, knuckle, m.palm);
        add(joint, segments[i], m.finger, 0, 0, length / 2);
        joints.push(joint);
        parent = joint;
      });
      // The pad, on the inside of the fingertip (the side facing the axis).
      add(parent, pad, m.pad, -side * (THICK / 2 + 0.001), 0, SEGMENTS[2] / 2 + 0.003);
      this.fingers.push({ side, joints });
    }
    this.open = 1;
  }

  /** How far open the claw is: 0 shut, 1 wide open, `GRIP` round a bar. */
  get open(): number {
    return this.openness;
  }

  set open(value: number) {
    this.openness = THREE.MathUtils.clamp(value, 0, 1);
    const [from, to, t] = this.openness >= GRIP ? [POSE.grip, POSE.open, (this.openness - GRIP) / (1 - GRIP)] : [POSE.shut, POSE.grip, this.openness / GRIP];
    for (const { side, joints } of this.fingers) {
      joints.forEach((joint, i) => (joint.rotation.y = -side * THREE.MathUtils.degToRad(from[i] + (to[i] - from[i]) * t)));
    }
  }

}

/**
 * How far open the claw should be: wide while nothing's held, curling shut as the fingers draw a bar
 * onto the grab point (from wherever it was, up to 2 cm off, so the fingertips close round it, never
 * on it), and round the bar once it's held.
 */
export function clawTarget(state: 'open' | 'drawing' | 'latched', barToGrip: number): number {
  if (state === 'latched') return GRIP;
  if (state === 'open') return 1;
  return GRIP + (1 - GRIP) * THREE.MathUtils.smoothstep(barToGrip, 0.002, 0.03);
}
