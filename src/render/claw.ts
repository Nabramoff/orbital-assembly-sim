import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

/**
 * The end effector: a robot claw. Three jointed fingers on a round palm, two on one side and one on
 * the other, curl shut round a grab handle's bar, the single finger closing between the pair so they
 * clasp it from both sides. A small camera in the middle of the palm looks straight out along the
 * tool axis between them: the tool camera.
 *
 * Drawn only: the physics holds what it grabs with a weld, and a hidden cylinder in models/arm.xml
 * carries the claw's mass and stands in for it in collisions. Built in the last link's frame (m): the
 * tool axis is z, the wrist face is at z = 0.06, the tool point (where a handle's bar has to be for a
 * grab) at z = 0.17, and a captured bar's middle ends up at the seat, z = 0.12. The fingers hinge
 * about axes along y, so they clasp a bar lying along y; `roll` turns them about the tool axis to
 * meet a bar lying some other way.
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

/** The lens, in the middle of the palm on the tool axis (link frame, m): the tool camera looks out from here. */
export const LENS_Z = 0.0875;

export interface ClawMaterials {
  /** The palm and the knuckles. */
  palm: THREE.Material;
  /** The finger segments. */
  finger: THREE.Material;
  /** The grip pads inside the fingertips. */
  pad: THREE.Material;
  /** The lens's ring. */
  trim: THREE.Material;
  /** The lens. */
  glass: THREE.Material;
}

export class Claw {
  readonly object = new THREE.Group();
  /** What turns with `roll`: the fingers and their mounts. */
  private readonly hand = new THREE.Group();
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

    // The palm: a round hub on the wrist face, the lens in its middle. The lens stops 2 cm short of
    // where a captured bar's back ends up (z = 0.11).
    add(this.object, along(new THREE.CylinderGeometry(0.056, 0.058, 0.024, 48)), m.palm, 0, 0, 0.072);
    add(this.object, along(new THREE.CylinderGeometry(0.012, 0.012, 0.003, 32)), m.trim, 0, 0, 0.0855);
    const lens = 0.0095; // the dome's radius where it meets the ring, and its height
    const rise = 0.002;
    const dome = (lens * lens + rise * rise) / (2 * rise);
    add(this.object, along(new THREE.SphereGeometry(dome, 32, 4, 0, Math.PI * 2, 0, Math.asin(lens / dome))), m.glass, 0, 0, 0.087 + rise - dome);
    this.object.add(this.hand);

    // Each finger: three segments, each on a joint that turns about y. A joint's group sits at the
    // joint, its segment running out along its z; turning a group by −side·angle curls the finger in
    // toward the axis.
    const knuckle = new THREE.CylinderGeometry(KNUCKLE, KNUCKLE, WIDE + 0.002, 24);
    const segments = SEGMENTS.map((length) => new RoundedBoxGeometry(THICK, WIDE, length, 2, 0.006));
    const pad = new RoundedBoxGeometry(0.004, WIDE - 0.005, SEGMENTS[2] - 0.012, 1, 0.0015);
    const mount = new THREE.BoxGeometry(0.02, WIDE + 0.002, 0.014);
    for (const { side, y } of FINGERS) {
      add(this.hand, mount, m.palm, side * PIVOT.x, y, PIVOT.z - 0.007);
      const joints: THREE.Group[] = [];
      let parent: THREE.Object3D = this.hand;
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

  /** The fingers' turn about the tool axis (rad): 0 clasps a bar lying along the tool's y. */
  get roll(): number {
    return this.hand.rotation.z;
  }

  set roll(value: number) {
    this.hand.rotation.z = value;
  }
}

/**
 * How far open the claw should be: wide while nothing's held, curling shut as the latch draws a bar
 * in (over its last 3 cm to the seat, so the fingertips close in front of it, never on it), and round
 * the bar once it's latched.
 */
export function clawTarget(state: 'open' | 'drawing' | 'latched', barToSeat: number): number {
  if (state === 'latched') return GRIP;
  if (state === 'open') return 1;
  return GRIP + (1 - GRIP) * THREE.MathUtils.smoothstep(barToSeat, 0.002, 0.03);
}

/**
 * The roll (rad) that lines the fingers' hinges up with a bar, `bar` being its direction in the
 * claw's frame; of the two that do, the one nearer `from`. Null when the bar points too nearly along
 * the tool axis to say.
 */
export function clawRollFor(bar: readonly [number, number, number], from: number): number | null {
  if (Math.hypot(bar[0], bar[1]) < 0.3) return null;
  const roll = Math.atan2(-bar[0], bar[1]);
  return roll + Math.PI * Math.round((from - roll) / Math.PI);
}
