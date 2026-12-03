import * as THREE from 'three';
import type { Pose } from '../sim/assembly';

const COLORS = { waiting: 0x5ce1ff, near: 0xe8c27a, ready: 0x7ee0a1 } as const;
export type SlotLevel = keyof typeof COLORS;

/**
 * A see-through panel, with its outline, exactly where the next panel sits once latched in its bay.
 * Coloured by how the held panel lines up: waiting (not holding it), near, or ready to latch.
 */
export class SlotGhost {
  readonly group = new THREE.Group();
  private readonly fill: THREE.MeshBasicMaterial;
  private readonly edges: THREE.LineBasicMaterial;

  constructor(halfSize: readonly [number, number, number]) {
    const [x, y, z] = halfSize;
    const box = new THREE.BoxGeometry(2 * x, 2 * y, 2 * z);
    this.fill = new THREE.MeshBasicMaterial({ color: COLORS.waiting, transparent: true, opacity: 0.1, depthWrite: false, toneMapped: false });
    this.edges = new THREE.LineBasicMaterial({ color: COLORS.waiting, transparent: true, opacity: 0.75, toneMapped: false });
    this.group.add(new THREE.Mesh(box, this.fill), new THREE.LineSegments(new THREE.EdgesGeometry(box), this.edges));
  }

  /** Shows the ghost at `pose` (or hides it, when there's no slot left to fill). Pulses gently with `seconds`. */
  update(pose: Pose | null, level: SlotLevel, seconds: number): void {
    this.group.visible = pose !== null;
    if (!pose) return;
    this.group.position.set(pose.pos[0], pose.pos[1], pose.pos[2]);
    this.group.quaternion.set(pose.quat[1], pose.quat[2], pose.quat[3], pose.quat[0]);
    this.fill.color.setHex(COLORS[level]);
    this.edges.color.setHex(COLORS[level]);
    const pulse = 0.5 + 0.5 * Math.sin(seconds * Math.PI * 1.25);
    this.fill.opacity = 0.12 + 0.14 * pulse;
    this.edges.opacity = 0.6 + 0.4 * pulse;
  }
}
