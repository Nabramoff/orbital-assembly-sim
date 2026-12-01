import * as THREE from 'three';
import type { V3 } from '../math';

const COLORS = { far: 0x6b6880, near: 0xe8c27a, ready: 0x7ee0a1 } as const;
export type ApproachLevel = keyof typeof COLORS;

/** A thin line from the tool to the grapple pin, coloured by how close the capture is. */
export class ApproachLine {
  readonly line: THREE.Line;
  private readonly positions = new Float32Array(6);
  private readonly material = new THREE.LineBasicMaterial({ color: COLORS.far, transparent: true, opacity: 0.85, toneMapped: false });

  constructor() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(this.positions, 3));
    this.line = new THREE.Line(geometry, this.material);
    this.line.frustumCulled = false;
  }

  update(from: V3, to: V3, level: ApproachLevel | null): void {
    this.line.visible = level !== null;
    if (!level) return;
    this.positions.set([...from, ...to]);
    this.line.geometry.attributes.position.needsUpdate = true;
    this.material.color.setHex(COLORS[level]);
  }
}
