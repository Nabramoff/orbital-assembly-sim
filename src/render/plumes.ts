import * as THREE from 'three';
import type { Nozzle } from '../control/rcs';

const LENGTH = 0.32;
const RADIUS = 0.045;

/**
 * Exhaust plumes for the RCS nozzles: a faint cone out of each one, bright at the nozzle, scaled by
 * how hard it's firing. Real cold-gas and hydrazine plumes are nearly invisible in sunlight; these
 * are drawn so you can see which thrusters fire.
 */
export class Plumes {
  readonly group = new THREE.Group();
  private readonly plumes: { outer: THREE.Mesh; core: THREE.Mesh; outerMat: THREE.MeshBasicMaterial; coreMat: THREE.MeshBasicMaterial }[] = [];

  /** `bus` is the bus body's group; the nozzles are in its frame. */
  constructor(nozzles: readonly Nozzle[], bus: THREE.Object3D) {
    // A cone with its tip at the origin, opening along +y; turned to point along the exhaust.
    const cone = new THREE.ConeGeometry(RADIUS, LENGTH, 20, 1, true).translate(0, -LENGTH / 2, 0).rotateX(Math.PI);
    const coreGeometry = new THREE.ConeGeometry(RADIUS * 0.35, LENGTH * 0.45, 12, 1, true).translate(0, -LENGTH * 0.225, 0).rotateX(Math.PI);
    const along = new THREE.Vector3(0, 1, 0);
    for (const nozzle of nozzles) {
      const outerMat = new THREE.MeshBasicMaterial({ color: 0x9ec4ff, transparent: true, opacity: 0, blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.DoubleSide, toneMapped: false });
      const coreMat = new THREE.MeshBasicMaterial({ color: 0xf2f6ff, transparent: true, opacity: 0, blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.DoubleSide, toneMapped: false });
      const outer = new THREE.Mesh(cone, outerMat);
      const core = new THREE.Mesh(coreGeometry, coreMat);
      for (const mesh of [outer, core]) {
        mesh.position.set(...nozzle.exit);
        mesh.quaternion.setFromUnitVectors(along, new THREE.Vector3(...nozzle.exhaust));
        mesh.visible = false;
        mesh.renderOrder = 2;
        this.group.add(mesh);
      }
      this.plumes.push({ outer, core, outerMat, coreMat });
    }
    bus.add(this.group);
  }

  /** Sizes each plume to its nozzle's throttle, with a little flicker. */
  update(nozzles: readonly Nozzle[]): void {
    nozzles.forEach((n, i) => {
      const p = this.plumes[i];
      const on = n.throttle > 0.01;
      p.outer.visible = p.core.visible = on;
      if (!on) return;
      const t = Math.min(1, n.throttle);
      const flicker = 0.9 + 0.2 * Math.random();
      const length = (0.35 + 0.65 * t) * flicker;
      p.outer.scale.set(0.6 + 0.4 * t, length, 0.6 + 0.4 * t);
      p.core.scale.set(1, length, 1);
      p.outerMat.opacity = (0.12 + 0.3 * t) * flicker;
      p.coreMat.opacity = (0.35 + 0.55 * t) * flicker;
    });
  }
}
