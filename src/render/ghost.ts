import * as THREE from 'three';

/**
 * Dashed outline of a box: marks where the bus was at reset, so its drift and rotation read
 * against a fixed reference.
 */
export function boxGhost(halfSize: readonly [number, number, number]): THREE.LineSegments {
  const [x, y, z] = halfSize;
  const edges = new THREE.EdgesGeometry(new THREE.BoxGeometry(2 * x, 2 * y, 2 * z));
  const material = new THREE.LineDashedMaterial({
    color: 0x9fb4ff,
    dashSize: 0.06,
    gapSize: 0.045,
    transparent: true,
    opacity: 0.6,
    toneMapped: false,
  });
  const lines = new THREE.LineSegments(edges, material);
  lines.computeLineDistances();
  return lines;
}
