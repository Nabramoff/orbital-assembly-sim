/**
 * Angle (degrees) of the rotation between two unit quaternions stored (w, x, y, z) at offsets `ai`
 * and `bi`. Uses the vector part of the relative rotation, which stays accurate at small angles.
 */
export function quatAngleDeg(a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): number {
  const aw = a[ai], ax = a[ai + 1], ay = a[ai + 2], az = a[ai + 3];
  const bw = b[bi], bx = b[bi + 1], by = b[bi + 2], bz = b[bi + 3];
  // r = conj(a) * b
  const rw = aw * bw + ax * bx + ay * by + az * bz;
  const rx = aw * bx - ax * bw - ay * bz + az * by;
  const ry = aw * by + ax * bz - ay * bw - az * bx;
  const rz = aw * bz - ax * by + ay * bx - az * bw;
  return (2 * Math.atan2(Math.hypot(rx, ry, rz), Math.abs(rw)) * 180) / Math.PI;
}
