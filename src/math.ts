/** Small vector and quaternion helpers for the sim side. Quaternions are (w, x, y, z), as in MuJoCo. */

export type V3 = [number, number, number];
export type Quat = [number, number, number, number];

export const readV3 = (a: ArrayLike<number>, i = 0): V3 => [a[i], a[i + 1], a[i + 2]];
export const readQuat = (a: ArrayLike<number>, i = 0): Quat => [a[i], a[i + 1], a[i + 2], a[i + 3]];

export const vadd = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const vsub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const vscale = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
export const vdot = (a: V3, b: V3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const vnorm = (a: V3): number => Math.hypot(a[0], a[1], a[2]);
export const vcross = (a: V3, b: V3): V3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const vlerp = (a: V3, b: V3, t: number): V3 => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];

/** Scales `a` down, if needed, so its length is at most `max`. */
export function vclamp(a: V3, max: number): V3 {
  const n = vnorm(a);
  return n > max ? vscale(a, max / n) : a;
}

export function qmul(a: Quat, b: Quat): Quat {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}

export const qconj = (q: Quat): Quat => [q[0], -q[1], -q[2], -q[3]];

export function qnormalize(q: Quat): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/** Rotates vector `v` by unit quaternion `q`. */
export function qrotate(q: Quat, v: V3): V3 {
  const u: V3 = [q[1], q[2], q[3]];
  const t = vscale(vcross(u, v), 2);
  return vadd(vadd(v, vscale(t, q[0])), vcross(u, t));
}

/** Rotation vector (axis × angle, rad) → unit quaternion. */
export function qexp(r: V3): Quat {
  const angle = vnorm(r);
  if (angle < 1e-12) return qnormalize([1, r[0] / 2, r[1] / 2, r[2] / 2]);
  const s = Math.sin(angle / 2) / angle;
  return [Math.cos(angle / 2), r[0] * s, r[1] * s, r[2] * s];
}

/** Unit quaternion → rotation vector (axis × angle, rad), taking the shorter way round. */
export function qlog(q: Quat): V3 {
  const sign = q[0] < 0 ? -1 : 1;
  const w = q[0] * sign;
  const v: V3 = [q[1] * sign, q[2] * sign, q[3] * sign];
  const s = vnorm(v);
  if (s < 1e-12) return vscale(v, 2);
  return vscale(v, (2 * Math.atan2(s, w)) / s);
}

/** Spherical interpolation from `a` (t = 0) to `b` (t = 1), the short way round. */
export function qslerp(a: Quat, b: Quat, t: number): Quat {
  return qnormalize(qmul(a, qexp(vscale(qlog(qmul(qconj(a), b)), t))));
}

/** Angle of the rotation between two unit quaternions (rad). */
export const qangle = (a: Quat, b: Quat): number => vnorm(qlog(qmul(qconj(a), b)));

/** Row-major 3×3 rotation matrix stored at m[i..i+8] → unit quaternion. */
export function mat3ToQuat(m: ArrayLike<number>, i = 0): Quat {
  const m00 = m[i], m01 = m[i + 1], m02 = m[i + 2];
  const m10 = m[i + 3], m11 = m[i + 4], m12 = m[i + 5];
  const m20 = m[i + 6], m21 = m[i + 7], m22 = m[i + 8];
  const trace = m00 + m11 + m22;
  let q: Quat;
  if (trace > 0) {
    const s = 2 * Math.sqrt(trace + 1);
    q = [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s];
  } else if (m00 > m11 && m00 > m22) {
    const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
    q = [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s];
  } else if (m11 > m22) {
    const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
    q = [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s];
  } else {
    const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
    q = [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s];
  }
  return qnormalize(q);
}

/** Solves A x = b in place for a symmetric positive-definite n×n A (row-major). Returns x. */
export function solveSpd(A: Float64Array, b: Float64Array, n: number): Float64Array {
  // Cholesky: A = L Lᵀ, L stored in the lower triangle of A.
  for (let j = 0; j < n; j++) {
    let d = A[j * n + j];
    for (let k = 0; k < j; k++) d -= A[j * n + k] * A[j * n + k];
    const ljj = Math.sqrt(Math.max(d, 1e-300));
    A[j * n + j] = ljj;
    for (let i = j + 1; i < n; i++) {
      let s = A[i * n + j];
      for (let k = 0; k < j; k++) s -= A[i * n + k] * A[j * n + k];
      A[i * n + j] = s / ljj;
    }
  }
  for (let i = 0; i < n; i++) {
    let s = b[i];
    for (let k = 0; k < i; k++) s -= A[i * n + k] * b[k];
    b[i] = s / A[i * n + i];
  }
  for (let i = n - 1; i >= 0; i--) {
    let s = b[i];
    for (let k = i + 1; k < n; k++) s -= A[k * n + i] * b[k];
    b[i] = s / A[i * n + i];
  }
  return b;
}
