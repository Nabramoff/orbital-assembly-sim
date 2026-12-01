import type { MjData, MjModel, Mujoco } from './mujoco';

export type Vec3 = [number, number, number];

export interface Momentum {
  /** Total linear momentum, world frame (N·s). */
  linear: Vec3;
  /** Total angular momentum about the system's centre of mass, world frame (N·m·s). */
  angular: Vec3;
  /** Total kinetic energy (J). */
  kinetic: number;
}

/**
 * Whole-system momentum and kinetic energy at the current qpos/qvel.
 *
 * The world body's subtree contains every body, so its subtree momentum is the total. The position
 * and velocity stages are recomputed first because after an RK4 step MuJoCo's derived quantities
 * belong to an intermediate stage, not the final state. Those stages don't touch anything that is
 * carried between steps, so measuring doesn't perturb the trajectory.
 */
export function measureMomentum(mj: Mujoco, model: MjModel, data: MjData): Momentum {
  mj.mj_fwdPosition(model, data);
  mj.mj_fwdVelocity(model, data);
  mj.mj_subtreeVel(model, data);
  mj.mj_energyVel(model, data);

  const mass: number = model.body_subtreemass[0];
  const v = data.subtree_linvel;
  const h = data.subtree_angmom;
  return {
    linear: [mass * v[0], mass * v[1], mass * v[2]],
    angular: [h[0], h[1], h[2]],
    kinetic: data.energy[1],
  };
}

/**
 * Angular momentum of one body's subtree about the whole system's centre of mass, measured in the
 * frame moving with that centre of mass (N·m·s). Summed over a partition of the bodies, these add
 * up to the total. Call `measureMomentum` first: it computes the subtree quantities this reads.
 */
export function subtreeAngularMomentum(model: MjModel, data: MjData, body: number): Vec3 {
  const mass: number = model.body_subtreemass[body];
  const com = data.subtree_com;
  const lin = data.subtree_linvel;
  const ang = data.subtree_angmom;
  const b = 3 * body;
  const rx = com[b] - com[0], ry = com[b + 1] - com[1], rz = com[b + 2] - com[2];
  const vx = lin[b] - lin[0], vy = lin[b + 1] - lin[1], vz = lin[b + 2] - lin[2];
  return [
    ang[b] + mass * (ry * vz - rz * vy),
    ang[b + 1] + mass * (rz * vx - rx * vz),
    ang[b + 2] + mass * (rx * vy - ry * vx),
  ];
}

export const norm = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];

/** |a − b| / max(|b|, floor): relative drift that stays meaningful when the reference is ~0. */
export function relDrift(a: Vec3, b: Vec3, floor = 1e-9): number {
  return norm(sub(a, b)) / Math.max(norm(b), floor);
}
