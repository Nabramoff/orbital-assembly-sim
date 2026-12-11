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

/** A spacecraft's angular momentum about its own centre of mass, in three parts that add up to it (N·m·s, world frame). */
export interface SpacecraftMomentum {
  /** The whole spacecraft turning as one rigid body, arm and wheels and all. */
  turning: Vec3;
  /** The reaction wheels spinning relative to the bus. */
  wheels: Vec3;
  /** The rest: the arm's joints moving (with the recoil of the bus that goes with them). */
  arm: Vec3;
  total: Vec3;
}

/**
 * Splits the angular momentum of the spacecraft rooted at `bus` the way it's usually split for a
 * free-floating robot, L = I(q)ω + H(q)q̇ + h: the locked spacecraft's inertia times the bus's turn
 * rate, the wheels' own spin, and what's left, which is the arm's. Nothing inside the spacecraft can
 * change the total; the parts only trade. With the wheel hold off the arm's share goes to turning
 * the spacecraft; with it on, mostly to the wheels. Call `measureMomentum` first.
 *
 * `busDof` is the first dof of the bus's free joint, whose turn rate is in the bus's own frame.
 */
export function spacecraftMomentum(model: MjModel, data: MjData, bus: number, busDof: number, wheelBodies: readonly number[]): SpacecraftMomentum {
  const c = [data.subtree_com[3 * bus], data.subtree_com[3 * bus + 1], data.subtree_com[3 * bus + 2]];
  // Locked rigid: every body's inertia, carried to the spacecraft's centre of mass (parallel axes).
  const I = new Float64Array(9);
  for (let b = 0; b < model.nbody; b++) {
    if (model.body_rootid[b] !== bus) continue;
    const own = worldInertia(model, data, b);
    const m: number = model.body_mass[b];
    const d = [data.xipos[3 * b] - c[0], data.xipos[3 * b + 1] - c[1], data.xipos[3 * b + 2] - c[2]];
    const dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I[3 * i + j] += own[3 * i + j] + m * ((i === j ? dd : 0) - d[i] * d[j]);
  }
  const R = data.xmat;
  const v = data.qvel;
  const k = busDof + 3;
  const w = [0, 1, 2].map((i) => R[9 * bus + 3 * i] * v[k] + R[9 * bus + 3 * i + 1] * v[k + 1] + R[9 * bus + 3 * i + 2] * v[k + 2]);
  const turning: Vec3 = [0, 0, 0];
  for (let i = 0; i < 3; i++) turning[i] = I[3 * i] * w[0] + I[3 * i + 1] * w[1] + I[3 * i + 2] * w[2];
  // Each wheel: its inertia about the axle times how fast it spins on it.
  let wheels: Vec3 = [0, 0, 0];
  for (const b of wheelBodies) {
    const j = model.body_jntadr[b];
    const axis: Vec3 = [data.xaxis[3 * j], data.xaxis[3 * j + 1], data.xaxis[3 * j + 2]];
    const own = worldInertia(model, data, b);
    let aboutAxle = 0;
    for (let i = 0; i < 3; i++) for (let l = 0; l < 3; l++) aboutAxle += axis[i] * own[3 * i + l] * axis[l];
    const spin = aboutAxle * v[model.jnt_dofadr[j]];
    wheels = add(wheels, [axis[0] * spin, axis[1] * spin, axis[2] * spin]);
  }
  const total: Vec3 = [data.subtree_angmom[3 * bus], data.subtree_angmom[3 * bus + 1], data.subtree_angmom[3 * bus + 2]];
  return { turning, wheels, arm: sub(sub(total, turning), wheels), total };
}

/** A body's inertia about its own centre of mass in the world frame, row-major: R diag(I) Rᵀ. */
function worldInertia(model: MjModel, data: MjData, b: number): Float64Array {
  const R = data.ximat;
  const out = new Float64Array(9);
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) {
      let x = 0;
      for (let k = 0; k < 3; k++) x += R[9 * b + 3 * i + k] * model.body_inertia[3 * b + k] * R[9 * b + 3 * j + k];
      out[3 * i + j] = x;
    }
  return out;
}

export const norm = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];

/** |a − b| / max(|b|, floor): relative drift that stays meaningful when the reference is ~0. */
export function relDrift(a: Vec3, b: Vec3, floor = 1e-9): number {
  return norm(sub(a, b)) / Math.max(norm(b), floor);
}
