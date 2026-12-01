import type { MjData, MjModel, Mujoco } from './mujoco';
import { vadd, vcross, vdot, vnorm, vscale, vsub, type V3 } from '../math';

/*
 * Orbital terms: what changes when the spacecraft is in orbit rather than in empty space.
 *
 * Adapted from mjorbit, Copyright 2026 The mjorbit contributors, under the Apache License 2.0
 * (licenses/Apache-2.0.txt): translated to TypeScript, with the changes listed in
 * THIRD_PARTY_NOTICES.md.
 *
 * It keeps mjorbit's choices (https://github.com/johnzhang3/mjorbit):
 *  - MuJoCo's world frame rides along a reference orbit (the "chief") with its axes fixed in
 *    inertial space. Nothing rotates, so there are no Coriolis or centrifugal terms to add and
 *    MuJoCo's rigid-body dynamics stay exact.
 *  - The frame falls freely with the chief, so all that's left of Earth's gravity on each body is
 *    the difference between where the body is and where the chief is, m [g(R + ρ) − g(R)], acting
 *    at the body's centre of mass. Encke's formula computes it without ever subtracting the two
 *    large, nearly equal vectors (src/cpp/src/gravity.cc).
 *  - Gravity also varies across each body: the gravity-gradient torque 3μ/r³ r̂ × (J r̂)
 *    (src/cpp/src/coupling_passive.cc).
 *  - The chief is advanced by its own RK4 step, in km (src/cpp/src/propagator.cc), with Earth's
 *    equatorial bulge (J2) optional.
 * The Clohessy–Wiltshire equations are the linearized form of the same physics. The tests use their
 * closed-form solution as the reference, as mjorbit's free-drift example does.
 *
 * Units, as in mjorbit: the chief's orbit in km and km/s; everything in MuJoCo in metres.
 */

/** Earth, as in mjorbit's constants.h: μ (km³/s²), equatorial radius (km) and J2. */
export const EARTH = { gm: 398600.4418, radius: 6378.137, j2: 1.08262668e-3 } as const;
/** Mean radius (km): the rendered Earth's, and what orbit altitudes are measured from. */
export const EARTH_MEAN_RADIUS = 6371;

/** Point-mass gravity at r (km from Earth's centre): −μ r/|r|³ (km/s²). */
export function pointMassAccel(r: V3, gm: number = EARTH.gm): V3 {
  const d = vnorm(r);
  if (d === 0) return [0, 0, 0];
  return vscale(r, -gm / (d * d * d));
}

/**
 * Earth's equatorial bulge (J2) at r (km), about the spin axis `pole`, a unit vector in r's axes.
 * With pole (0, 0, 1) this is mjorbit's j2_accel term for term; written with the pole so the
 * frame's axes needn't be Earth's.
 */
export function j2Accel(r: V3, pole: V3, gm: number = EARTH.gm, j2: number = EARTH.j2, rEq: number = EARTH.radius): V3 {
  const d = vnorm(r);
  if (d === 0) return [0, 0, 0];
  const z = vdot(r, pole);
  const factor = (1.5 * j2 * gm * rEq * rEq) / d ** 5;
  return vsub(vscale(r, factor * (5 * (z / d) ** 2 - 1)), vscale(pole, 2 * factor * z));
}

/** Gravity at r (km): point mass, plus J2 if on (km/s²). */
export function totalAccel(r: V3, useJ2: boolean, pole: V3): V3 {
  const a = pointMassAccel(r);
  return useJ2 ? vadd(a, j2Accel(r, pole)) : a;
}

/**
 * Encke's formula for the two-body difference g(R + ρ) − g(R) (km, km/s²):
 *   −μ/|R|³ (ρ − f(σ)(R + ρ)),  σ = ρ·(2R + ρ)/|R|²,  f(σ) = 1 − (1 + σ)^(−3/2),
 * with f(σ) evaluated as σ(3 + 3σ + σ²) / ((1 + (1 + σ)^(3/2)) (1 + σ)^(3/2)), which doesn't cancel
 * as σ → 0. Exact, not a series, and well-conditioned however small ρ is next to R.
 */
export function enckeRelativeAccel(rho: V3, rChief: V3, gm: number = EARTH.gm): V3 {
  const rc2 = vdot(rChief, rChief);
  if (rc2 === 0) return [0, 0, 0];
  const rc = Math.sqrt(rc2);
  const sigma = (2 * vdot(rho, rChief) + vdot(rho, rho)) / rc2;
  const q = 1 + sigma;
  const q32 = q * Math.sqrt(q);
  const f = (sigma * (3 + 3 * sigma + sigma * sigma)) / ((1 + q32) * q32);
  const scale = -gm / (rc2 * rc);
  return [scale * (rho[0] - f * (rChief[0] + rho[0])), scale * (rho[1] - f * (rChief[1] + rho[1])), scale * (rho[2] - f * (rChief[2] + rho[2]))];
}

/**
 * g(R + ρ) − g(R): Encke for the point mass, plus the J2 difference if on. As in mjorbit, J2's
 * difference is subtracted directly: it's small enough that the cancellation doesn't matter.
 */
export function relativeAccel(rho: V3, rChief: V3, useJ2: boolean, pole: V3): V3 {
  const a = enckeRelativeAccel(rho, rChief);
  if (!useJ2) return a;
  return vadd(a, vsub(j2Accel(vadd(rChief, rho), pole), j2Accel(rChief, pole)));
}

/** The linearized (Clohessy–Wiltshire) difference: −μ/|R|³ (ρ − 3(ρ·R̂)R̂). For checking Encke against. */
export function tidalAccel(rho: V3, rChief: V3, gm: number = EARTH.gm): V3 {
  const rc = vnorm(rChief);
  const u = vscale(rChief, 1 / rc);
  return vscale(vsub(rho, vscale(u, 3 * vdot(rho, u))), -gm / rc ** 3);
}

/** One RK4 step of the chief's orbit (km, km/s), as mjorbit's propagate_rk4. */
export function propagateRk4(R: V3, V: V3, dt: number, useJ2: boolean, pole: V3): { R: V3; V: V3 } {
  const accel = (r: V3) => totalAccel(r, useJ2, pole);
  const k1R = V;
  const k1V = accel(R);
  const k2R = vadd(V, vscale(k1V, dt / 2));
  const k2V = accel(vadd(R, vscale(k1R, dt / 2)));
  const k3R = vadd(V, vscale(k2V, dt / 2));
  const k3V = accel(vadd(R, vscale(k2R, dt / 2)));
  const k4R = vadd(V, vscale(k3V, dt));
  const k4V = accel(vadd(R, vscale(k3R, dt)));
  const step = (a: V3, b: V3, c: V3, d: V3): V3 => vscale(vadd(vadd(a, vscale(b, 2)), vadd(vscale(c, 2), d)), dt / 6);
  return { R: vadd(R, step(k1R, k2R, k3R, k4R)), V: vadd(V, step(k1V, k2V, k3V, k4V)) };
}

/**
 * Gravity-gradient torque on a body at r (km from Earth's centre) whose inertia about its centre of
 * mass is J (kg·m², world axes, row-major 3×3): 3μ/|r|³ r̂ × (J r̂). μ/r³ is in s⁻², so the result
 * is in N·m directly.
 */
export function gravityGradientTorque(r: V3, J: ArrayLike<number>, gm: number = EARTH.gm): V3 {
  const d = vnorm(r);
  if (d < 1e-9) return [0, 0, 0];
  const u = vscale(r, 1 / d);
  const Ju: V3 = [J[0] * u[0] + J[1] * u[1] + J[2] * u[2], J[3] * u[0] + J[4] * u[1] + J[5] * u[2], J[6] * u[0] + J[7] * u[1] + J[8] * u[2]];
  return vscale(vcross(u, Ju), (3 * gm) / (d * d * d));
}

/**
 * The chief's LVLH frame, as mjorbit's update_frame_cache: x radial (away from Earth), z along the
 * orbit normal, y = z × x (along-track); and the frame's angular velocity h/|R|² in LVLH axes (rad/s).
 * The unit vectors are in the axes R and V are given in.
 */
export interface LvlhFrame {
  x: V3;
  y: V3;
  z: V3;
  omega: V3;
}

export function lvlhFrame(R: V3, V: V3): LvlhFrame {
  const r = vnorm(R);
  const h = vcross(R, V);
  const hMag = vnorm(h);
  const x = vscale(R, 1 / r);
  const z = vscale(h, 1 / hMag);
  return { x, y: vcross(z, x), z, omega: [0, 0, hMag / (r * r)] };
}

/** An offset from the chief (m) and velocity relative to it (m/s), world axes → LVLH, as mjorbit's eci_to_lvlh_pos/vel. */
export function toLvlh(frame: LvlhFrame, rho: V3, velocity: V3): { r: V3; v: V3 } {
  const r: V3 = [vdot(frame.x, rho), vdot(frame.y, rho), vdot(frame.z, rho)];
  const dv: V3 = [vdot(frame.x, velocity), vdot(frame.y, velocity), vdot(frame.z, velocity)];
  return { r, v: vsub(dv, vcross(frame.omega, r)) };
}

/** The inverse of toLvlh: LVLH position and velocity → world offset and relative velocity. */
export function fromLvlh(frame: LvlhFrame, r: V3, v: V3): { rho: V3; velocity: V3 } {
  const toWorld = (a: V3): V3 => vadd(vadd(vscale(frame.x, a[0]), vscale(frame.y, a[1])), vscale(frame.z, a[2]));
  return { rho: toWorld(r), velocity: toWorld(vadd(v, vcross(frame.omega, r))) };
}

/**
 * Clohessy–Wiltshire closed-form solution in LVLH (x radial, y along-track, z normal): position (m)
 * and velocity (m/s) after t seconds, for mean motion n (rad/s). As in mjorbit's free-drift example.
 */
export function clohessyWiltshire(r0: V3, v0: V3, n: number, t: number): { r: V3; v: V3 } {
  const [x0, y0, z0] = r0;
  const [vx0, vy0, vz0] = v0;
  const nt = n * t;
  const c = Math.cos(nt);
  const s = Math.sin(nt);
  return {
    r: [
      (4 - 3 * c) * x0 + (s / n) * vx0 + (2 / n) * (1 - c) * vy0,
      6 * (s - nt) * x0 + y0 - (2 / n) * (1 - c) * vx0 + ((4 * s - 3 * nt) / n) * vy0,
      z0 * c + (vz0 / n) * s,
    ],
    v: [3 * n * s * x0 + c * vx0 + 2 * s * vy0, 6 * n * (c - 1) * x0 - 2 * s * vx0 + (4 * c - 3) * vy0, -z0 * n * s + vz0 * c],
  };
}

/** A circular orbit, and where on it the scene starts (which part of Earth is below). */
export interface OrbitSpec {
  altitudeKm: number;
  inclinationDeg: number;
  startLatDeg: number;
  startLonDeg: number;
}

/** 400 km, ISS-like, starting over the Gulf of Mexico. */
export const LEO_400: OrbitSpec = { altitudeKm: 400, inclinationDeg: 51.6, startLatDeg: 25, startLonDeg: -85 };

/** Orbit radius (km) and mean motion (rad/s). */
export function orbitRadius(spec: OrbitSpec): number {
  return EARTH_MEAN_RADIUS + spec.altitudeKm;
}
export function meanMotion(spec: OrbitSpec): number {
  return Math.sqrt(EARTH.gm / orbitRadius(spec) ** 3);
}

/**
 * The circular orbit's frame at time t, in Earth-centred inertial axes (Earth's own spin ignored):
 * the direction of travel, the orbit normal and the radial direction. The scene's world axes are
 * this frame at t = 0: x along the direction of travel, y along the orbit normal, z radial (up).
 */
export function circularOrbitFrame(spec: OrbitSpec, t: number): { along: V3; normal: V3; radial: V3 } {
  const deg = Math.PI / 180;
  const i = spec.inclinationDeg * deg;
  const lat = spec.startLatDeg * deg;
  const u0 = Math.asin(Math.min(1, Math.sin(lat) / Math.sin(i)));
  const node = spec.startLonDeg * deg - Math.atan2(Math.cos(i) * Math.sin(u0), Math.cos(u0));
  const u = u0 + meanMotion(spec) * t;
  // Rotate the in-plane vector (a, b) by the inclination about x, then by the node about z.
  const inPlane = (a: number, b: number): V3 => {
    const [p, q, w] = [a, b * Math.cos(i), b * Math.sin(i)];
    return [p * Math.cos(node) - q * Math.sin(node), p * Math.sin(node) + q * Math.cos(node), w];
  };
  const radial = inPlane(Math.cos(u), Math.sin(u));
  const along = inPlane(-Math.sin(u), Math.cos(u));
  return { along, normal: vcross(radial, along), radial };
}

export interface OrbitOptions {
  /** Earth's equatorial bulge, on the chief and in each body's differential gravity. */
  useJ2: boolean;
  /** The torque from gravity varying across each body. */
  useGravityGradient: boolean;
}

/** One stretch of constant orbital forces, and the momentum they add per second at its start. */
interface ForceInterval {
  start: number;
  /** Σ forces (N), Σ lever arm × force about the system's centre of mass, and Σ pure torques (N·m). */
  force: V3;
  leverTorque: V3;
  pureTorque: V3;
}

/**
 * Orbital mechanics for a MuJoCo model. `update` puts every body's differential gravity and
 * gravity-gradient torque into xfrc_applied (MuJoCo applies the force at the body's centre of mass),
 * where they stay until the next update: once per physics step, or every few steps, since they
 * change by about a millionth per millisecond. `afterStep` keeps the clock; each update first brings
 * the chief's orbit up to date, in one RK4 step.
 *
 * It also keeps account of the momentum the orbital terms add, so the conservation check can become
 * a balance: everything the spacecraft's momentum gains or loses has to be theirs.
 *
 * The chief rides at a fixed point of the world frame: by default the system's centre of mass at
 * reset, so the spacecraft as a whole stays put and only the parts' motions relative to it show.
 */
export class OrbitalCoupling {
  enabled = false;
  /** The chief's position and velocity relative to Earth's centre, in the world's axes (km, km/s). */
  R: V3 = [0, 0, 0];
  V: V3 = [0, 0, 0];
  /** Seconds on orbit since reset. */
  t = 0;
  /** Earth's spin axis, in the world's axes. */
  readonly pole: V3;
  /** Mean motion (rad/s). */
  readonly n: number;
  /** Where the chief sits in the world frame (m). */
  private origin: V3 = [0, 0, 0];
  /** Time the chief's R and V are for. */
  private chiefTime = 0;
  private readonly lastForce: Float64Array;
  /** Momentum added by the intervals already finished: N·s, and N·m·s about the system's centre of mass. */
  private closed: { linear: V3; angular: V3 } = { linear: [0, 0, 0], angular: [0, 0, 0] };
  /** The interval in progress, if any. */
  private open: ForceInterval | null = null;

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    readonly spec: OrbitSpec,
    readonly options: OrbitOptions = { useJ2: true, useGravityGradient: true },
  ) {
    // Earth's axis is the inertial z axis; in world axes that's each world axis's z component.
    const { along, normal, radial } = circularOrbitFrame(spec, 0);
    this.pole = [along[2], normal[2], radial[2]];
    this.n = meanMotion(spec);
    this.lastForce = new Float64Array(3 * model.nbody);
  }

  /**
   * Back to the start of the orbit: the chief on its circular orbit, directly "above" the world
   * origin's Earth point (radial = world z, travelling along world x). `origin` is where the chief
   * sits in the world frame; by default the system's centre of mass as it is now.
   */
  reset(data: MjData, origin?: V3): void {
    const r = orbitRadius(this.spec);
    this.R = [0, 0, r];
    this.V = [Math.sqrt(EARTH.gm / r), 0, 0];
    this.t = 0;
    this.chiefTime = 0;
    this.closed = { linear: [0, 0, 0], angular: [0, 0, 0] };
    this.open = null;
    if (origin) this.origin = origin;
    else {
      this.mj.mj_kinematics(this.model, data);
      this.mj.mj_comPos(this.model, data);
      const com = data.subtree_com;
      this.origin = [com[0], com[1], com[2]];
    }
    this.clearForces(data);
  }

  /** Turns the orbital terms on or off (off clears their forces). Takes effect from the next step. */
  setEnabled(data: MjData, on: boolean): void {
    if (!on && this.open) {
      this.closed = this.impulse();
      this.open = null;
    }
    this.enabled = on;
    if (!on) this.clearForces(data);
  }

  /**
   * Momentum the orbital forces and torques have added since reset, as of now (the chief's clock):
   * N·s, and N·m·s about the system's centre of mass. The interval in progress counts pro rata.
   */
  impulse(): { linear: V3; angular: V3 } {
    if (!this.open) return { linear: [...this.closed.linear], angular: [...this.closed.angular] };
    const elapsed = this.t - this.open.start;
    return {
      linear: vadd(this.closed.linear, vscale(this.open.force, elapsed)),
      angular: vadd(this.closed.angular, vscale(vadd(this.open.leverTorque, this.open.pureTorque), elapsed)),
    };
  }

  /** Where the chief sits in the world frame (m). */
  get chiefOffset(): V3 {
    return this.origin;
  }

  /** The chief's LVLH frame now, in world axes. */
  frame(): LvlhFrame {
    this.advanceChief();
    return lvlhFrame(this.R, this.V);
  }

  /**
   * Fresh positions, then each body's differential gravity and gravity-gradient torque, to hold until
   * the next update. Closes the books on the previous interval: its forces were constant, but the
   * lever arms to the centre of mass moved, so the momentum they added is taken with the lever arms
   * at both ends (the trapezoid rule).
   */
  update(data: MjData): void {
    if (!this.enabled) return;
    this.advanceChief();
    const { mj, model } = this;
    mj.mj_kinematics(model, data);
    mj.mj_comPos(model, data);
    const xipos = data.xipos;
    const ximat = data.ximat;
    const com = data.subtree_com;
    const c: V3 = [com[0], com[1], com[2]];
    const mass = model.body_mass;
    const inertia = model.body_inertia;
    const xfrc = data.xfrc_applied;
    const { useJ2, useGravityGradient } = this.options;
    const J = new Float64Array(9);
    const previous = this.open;
    let endLeverTorque: V3 = [0, 0, 0];
    let force: V3 = [0, 0, 0];
    let leverTorque: V3 = [0, 0, 0];
    let pureTorque: V3 = [0, 0, 0];

    for (let b = 1; b < model.nbody; b++) {
      const m = mass[b];
      if (m <= 0) continue;
      const p: V3 = [xipos[3 * b], xipos[3 * b + 1], xipos[3 * b + 2]];
      const lever = vsub(p, c);
      if (previous) {
        const last: V3 = [this.lastForce[3 * b], this.lastForce[3 * b + 1], this.lastForce[3 * b + 2]];
        endLeverTorque = vadd(endLeverTorque, vcross(lever, last));
      }
      const rho = vscale(vsub(p, this.origin), 1e-3); // km
      const f = vscale(relativeAccel(rho, this.R, useJ2, this.pole), m * 1e3); // N
      let torque: V3 = [0, 0, 0];
      if (useGravityGradient) {
        // Inertia in world axes: Q diag(I) Qᵀ, with Q the world-from-principal-axes rotation.
        for (let row = 0; row < 3; row++) {
          for (let col = 0; col < 3; col++) {
            let sum = 0;
            for (let k = 0; k < 3; k++) sum += ximat[9 * b + 3 * row + k] * inertia[3 * b + k] * ximat[9 * b + 3 * col + k];
            J[3 * row + col] = sum;
          }
        }
        torque = gravityGradientTorque(vadd(this.R, rho), J);
      }
      xfrc.set([...f, ...torque], 6 * b);
      this.lastForce.set(f, 3 * b);
      force = vadd(force, f);
      leverTorque = vadd(leverTorque, vcross(lever, f));
      pureTorque = vadd(pureTorque, torque);
    }

    if (previous) {
      const length = this.t - previous.start;
      const lever = vscale(vadd(previous.leverTorque, endLeverTorque), length / 2);
      this.closed = {
        linear: vadd(this.closed.linear, vscale(previous.force, length)),
        angular: vadd(this.closed.angular, vadd(lever, vscale(previous.pureTorque, length))),
      };
    }
    this.open = { start: this.t, force, leverTorque, pureTorque };
  }

  /** After each physics step: the clock moves on. */
  afterStep(dt: number): void {
    if (this.enabled) this.t += dt;
  }

  /** Brings the chief's orbit up to the clock, in one RK4 step. */
  advanceChief(): void {
    const dt = this.t - this.chiefTime;
    if (dt <= 0) return;
    const next = propagateRk4(this.R, this.V, dt, this.options.useJ2, this.pole);
    this.R = next.R;
    this.V = next.V;
    this.chiefTime = this.t;
  }

  private clearForces(data: MjData): void {
    data.xfrc_applied.fill(0);
  }
}
