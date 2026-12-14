import { DEFAULT_PROFILE } from './profile';
import { qrotate, vadd, vcross, vdot, vnorm, vscale, type Quat, type V3 } from '../math';
import type { Jog } from '../sim/session';

/** Which way the move keys steer: by the main view, or along the tool (F switches). */
export type SteerFrame = 'view' | 'tool';

/**
 * The axes the move keys steer along, in the world frame, and the tool's own axes, which the turn
 * keys always turn about. The keyboard and the coach both use this, so what the coach tells you to
 * press is what the keys will do.
 */
export interface SteerBasis {
  frame: SteerFrame;
  /** D and A move along ±right, E and Q along ±up, W and S along ±forward. */
  right: V3;
  up: V3;
  forward: V3;
  /** The tool target's axes: J L turn about x, I K about y, U O about z. */
  toolX: V3;
  toolY: V3;
  toolZ: V3;
}

/** Jog speeds: normal and with Shift held (the motion profile caps the arm at the same speed). */
export const MOVE_SPEED = { normal: DEFAULT_PROFILE.speed, fine: DEFAULT_PROFILE.speed / 4 }; // m/s
export const TURN_SPEED = { normal: (20 * Math.PI) / 180, fine: (5 * Math.PI) / 180 }; // rad/s

/**
 * The steering axes for a frame. Along the tool, they're the tool camera's: right is the tool's y,
 * up its x, forward its z. By the view they're kept level: W and S along the ground track of where
 * the camera looks, A and D square to it, Q and E straight down and up, however steeply the camera
 * looks down. `camera` is the main camera's world matrix (three.js column-major elements).
 */
export function steerBasis(frame: SteerFrame, toolQuat: Quat, camera: ArrayLike<number>): SteerBasis {
  const toolX = qrotate(toolQuat, [1, 0, 0]);
  const toolY = qrotate(toolQuat, [0, 1, 0]);
  const toolZ = qrotate(toolQuat, [0, 0, 1]);
  if (frame === 'tool') return { frame, right: toolY, up: toolX, forward: toolZ, toolX, toolY, toolZ };
  // Columns of the camera's rotation: right (0-2), up (4-6), back (8-10).
  let forward: V3 = [-camera[8], -camera[9], 0];
  if (vnorm(forward) < 0.2) forward = [camera[4], camera[5], 0]; // looking straight down: the top of the screen is forward
  forward = vscale(forward, 1 / vnorm(forward));
  return { frame, right: vcross(forward, [0, 0, 1]), up: [0, 0, 1], forward, toolX, toolY, toolZ };
}

/**
 * What held keys ask of the tool target: `move` along the steering axes (right, up, forward) and
 * `turn` about the tool's axes, each −1..1, at fine or normal speed.
 */
export function jogFor(basis: SteerBasis, move: V3, turn: V3, fine: boolean): Jog {
  let linear: V3 = vadd(vadd(vscale(basis.right, move[0]), vscale(basis.up, move[1])), vscale(basis.forward, move[2]));
  const n = vnorm(linear);
  if (n > 1) linear = vscale(linear, 1 / n);
  return {
    linear: vscale(linear, fine ? MOVE_SPEED.fine : MOVE_SPEED.normal),
    angular: vscale(turn, fine ? TURN_SPEED.fine : TURN_SPEED.normal),
  };
}

/** A world-frame motion as amounts along the steering axes: right, up, forward. */
export const inBasis = (basis: SteerBasis, v: V3): V3 => [vdot(v, basis.right), vdot(v, basis.up), vdot(v, basis.forward)];

/** A world-frame rotation vector as turns about the tool's axes: x, y, z. */
export const inToolAxes = (basis: SteerBasis, r: V3): V3 => [vdot(r, basis.toolX), vdot(r, basis.toolY), vdot(r, basis.toolZ)];
