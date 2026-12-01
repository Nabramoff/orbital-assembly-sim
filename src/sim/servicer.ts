import type { MjData, MjModel, Mujoco } from './mujoco';

export const ARM_JOINTS = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'j7'] as const;
export const WHEELS = ['rw_x', 'rw_y', 'rw_z'] as const;

type ObjType = 'mjOBJ_BODY' | 'mjOBJ_JOINT' | 'mjOBJ_ACTUATOR' | 'mjOBJ_GEOM' | 'mjOBJ_SITE' | 'mjOBJ_EQUALITY';

export function requireId(mj: Mujoco, model: MjModel, type: ObjType, name: string): number {
  const id = mj.mj_name2id(model, mj.mjtObj[type].value, name);
  if (id < 0) throw new Error(`The model has no ${type.slice(6).toLowerCase()} named "${name}"`);
  return id;
}

/** Where the servicer's parts live in the compiled model, looked up once by name. */
export class Servicer {
  /** Body ids. */
  readonly bus: number;
  readonly armRoot: number;
  readonly wheelBodies: readonly number[];
  /** Actuator ids: arm servos (ctrl = target angle, rad) and wheel motors (ctrl = torque, N·m). */
  readonly armActuators: readonly number[];
  readonly wheelActuators: readonly number[];
  /** qpos and dof addresses of the arm joints, and their ranges (rad; ±Infinity for the continuous tool roll). */
  readonly armQpos: readonly number[];
  readonly armDofs: readonly number[];
  readonly armRange: readonly (readonly [number, number])[];
  /** The last link (it carries the end effector), the shoulder link, and the tool and seat sites. */
  readonly endLink: number;
  readonly shoulder: number;
  readonly toolSite: number;
  readonly seatSite: number;
  /** First dof of the bus free joint: vx vy vz (world), then wx wy wz (bus frame). */
  readonly busDof: number;
  /** Half sizes of the bus box (m). */
  readonly busHalfSize: readonly [number, number, number];

  constructor(mj: Mujoco, model: MjModel) {
    this.bus = requireId(mj, model, 'mjOBJ_BODY', 'bus');
    this.armRoot = requireId(mj, model, 'mjOBJ_BODY', 'link1');
    this.wheelBodies = WHEELS.map((w) => requireId(mj, model, 'mjOBJ_BODY', w));
    this.armActuators = ARM_JOINTS.map((j) => requireId(mj, model, 'mjOBJ_ACTUATOR', j));
    this.wheelActuators = WHEELS.map((w) => requireId(mj, model, 'mjOBJ_ACTUATOR', w));
    const armJoints = ARM_JOINTS.map((j) => requireId(mj, model, 'mjOBJ_JOINT', j));
    const qposAdr = model.jnt_qposadr;
    const dofAdr = model.jnt_dofadr;
    const range = model.jnt_range;
    this.armQpos = armJoints.map((j) => qposAdr[j]);
    this.armDofs = armJoints.map((j) => dofAdr[j]);
    // A joint without limits (the continuous tool roll) gets an infinite range.
    this.armRange = armJoints.map((j) => (model.jnt_limited[j] ? ([range[2 * j], range[2 * j + 1]] as const) : ([-Infinity, Infinity] as const)));
    this.endLink = requireId(mj, model, 'mjOBJ_BODY', 'link7');
    this.shoulder = requireId(mj, model, 'mjOBJ_BODY', 'link2');
    this.toolSite = requireId(mj, model, 'mjOBJ_SITE', 'tool');
    this.seatSite = requireId(mj, model, 'mjOBJ_SITE', 'seat');
    this.busDof = model.jnt_dofadr[requireId(mj, model, 'mjOBJ_JOINT', 'bus')];
    const g = requireId(mj, model, 'mjOBJ_GEOM', 'bus');
    const size = model.geom_size;
    this.busHalfSize = [size[3 * g], size[3 * g + 1], size[3 * g + 2]];
  }

  /** Current arm joint angles (rad). */
  armAngles(data: MjData, out: number[] = new Array(ARM_JOINTS.length)): number[] {
    const qpos = data.qpos;
    for (let j = 0; j < this.armQpos.length; j++) out[j] = qpos[this.armQpos[j]];
    return out;
  }

  /** Current arm servo targets (rad). */
  armTargets(data: MjData, out: number[] = new Array(ARM_JOINTS.length)): number[] {
    const ctrl = data.ctrl;
    for (let j = 0; j < this.armActuators.length; j++) out[j] = ctrl[this.armActuators[j]];
    return out;
  }

  /** Writes arm servo targets (rad) into a ctrl view (`data.ctrl`). */
  setArmTargets(ctrl: Float64Array, targets: readonly number[]): void {
    for (let j = 0; j < this.armActuators.length; j++) ctrl[this.armActuators[j]] = targets[j];
  }

  /** Bus angular speed (rad/s). */
  busRate(data: MjData): number {
    const v = data.qvel;
    const d = this.busDof + 3;
    return Math.hypot(v[d], v[d + 1], v[d + 2]);
  }
}
