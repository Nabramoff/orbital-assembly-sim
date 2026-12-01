import type { MjData, MjModel, Mujoco } from './mujoco';

export const ARM_JOINTS = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'j7'] as const;
export const WHEELS = ['rw_x', 'rw_y', 'rw_z'] as const;

type ObjType = 'mjOBJ_BODY' | 'mjOBJ_JOINT' | 'mjOBJ_ACTUATOR' | 'mjOBJ_GEOM';

function requireId(mj: Mujoco, model: MjModel, type: ObjType, name: string): number {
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
  /** qpos addresses of the arm joints. */
  readonly armQpos: readonly number[];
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
    const qposAdr = model.jnt_qposadr;
    this.armQpos = ARM_JOINTS.map((j) => qposAdr[requireId(mj, model, 'mjOBJ_JOINT', j)]);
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
