import type { MjData, MjModel, Mujoco } from '../sim/mujoco';
import type { Servicer } from '../sim/servicer';
import { mat3ToQuat, qconj, qlog, qmul, readV3, solveSpd, vnorm, vsub, type Quat, type V3 } from '../math';

export interface IkSettings {
  /** Damping in the least-squares solve (m). Larger is steadier near stretched-out poses, but sloppier. */
  lambda: number;
  /** Length (m) that weighs 1 rad of orientation error against 1 m of position error. */
  rotScale: number;
  /** Fraction of the remaining error the command closes on each update. */
  gain: number;
  /** Largest change to any joint command in one update (rad). Caps how fast the arm can be asked to move. */
  maxStep: number;
  /** Pull toward the rest pose, using only the arm's spare (seventh) degree of freedom, per update. */
  restGain: number;
  /** Furthest a command may run ahead of the measured joint angle (rad), so a blocked arm doesn't wind up. */
  leash: number;
  /** Commands stay this far inside each joint's range (rad). */
  limitMargin: number;
}

/** Tuned for updates at 250 Hz: 0.0014 rad per update caps each joint at 0.35 rad/s (20°/s). */
export const DEFAULT_IK: IkSettings = {
  lambda: 0.02,
  rotScale: 0.25,
  gain: 0.2,
  maxStep: 0.0014,
  restGain: 0.002,
  leash: 0.15,
  limitMargin: 0.05,
};

export interface ToolError {
  /** Distance from the tool to the target (m). */
  position: number;
  /** Angle between the tool's orientation and the target's (rad). */
  angle: number;
}

/**
 * Inverse kinematics for the arm on a free-floating base. Each update solves, by damped least
 * squares, for a small change in the commanded joint angles that moves the tool toward a target
 * pose in the world frame, with the bus wherever it is right now. The servos then chase the command.
 * Because the bus pose is re-read every update, the command keeps correcting as the bus recoils,
 * so the tool converges on the target in inertial space.
 *
 * Kinematics are evaluated for the command (on a scratch copy of the state), not the measured arm,
 * so servo lag doesn't feed back into the solve and cause overshoot.
 */
export class ArmIk {
  /** Commanded joint angles (rad): feed these to the arm servos. */
  readonly command: number[];
  private readonly scratch: MjData;
  private readonly jacp;
  private readonly jacr;
  private readonly n: number;
  private readonly J: Float64Array;
  private readonly A = new Float64Array(36);
  private readonly rhs = new Float64Array(6);

  constructor(
    private readonly mj: Mujoco,
    private readonly model: MjModel,
    private readonly sv: Servicer,
    private readonly rest: readonly number[],
    private readonly settings: IkSettings = DEFAULT_IK,
  ) {
    this.n = sv.armDofs.length;
    this.command = new Array(this.n).fill(0);
    this.scratch = new mj.MjData(model);
    this.jacp = new mj.DoubleBuffer(3 * model.nv);
    this.jacr = new mj.DoubleBuffer(3 * model.nv);
    this.J = new Float64Array(6 * this.n);
  }

  /** Restarts the command from the arm's current servo targets. */
  sync(data: MjData): void {
    this.sv.armTargets(data, this.command);
  }

  /** Tool position and orientation for the commanded arm, with the bus where it is now. */
  commandedTool(data: MjData): { pos: V3; quat: Quat } {
    this.forward(data);
    const s = this.sv.toolSite;
    return { pos: readV3(this.scratch.site_xpos, 3 * s), quat: mat3ToQuat(this.scratch.site_xmat, 9 * s) };
  }

  /** One update of the command toward the target pose. Returns the error before the update. */
  update(data: MjData, targetPos: V3, targetQuat: Quat): ToolError {
    const { rotScale, gain, maxStep, restGain, leash, limitMargin } = this.settings;
    const n = this.n;
    const { pos, quat } = this.commandedTool(data);
    const ep = vsub(targetPos, pos);
    const er = qlog(qmul(targetQuat, qconj(quat))); // world-frame rotation from tool to target

    // Jacobian of the tool site for the arm joints: rows 0-2 linear, rows 3-5 angular (scaled).
    const nv = this.model.nv;
    this.mj.mj_jacSite(this.model, this.scratch, this.jacp, this.jacr, this.sv.toolSite);
    const jp: Float64Array = this.jacp.GetView();
    const jr: Float64Array = this.jacr.GetView();
    const J = this.J;
    for (let c = 0; c < n; c++) {
      const d = this.sv.armDofs[c];
      for (let r = 0; r < 3; r++) {
        J[r * n + c] = jp[r * nv + d];
        J[(r + 3) * n + c] = rotScale * jr[r * nv + d];
      }
    }

    // dq = Jᵀ (J Jᵀ + λ²I)⁻¹ e, plus a pull toward the rest pose projected into the null space.
    const e = [ep[0], ep[1], ep[2], rotScale * er[0], rotScale * er[1], rotScale * er[2]].map((x) => x * gain);
    const dq = this.dampedSolve(e);
    const z = this.command.map((q, j) => restGain * this.towardRest(j, q));
    const Jz = new Array(6).fill(0);
    for (let r = 0; r < 6; r++) for (let c = 0; c < n; c++) Jz[r] += J[r * n + c] * z[c];
    const back = this.dampedSolve(Jz);
    for (let j = 0; j < n; j++) dq[j] += z[j] - back[j];

    // Speed limit, then joint limits and the leash to the measured angles.
    const worst = Math.max(...dq.map(Math.abs)) / maxStep;
    const scale = worst > 1 ? 1 / worst : 1;
    const qpos = data.qpos;
    for (let j = 0; j < n; j++) {
      const [lo, hi] = this.sv.armRange[j];
      const measured = qpos[this.sv.armQpos[j]];
      let q = this.command[j] + dq[j] * scale;
      q = Math.min(Math.max(q, lo + limitMargin), hi - limitMargin);
      q = Math.min(Math.max(q, measured - leash), measured + leash);
      this.command[j] = q;
    }
    return { position: vnorm(ep), angle: vnorm(er) };
  }

  /** From a joint angle to its rest angle (rad); the shorter way round for a continuous joint. */
  private towardRest(j: number, q: number): number {
    const d = this.rest[j] - q;
    return Number.isFinite(this.sv.armRange[j][0]) ? d : d - 2 * Math.PI * Math.round(d / (2 * Math.PI));
  }

  /** Jᵀ (J Jᵀ + λ²I)⁻¹ v for the current Jacobian. */
  private dampedSolve(v: number[]): number[] {
    const n = this.n;
    const J = this.J;
    const A = this.A;
    const lambda2 = this.settings.lambda ** 2;
    for (let r = 0; r < 6; r++) {
      for (let c = 0; c <= r; c++) {
        let s = 0;
        for (let k = 0; k < n; k++) s += J[r * n + k] * J[c * n + k];
        A[r * 6 + c] = A[c * 6 + r] = s + (r === c ? lambda2 : 0);
      }
    }
    this.rhs.set(v);
    const y = solveSpd(A, this.rhs, 6);
    const out = new Array(n).fill(0);
    for (let c = 0; c < n; c++) for (let r = 0; r < 6; r++) out[c] += J[r * n + c] * y[r];
    return out;
  }

  /** Scratch state = live state with the arm at the command; then positions and frames. */
  private forward(data: MjData): void {
    const qpos = this.scratch.qpos;
    qpos.set(data.qpos);
    for (let j = 0; j < this.n; j++) qpos[this.sv.armQpos[j]] = this.command[j];
    this.mj.mj_kinematics(this.model, this.scratch);
    this.mj.mj_comPos(this.model, this.scratch);
  }

  dispose(): void {
    this.jacp.delete();
    this.jacr.delete();
    this.scratch.delete();
  }
}
