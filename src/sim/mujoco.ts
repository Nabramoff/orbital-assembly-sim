import loadMujocoModule, { type MainModule, type MjData, type MjModel } from '@mujoco/mujoco';

export type Mujoco = MainModule;
export type { MjData, MjModel };

let modulePromise: Promise<Mujoco> | null = null;

/**
 * Loads the MuJoCo WebAssembly module (once). In the browser, pass the URL the bundler gave the
 * .wasm file; in Node, leave it out and the module finds the file next to itself.
 */
export function loadMujoco(wasmUrl?: string): Promise<Mujoco> {
  modulePromise ??= loadMujocoModule(
    wasmUrl ? { locateFile: (file: string) => (file.endsWith('.wasm') ? wasmUrl : file) } : undefined,
  );
  return modulePromise;
}

/** MJCF files keyed by their path inside the models folder, e.g. "scene.xml". */
export type ModelFiles = Record<string, string>;

const MODEL_DIR = '/models';

/**
 * Writes every model file into MuJoCo's in-memory file system, so `<include file="..."/>` works the
 * same as on disk, then compiles `entry`. Throws with MuJoCo's error message if the XML is invalid.
 */
export function loadModel(mj: Mujoco, files: ModelFiles, entry: string): MjModel {
  for (const [relPath, text] of Object.entries(files)) {
    const path = `${MODEL_DIR}/${relPath}`;
    mj.FS.mkdirTree(path.slice(0, path.lastIndexOf('/')), 0o777);
    mj.FS.writeFile(path, text);
  }
  if (!(entry in files)) throw new Error(`Model file not found: models/${entry}`);
  const vfs = new mj.MjVFS();
  try {
    return mj.MjModel.from_xml_path(`${MODEL_DIR}/${entry}`, vfs);
  } finally {
    vfs.delete();
  }
}

/**
 * Recomputes positions, frames and velocities for the current qpos/qvel. After an RK4 step MuJoCo's
 * derived quantities belong to an intermediate stage; this brings them up to date. It touches nothing
 * that carries over between steps, so it doesn't change the trajectory.
 */
export function refreshKinematics(mj: Mujoco, model: MjModel, data: MjData): void {
  mj.mj_kinematics(model, data);
  mj.mj_comPos(model, data);
  mj.mj_comVel(model, data);
}

/** Resets to keyframe `key` (by name) if the model has it, else to the model's default pose. */
export function resetToKey(mj: Mujoco, model: MjModel, data: MjData, key?: string): void {
  const id = key ? mj.mj_name2id(model, mj.mjtObj.mjOBJ_KEY.value, key) : -1;
  if (id >= 0) mj.mj_resetDataKeyframe(model, data, id);
  else mj.mj_resetData(model, data);
  mj.mj_forward(model, data);
}
