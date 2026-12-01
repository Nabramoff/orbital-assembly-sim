import * as THREE from 'three';
import type { MjData, MjModel, Mujoco } from '../sim/mujoco';
import { metricUvs } from './materials';

/**
 * Three.js mirror of MuJoCo's bodies. Each body gets a group holding meshes built from its geoms;
 * every frame `sync` copies body poses out of MuJoCo, which stays the only source of truth.
 */
export class BodyMirror {
  readonly root = new THREE.Group();
  private readonly groups: THREE.Group[] = [];
  private readonly frames: THREE.Object3D[] = [];

  /**
   * `frames` maps body names to the length of their axis triad (m); omitted, every body gets 0.8 m.
   * `materials` maps MuJoCo material names to Three.js materials; geoms without one use their rgba.
   */
  constructor(
    mj: Mujoco,
    model: MjModel,
    options: { frames?: Readonly<Record<string, number>>; materials?: Readonly<Record<string, THREE.Material>> } = {},
  ) {
    const bodyObj = mj.mjtObj.mjOBJ_BODY.value;
    const geomObj = mj.mjtObj.mjOBJ_GEOM.value;
    const matObj = mj.mjtObj.mjOBJ_MATERIAL.value;

    for (let b = 0; b < model.nbody; b++) {
      const group = new THREE.Group();
      group.name = mj.mj_id2name(model, bodyObj, b) || `body ${b}`;
      const length = options.frames ? options.frames[group.name] : 0.8;
      if (b > 0 && length) {
        const frame = frameTriad(length);
        group.add(frame);
        this.frames.push(frame);
      }
      this.groups.push(group);
      this.root.add(group);
    }

    // Typed-array views into WASM memory: read them here, don't keep them (memory growth detaches them).
    const type = model.geom_type;
    const size = model.geom_size;
    const pos = model.geom_pos;
    const quat = model.geom_quat;
    const rgba = model.geom_rgba;
    const bodyId = model.geom_bodyid;
    const geomGroup = model.geom_group;
    const matId = model.geom_matid;

    for (let g = 0; g < model.ngeom; g++) {
      if (geomGroup[g] >= 3) continue; // by MuJoCo convention, groups 3+ are hidden (collision-only)
      const geometry = geomGeometry(mj, type[g], size[3 * g], size[3 * g + 1], size[3 * g + 2]);
      if (!geometry) continue;
      metricUvs(geometry);
      const named = matId[g] >= 0 ? options.materials?.[mj.mj_id2name(model, matObj, matId[g])] : undefined;
      const alpha = rgba[4 * g + 3];
      // Each mesh gets its own copy (textures stay shared), so effects like x-ray stay local.
      const material = named
        ? named.clone()
        : new THREE.MeshStandardMaterial({
            color: new THREE.Color().setRGB(rgba[4 * g], rgba[4 * g + 1], rgba[4 * g + 2], THREE.SRGBColorSpace),
            roughness: 0.85,
            metalness: 0.05,
            transparent: alpha < 1,
            opacity: alpha,
          });
      const mesh = new THREE.Mesh(geometry, material);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.name = mj.mj_id2name(model, geomObj, g) || `geom ${g}`;
      mesh.position.set(pos[3 * g], pos[3 * g + 1], pos[3 * g + 2]);
      mesh.quaternion.set(quat[4 * g + 1], quat[4 * g + 2], quat[4 * g + 3], quat[4 * g]);
      this.groups[bodyId[g]].add(mesh);
    }
  }

  /** Copies body positions and orientations (MuJoCo quaternions are w, x, y, z) into the scene graph. */
  sync(data: MjData): void {
    const xpos = data.xpos;
    const xquat = data.xquat;
    for (let b = 1; b < this.groups.length; b++) {
      const group = this.groups[b];
      group.position.set(xpos[3 * b], xpos[3 * b + 1], xpos[3 * b + 2]);
      group.quaternion.set(xquat[4 * b + 1], xquat[4 * b + 2], xquat[4 * b + 3], xquat[4 * b]);
    }
  }

  /** The meshes drawn for the named body's geoms. */
  meshes(name: string): THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>[] {
    return this.group(name).children.filter((c): c is THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial> => c instanceof THREE.Mesh);
  }

  /** The group that mirrors the named body. */
  group(name: string): THREE.Group {
    const group = this.groups.find((g) => g.name === name);
    if (!group) throw new Error(`No body named "${name}" in the scene`);
    return group;
  }

  set showFrames(visible: boolean) {
    for (const frame of this.frames) frame.visible = visible;
  }
}

function geomGeometry(mj: Mujoco, type: number, s0: number, s1: number, s2: number): THREE.BufferGeometry | null {
  const G = mj.mjtGeom;
  switch (type) {
    case G.mjGEOM_BOX.value:
      return new THREE.BoxGeometry(2 * s0, 2 * s1, 2 * s2);
    case G.mjGEOM_SPHERE.value:
      return new THREE.SphereGeometry(s0, 32, 16);
    case G.mjGEOM_ELLIPSOID.value:
      return new THREE.SphereGeometry(1, 32, 16).scale(s0, s1, s2);
    case G.mjGEOM_CAPSULE.value: // MuJoCo's axis is local z; Three.js builds along y
      return new THREE.CapsuleGeometry(s0, 2 * s1, 8, 24).rotateX(Math.PI / 2);
    case G.mjGEOM_CYLINDER.value:
      return new THREE.CylinderGeometry(s0, s0, 2 * s1, 32).rotateX(Math.PI / 2);
    default:
      return null; // planes, height fields and meshes aren't needed yet
  }
}

/** Body-frame axes (x red, y green, z blue), drawn on top so they read through the hull. */
function frameTriad(length: number): THREE.LineSegments {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute(
    'position',
    new THREE.Float32BufferAttribute([0, 0, 0, length, 0, 0, 0, 0, 0, 0, length, 0, 0, 0, 0, 0, 0, length], 3),
  );
  const x = [0.92, 0.36, 0.3];
  const y = [0.45, 0.85, 0.45];
  const z = [0.36, 0.56, 0.96];
  geometry.setAttribute('color', new THREE.Float32BufferAttribute([...x, ...x, ...y, ...y, ...z, ...z], 3));
  const material = new THREE.LineBasicMaterial({ vertexColors: true, depthTest: false, transparent: true, toneMapped: false });
  const lines = new THREE.LineSegments(geometry, material);
  lines.renderOrder = 10;
  return lines;
}
