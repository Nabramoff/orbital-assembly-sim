import * as THREE from 'three';

/**
 * Spacecraft hardware materials, keyed by the MuJoCo material name a geom uses in the MJCF
 * (`<geom material="mli_gold">`). Textures are generated here, so nothing extra is downloaded.
 * Geometry UVs are in metres (see `metricUvs`), so one texture scale works on every part.
 */
export function hardwareMaterials(): Record<string, THREE.Material> {
  const foil = foilNormalMap();
  foil.repeat.set(1 / 0.35, 1 / 0.35); // one tile per 35 cm of foil
  const cells = solarCellTexture();
  cells.repeat.set(1 / 0.62, 1 / 0.62); // 4 × 4 cells of 15.5 cm per tile

  const standard = (p: THREE.MeshStandardMaterialParameters) => new THREE.MeshStandardMaterial(p);
  return {
    // Multi-layer insulation: aluminised Kapton, crinkled.
    mli_gold: standard({ color: srgb(0xd0a04c), metalness: 0.9, roughness: 0.5, normalMap: foil, normalScale: new THREE.Vector2(0.28, 0.28) }),
    mli_silver: standard({ color: srgb(0xc6cbd3), metalness: 0.85, roughness: 0.46, normalMap: foil, normalScale: new THREE.Vector2(0.24, 0.24) }),
    paint_white: standard({ color: srgb(0xdedcd5), metalness: 0, roughness: 0.62 }),
    anodized_dark: standard({ color: srgb(0x2a2b30), metalness: 0.55, roughness: 0.42 }),
    aluminum: standard({ color: srgb(0xb8bbc1), metalness: 1, roughness: 0.36 }),
    gold_anodized: standard({ color: srgb(0xb5893f), metalness: 0.85, roughness: 0.33 }),
    black: standard({ color: srgb(0x0d0d10), metalness: 0.1, roughness: 0.7 }),
    // Grab handles: painted safety yellow, like the handrails on a space station.
    handrail_yellow: standard({ color: srgb(0xf2b21b), metalness: 0.1, roughness: 0.45 }),
    // The claw's fingertip pads (src/render/claw.ts): bright rubber, so the closing fingers show.
    grip_pad: standard({ color: srgb(0xf0502a), metalness: 0, roughness: 0.7 }),
    // The claw camera's lens: dark, coated glass.
    lens_glass: standard({ color: srgb(0x1a2236), metalness: 0.9, roughness: 0.06 }),
    solar_cells: new THREE.MeshPhysicalMaterial({ map: cells, metalness: 0.25, roughness: 0.32, clearcoat: 1, clearcoatRoughness: 0.06 }),
  };
}

const srgb = (hex: number) => new THREE.Color().setHex(hex, THREE.SRGBColorSpace);

/**
 * Replaces a geometry's UVs with metric ones: each vertex is projected onto the plane facing its
 * normal's dominant axis, so a texture repeats at the same physical size on every face and part.
 */
export function metricUvs(geometry: THREE.BufferGeometry): THREE.BufferGeometry {
  const pos = geometry.getAttribute('position');
  const nrm = geometry.getAttribute('normal');
  if (!pos || !nrm) return geometry;
  const uv = new Float32Array(pos.count * 2);
  for (let i = 0; i < pos.count; i++) {
    const ax = Math.abs(nrm.getX(i)), ay = Math.abs(nrm.getY(i)), az = Math.abs(nrm.getZ(i));
    const [u, v] = ax >= ay && ax >= az ? [pos.getY(i), pos.getZ(i)] : ay >= az ? [pos.getX(i), pos.getZ(i)] : [pos.getX(i), pos.getY(i)];
    uv[2 * i] = u;
    uv[2 * i + 1] = v;
  }
  geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  return geometry;
}

/**
 * Crinkled foil: a tiling cellular pattern where every cell is a randomly tilted facet, so the normal
 * map reads as creased sheet. Seeds sit one per grid cell (jittered), which keeps the search local.
 */
function foilNormalMap(size = 512, grid = 20, seed = 11): THREE.CanvasTexture {
  const rand = mulberry32(seed);
  const cell = size / grid;
  const seeds: { x: number; y: number; gx: number; gy: number }[] = [];
  for (let j = 0; j < grid; j++) {
    for (let i = 0; i < grid; i++) {
      const tilt = 0.25 + 0.55 * rand();
      const dir = rand() * Math.PI * 2;
      seeds.push({ x: (i + rand()) * cell, y: (j + rand()) * cell, gx: Math.cos(dir) * tilt, gy: Math.sin(dir) * tilt });
    }
  }
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const ctx = canvas.getContext('2d')!;
  const img = ctx.createImageData(size, size);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const ci = Math.floor(x / cell);
      const cj = Math.floor(y / cell);
      let best = Infinity;
      let gx = 0;
      let gy = 0;
      for (let dj = -1; dj <= 1; dj++) {
        for (let di = -1; di <= 1; di++) {
          const ni = (ci + di + grid) % grid;
          const nj = (cj + dj + grid) % grid;
          const s = seeds[nj * grid + ni];
          // Wrap so the texture tiles seamlessly.
          const sx = s.x + (ci + di - ni) * cell;
          const sy = s.y + (cj + dj - nj) * cell;
          const d = (x - sx) ** 2 + (y - sy) ** 2;
          if (d < best) {
            best = d;
            gx = s.gx;
            gy = s.gy;
          }
        }
      }
      const fine = (rand() - 0.5) * 0.06; // a little grain
      const n = new THREE.Vector3(-gx + fine, -gy + fine, 1).normalize();
      const k = 4 * (y * size + x);
      img.data[k] = (n.x * 0.5 + 0.5) * 255;
      img.data[k + 1] = (n.y * 0.5 + 0.5) * 255;
      img.data[k + 2] = (n.z * 0.5 + 0.5) * 255;
      img.data[k + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.NoColorSpace;
  return texture;
}

/** Solar cells: 4 × 4 dark-blue cells with clipped corners, fine fingers and two busbars each. */
function solarCellTexture(size = 512): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const g = canvas.getContext('2d')!;
  g.fillStyle = '#c9ccd2'; // substrate between cells
  g.fillRect(0, 0, size, size);
  const n = 4;
  const pitch = size / n;
  const gap = 5;
  const clip = 14;
  for (let j = 0; j < n; j++) {
    for (let i = 0; i < n; i++) {
      const x0 = i * pitch + gap / 2;
      const y0 = j * pitch + gap / 2;
      const w = pitch - gap;
      const grad = g.createLinearGradient(x0, y0, x0 + w, y0 + w);
      grad.addColorStop(0, '#16285a');
      grad.addColorStop(1, '#0c1838');
      g.fillStyle = grad;
      g.beginPath();
      g.moveTo(x0 + clip, y0);
      g.lineTo(x0 + w - clip, y0);
      g.lineTo(x0 + w, y0 + clip);
      g.lineTo(x0 + w, y0 + w - clip);
      g.lineTo(x0 + w - clip, y0 + w);
      g.lineTo(x0 + clip, y0 + w);
      g.lineTo(x0, y0 + w - clip);
      g.lineTo(x0, y0 + clip);
      g.closePath();
      g.fill();
      g.strokeStyle = 'rgba(150,165,200,0.18)'; // fingers
      g.lineWidth = 1;
      for (let y = y0 + 6; y < y0 + w; y += 6) {
        g.beginPath();
        g.moveTo(x0 + 2, y);
        g.lineTo(x0 + w - 2, y);
        g.stroke();
      }
      g.fillStyle = 'rgba(205,210,220,0.75)'; // busbars
      g.fillRect(x0 + w * 0.3, y0 + 2, 3, w - 4);
      g.fillRect(x0 + w * 0.7, y0 + 2, 3, w - 4);
    }
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
