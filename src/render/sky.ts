import * as THREE from 'three';
import { EARTH_MEAN_RADIUS, circularOrbitFrame, orbitRadius, type OrbitSpec } from '../sim/orbit';

/** Kilometres: the far pass works at planetary scale, with the camera at the origin. */
const EARTH_RADIUS = EARTH_MEAN_RADIUS;

export interface SkyOptions {
  /** The orbit: altitude, inclination and starting point (which part of Earth is below). */
  orbit: OrbitSpec;
  /** Direction to the sun in the world frame (z up, away from Earth). */
  sunDirection: THREE.Vector3;
  /** URLs of the Earth day texture, tried in order (e.g. AVIF, then JPEG for older browsers). */
  earthTexture: string | readonly string[];
  /** Finer detail along the start of the orbit's ground track, multiplied into the day texture. */
  earthDetail?: EarthDetail;
  starCatalog: string;
}

/**
 * A strip of fine detail along a stretch of ground track (built by scripts/earthtool.swift). Each texel
 * holds 128 + 127 · log2(fine / globe) / range: how much brighter or darker the 500 m imagery is than
 * the day texture there. Its frame is the orbit's: u along the track from the ascending node, c across.
 */
export interface EarthDetail {
  image: string;
  inclinationDeg: number;
  nodeDeg: number;
  uStartDeg: number;
  uEndDeg: number;
  cStartDeg: number;
  cEndDeg: number;
  range: number;
}

/**
 * Everything far away, drawn in its own pass behind the spacecraft: the Earth (ray-traced per pixel
 * so its limb stays a perfect curve, with a soft terminator, ocean glint and an atmosphere glow),
 * the stars of the Yale Bright Star Catalogue, and the sun.
 *
 * World frame: z points up (away from Earth), x along the direction of travel, y along the orbit
 * normal, as they are at the start. The sun and the stars hold still (day/night and eclipse are for
 * later). In zero-g the Earth stays below and turns beneath at the real orbital rate. In orbit the
 * world frame doesn't rotate (as in the physics), so the Earth goes round instead: it sits wherever
 * the chief's orbit puts it, once round per orbit.
 */
export class Sky {
  readonly scene = new THREE.Scene();
  readonly camera = new THREE.PerspectiveCamera(40, 1, 1, 2e6);
  readonly sunDirection: THREE.Vector3;
  /** Unit vector from the spacecraft toward Earth's centre, in world axes. */
  readonly earthDirection = new THREE.Vector3(0, 0, -1);
  private readonly earth: THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>;
  private readonly orbit: OrbitSpec;
  private readonly radius: number; // km
  /** Star brightness: the camera is exposed for sunlit hardware, so stars are faint. */
  starGain = 1.1;
  /** Called once the Earth texture has loaded (e.g. to rebuild reflections). */
  onEarthLoaded: (() => void) | null = null;
  private starMaterial: THREE.ShaderMaterial | null = null;

  constructor(options: SkyOptions) {
    this.sunDirection = options.sunDirection.clone().normalize();
    this.orbit = options.orbit;
    this.radius = orbitRadius(options.orbit);

    this.earth = new THREE.Mesh(fullScreenTriangle(), earthMaterial(this.radius, this.sunDirection));
    this.earth.frustumCulled = false;
    this.earth.renderOrder = 2;
    bindRays(this.earth);
    this.scene.add(this.earth, sunGlare(this.sunDirection));
    this.setTime(0);

    const earthUrls = typeof options.earthTexture === 'string' ? [options.earthTexture] : options.earthTexture;
    loadFirst(earthUrls, (texture) => {
      texture.colorSpace = THREE.SRGBColorSpace;
      texture.anisotropy = 8;
      texture.wrapS = THREE.RepeatWrapping;
      this.earth.material.uniforms.uDay.value = texture;
      this.earth.material.uniforms.uHasTexture.value = 1;
      this.onEarthLoaded?.();
      if (options.earthDetail) this.loadDetail(options.earthDetail);
    });
    fetch(options.starCatalog)
      .then((r) => r.json())
      .then((catalog: { stars: [number, number, number, number][] }) => {
        const points = starPoints(catalog.stars, this.worldFromInertial(0));
        this.starMaterial = points.material as THREE.ShaderMaterial;
        this.starMaterial.uniforms.uGain.value = this.starGain;
        this.scene.add(points);
      })
      .catch((error) => console.warn('Star catalogue failed to load', error));
  }

  /**
   * Sim time (s). In zero-g, turns the Earth beneath the spacecraft at the orbital rate. In orbit,
   * pass the chief's position from Earth's centre (km, world axes): the Earth sits opposite it, and
   * keeps the orientation it started with, since the world frame doesn't rotate.
   */
  setTime(seconds: number, chief: readonly number[] | null = null): void {
    const uniforms = this.earth.material.uniforms;
    const center: THREE.Vector3 = uniforms.uCenter.value;
    if (chief) {
      center.set(-chief[0], -chief[1], -chief[2]);
      uniforms.uToEarth.value.setFromMatrix4(this.inertialFromWorld(0));
    } else {
      center.set(0, 0, -this.radius);
      uniforms.uToEarth.value.setFromMatrix4(this.inertialFromWorld(seconds));
    }
    this.earthDirection.copy(center).normalize();
    if (this.starMaterial) this.starMaterial.uniforms.uGain.value = this.starGain;
  }

  /** Points the far camera the same way as `camera` (position ignored: at this scale it's zero). */
  sync(camera: THREE.PerspectiveCamera): void {
    camera.updateMatrixWorld();
    camera.getWorldQuaternion(this.camera.quaternion);
    this.camera.fov = camera.fov;
    this.camera.aspect = camera.aspect;
    // A lens shift (the landing page frames the spacecraft off centre) moves the sky with it.
    const v = camera.view;
    if (v?.enabled) this.camera.setViewOffset(v.fullWidth, v.fullHeight, v.offsetX, v.offsetY, v.width, v.height);
    else this.camera.clearViewOffset();
    this.camera.updateProjectionMatrix();
    this.camera.updateMatrixWorld();
  }

  /**
   * Rotation from world axes to Earth-centred axes at time t. Columns: the direction of travel, the
   * orbit normal and the radial direction, for a circular orbit (Earth's own spin ignored).
   */
  private inertialFromWorld(t: number): THREE.Matrix4 {
    const { along, normal, radial } = circularOrbitFrame(this.orbit, t);
    return new THREE.Matrix4().makeBasis(new THREE.Vector3(...along), new THREE.Vector3(...normal), new THREE.Vector3(...radial));
  }

  private worldFromInertial(t: number): THREE.Matrix4 {
    return this.inertialFromWorld(t).transpose();
  }

  private loadDetail(detail: EarthDetail): void {
    new THREE.TextureLoader().load(
      detail.image,
      (texture) => {
        texture.format = THREE.RedFormat; // grey: one channel, a quarter of the memory
        texture.anisotropy = 8;
        const deg = Math.PI / 180;
        const inc = detail.inclinationDeg * deg;
        const node = detail.nodeDeg * deg;
        // Rows: toward the ascending node, 90° on along the orbit, the orbit normal (Earth axes).
        const a = new THREE.Vector3(Math.cos(node), Math.sin(node), 0);
        const b = new THREE.Vector3(-Math.cos(inc) * Math.sin(node), Math.cos(inc) * Math.cos(node), Math.sin(inc));
        const h = new THREE.Vector3().crossVectors(a, b);
        const u = this.earth.material.uniforms;
        u.uTrackFrame.value.set(a.x, a.y, a.z, b.x, b.y, b.z, h.x, h.y, h.z);
        u.uTrackRange.value.set(detail.uStartDeg, detail.uEndDeg, detail.cStartDeg, detail.cEndDeg).multiplyScalar(deg);
        u.uDetailRange.value = detail.range;
        u.uDetail.value = texture;
        u.uHasDetail.value = 1;
      },
      undefined,
      () => console.warn('Earth detail failed to load'),
    );
  }
}

/** Loads the first of `urls` the browser can decode. */
function loadFirst(urls: readonly string[], onLoad: (texture: THREE.Texture) => void): void {
  const [url, ...rest] = urls;
  if (!url) return;
  new THREE.TextureLoader().load(url, onLoad, undefined, () => {
    if (rest.length) loadFirst(rest, onLoad);
    else console.warn('Earth texture failed to load');
  });
}

function fullScreenTriangle(): THREE.BufferGeometry {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute([-1, -1, 0, 3, -1, 0, -1, 3, 0], 3));
  return g;
}

/** Ray-traced Earth and atmosphere, drawn as a full-screen pass. Units: km. */
function earthMaterial(orbitRadius: number, sun: THREE.Vector3): THREE.ShaderMaterial {
  return new THREE.ShaderMaterial({
    uniforms: {
      uDay: { value: null },
      uHasTexture: { value: 0 },
      uCenter: { value: new THREE.Vector3(0, 0, -orbitRadius) },
      uRadius: { value: EARTH_RADIUS },
      uSun: { value: sun },
      uToEarth: { value: new THREE.Matrix3() },
      uDetail: { value: null },
      uHasDetail: { value: 0 },
      uTrackFrame: { value: new THREE.Matrix3() },
      uTrackRange: { value: new THREE.Vector4(0, 1, 0, 1) },
      uDetailRange: { value: 1 },
      uInvProjection: { value: new THREE.Matrix4() },
      uCameraRotation: { value: new THREE.Matrix4() },
    },
    vertexShader: /* glsl */ `
      uniform mat4 uInvProjection;
      uniform mat4 uCameraRotation;
      varying vec3 vRay;
      void main() {
        vec4 view = uInvProjection * vec4(position.xy, 1.0, 1.0);
        vRay = (uCameraRotation * vec4(view.xyz / view.w, 0.0)).xyz;
        gl_Position = vec4(position.xy, 1.0, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      uniform sampler2D uDay;
      uniform float uHasTexture;
      uniform vec3 uCenter;
      uniform float uRadius;
      uniform vec3 uSun;
      uniform mat3 uToEarth;
      uniform sampler2D uDetail;
      uniform float uHasDetail;
      uniform mat3 uTrackFrame;
      uniform vec4 uTrackRange;
      uniform float uDetailRange;
      varying vec3 vRay;

      const float PI = 3.14159265;

      // Cubic B-spline filtering from four bilinear taps (Sigg and Hadwiger, GPU Gems 2 ch. 20).
      // From orbit the day texture is magnified ten times or more; bilinear filtering then shows each
      // texel as a diamond, which this blends away.
      vec3 bspline(sampler2D tex, vec2 uv, vec2 dx, vec2 dy) {
        vec2 size = vec2(textureSize(tex, 0));
        vec2 st = uv * size - 0.5;
        vec2 i = floor(st), f = st - i;
        vec2 f2 = f * f, f3 = f2 * f;
        vec2 w0 = (1.0 - 3.0 * f + 3.0 * f2 - f3) / 6.0;
        vec2 w1 = (4.0 - 6.0 * f2 + 3.0 * f3) / 6.0;
        vec2 w2 = (1.0 + 3.0 * f + 3.0 * f2 - 3.0 * f3) / 6.0;
        vec2 w3 = f3 / 6.0;
        vec2 g0 = w0 + w1, g1 = w2 + w3;
        vec2 p0 = (i - 0.5 + w1 / g0) / size;
        vec2 p1 = (i + 1.5 + w3 / g1) / size;
        return g0.y * (g0.x * textureGrad(tex, p0, dx, dy).rgb + g1.x * textureGrad(tex, vec2(p1.x, p0.y), dx, dy).rgb)
             + g1.y * (g0.x * textureGrad(tex, vec2(p0.x, p1.y), dx, dy).rgb + g1.x * textureGrad(tex, p1, dx, dy).rgb);
      }

      // Equirectangular lookup with derivatives taken from whichever of two seams is farther away,
      // so mip selection doesn't break along the date line.
      vec3 dayColour(vec3 n) {
        vec3 e = uToEarth * n;
        float lon = atan(e.y, e.x) / (2.0 * PI);
        float lat = asin(clamp(e.z, -1.0, 1.0)) / PI + 0.5;
        vec2 uvA = vec2(fract(lon + 0.5), lat);
        vec2 uvB = vec2(fract(lon + 1.0) - 0.5, lat);
        vec2 dxA = dFdx(uvA), dyA = dFdy(uvA), dxB = dFdx(uvB), dyB = dFdy(uvB);
        bool useB = dot(dxA, dxA) + dot(dyA, dyA) > dot(dxB, dxB) + dot(dyB, dyB);
        vec3 colour = bspline(uDay, uvA, useB ? dxB : dxA, useB ? dyB : dyA);
        if (uHasDetail > 0.5) {
          // The detail strip, in the orbit's frame: u along the ground track, c across it.
          vec3 t = uTrackFrame * e;
          vec2 uc = vec2(atan(t.y, t.x), asin(clamp(t.z, -1.0, 1.0)));
          vec2 st = (uc - uTrackRange.xz) / (uTrackRange.yw - uTrackRange.xz);
          vec2 fade = smoothstep(vec2(0.0), vec2(0.02, 0.1), st) * (1.0 - smoothstep(vec2(0.98, 0.9), vec2(1.0), st));
          float d = textureGrad(uDetail, st, dFdx(st), dFdy(st)).r;
          colour *= exp2((d * 255.0 - 128.0) / 127.0 * uDetailRange * fade.x * fade.y);
        }
        return colour;
      }

      void main() {
        vec3 rd = normalize(vRay);
        vec3 oc = -uCenter;
        float b = dot(oc, rd);
        float c = dot(oc, oc) - uRadius * uRadius;
        float disc = b * b - c;
        vec3 colour = vec3(0.0);
        float alpha = 0.0;

        // Closest approach of the ray to Earth's centre, for the limb glow.
        vec3 closest = rd * max(-b, 0.0) - uCenter;
        float altitude = length(closest) - uRadius;
        float sunAtLimb = dot(normalize(closest), uSun);

        if (disc > 0.0 && -b - sqrt(disc) > 0.0) {
          vec3 n = normalize(rd * (-b - sqrt(disc)) - uCenter);
          vec3 albedo = uHasTexture > 0.5 ? dayColour(n) : vec3(0.03, 0.07, 0.16);
          float ndl = dot(n, uSun);
          float day = smoothstep(-0.08, 0.12, ndl);
          vec3 lit = albedo * max(ndl, 0.0) * 2.6;
          // Sun glint on open water (dark, blue-dominant pixels).
          float water = smoothstep(0.01, 0.05, albedo.b - max(albedo.r, albedo.g)) * (1.0 - smoothstep(0.06, 0.18, dot(albedo, vec3(0.333))));
          float glint = pow(max(dot(n, normalize(uSun - rd)), 0.0), 180.0) * water * day;
          // Haze thickens toward the limb; blue in daylight, warm at the terminator.
          float mu = clamp(dot(n, -rd), 0.0, 1.0);
          vec3 hazeTint = mix(vec3(1.0, 0.45, 0.2), vec3(0.3, 0.52, 1.0), smoothstep(-0.02, 0.3, ndl));
          vec3 haze = hazeTint * pow(1.0 - mu, 2.5) * 0.55 * day;
          colour = lit + glint * vec3(1.6, 1.45, 1.25) + haze + albedo * 0.004;
          alpha = 1.0;
        } else {
          // Thin glowing shell above the limb, lit where the sun reaches it.
          float glow = exp(-max(altitude, 0.0) / 16.0) * smoothstep(-0.3, 0.15, sunAtLimb);
          vec3 tint = mix(vec3(1.0, 0.5, 0.22), vec3(0.32, 0.58, 1.0), smoothstep(-0.12, 0.25, sunAtLimb));
          colour = tint * glow * 0.85;
        }
        gl_FragColor = vec4(colour, alpha);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }`,
    depthTest: false,
    depthWrite: false,
    transparent: true,
    // Premultiplied: the planet (alpha 1) covers the stars; the glow (alpha 0) adds to them.
    blending: THREE.CustomBlending,
    blendSrc: THREE.OneFactor,
    blendDst: THREE.OneMinusSrcAlphaFactor,
  });
}

/** Keeps the Earth pass's view rays in step with whichever camera draws it (main, tool, cube). */
function bindRays(mesh: THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>): void {
  mesh.onBeforeRender = (_renderer, _scene, camera) => {
    const u = mesh.material.uniforms;
    u.uInvProjection.value.copy(camera.projectionMatrixInverse);
    u.uCameraRotation.value.extractRotation(camera.matrixWorld);
  };
}

/** Real stars: position from RA/Dec, size and brightness from magnitude, colour from temperature. */
function starPoints(stars: [number, number, number, number][], worldFromInertial: THREE.Matrix4): THREE.Points {
  const positions = new Float32Array(stars.length * 3);
  const colors = new Float32Array(stars.length * 3);
  const sizes = new Float32Array(stars.length);
  const v = new THREE.Vector3();
  const c = new THREE.Color();
  stars.forEach(([ra, dec, mag, kelvin], i) => {
    const a = THREE.MathUtils.degToRad(ra);
    const d = THREE.MathUtils.degToRad(dec);
    v.set(Math.cos(d) * Math.cos(a), Math.cos(d) * Math.sin(a), Math.sin(d)).applyMatrix4(worldFromInertial).multiplyScalar(1e5);
    positions.set([v.x, v.y, v.z], 3 * i);
    const flux = Math.pow(10, -0.4 * (mag - 1)); // 1 at magnitude 1
    blackbody(kelvin, c).multiplyScalar(Math.min(1.6, 0.25 + 0.75 * Math.sqrt(flux)));
    colors.set([c.r, c.g, c.b], 3 * i);
    sizes[i] = THREE.MathUtils.clamp(1.5 + 2.2 * Math.sqrt(flux), 1.5, 5);
  });
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geometry.setAttribute('size', new THREE.BufferAttribute(sizes, 1));
  const material = new THREE.ShaderMaterial({
    uniforms: { uGain: { value: 1.1 }, uPixelRatio: { value: Math.min(window.devicePixelRatio, 2) } },
    vertexShader: /* glsl */ `
      attribute float size;
      attribute vec3 color;
      varying vec3 vColor;
      uniform float uPixelRatio;
      void main() {
        vColor = color;
        gl_PointSize = size * uPixelRatio;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      varying vec3 vColor;
      uniform float uGain;
      void main() {
        float r = length(gl_PointCoord - 0.5) * 2.0;
        float a = smoothstep(1.0, 0.0, r);
        gl_FragColor = vec4(vColor * uGain * a * a, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }`,
    blending: THREE.AdditiveBlending,
    depthTest: false,
    depthWrite: false,
    transparent: true,
  });
  const points = new THREE.Points(geometry, material);
  points.frustumCulled = false;
  points.renderOrder = 1;
  return points;
}

/** The sun: a small hot core with a soft glare, far away along `direction`. */
function sunGlare(direction: THREE.Vector3): THREE.Sprite {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const g = canvas.getContext('2d')!;
  const gradient = g.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
  gradient.addColorStop(0, 'rgba(255,255,255,1)');
  gradient.addColorStop(0.06, 'rgba(255,250,240,1)');
  gradient.addColorStop(0.12, 'rgba(255,236,205,0.45)');
  gradient.addColorStop(0.4, 'rgba(255,214,170,0.08)');
  gradient.addColorStop(1, 'rgba(255,200,150,0)');
  g.fillStyle = gradient;
  g.fillRect(0, 0, size, size);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(
    new THREE.SpriteMaterial({ map: texture, blending: THREE.AdditiveBlending, depthTest: false, depthWrite: false, transparent: true }),
  );
  sprite.position.copy(direction).multiplyScalar(1e5);
  sprite.scale.setScalar(2.6e4); // ~15° of glare around a ~1° core
  sprite.renderOrder = 3;
  return sprite;
}

/** Approximate colour of a blackbody at `kelvin` (after Tanner Helland), normalised. */
function blackbody(kelvin: number, out: THREE.Color): THREE.Color {
  const t = THREE.MathUtils.clamp(kelvin, 1000, 40000) / 100;
  const r = t <= 66 ? 255 : 329.698727446 * Math.pow(t - 60, -0.1332047592);
  const g = t <= 66 ? 99.4708025861 * Math.log(t) - 161.1195681661 : 288.1221695283 * Math.pow(t - 60, -0.0755148492);
  const b = t >= 66 ? 255 : t <= 19 ? 0 : 138.5177312231 * Math.log(t - 10) - 305.0447927307;
  out.setRGB(THREE.MathUtils.clamp(r, 0, 255) / 255, THREE.MathUtils.clamp(g, 0, 255) / 255, THREE.MathUtils.clamp(b, 0, 255) / 255, THREE.SRGBColorSpace);
  return out;
}
