# Orbital Assembly Sim (working title)

A browser-based zero-gravity robotics simulator: fly a robot arm on a free-floating spacecraft and assemble structures in orbit. In orbit there's nothing to push against, so every arm motion pushes back on the spacecraft carrying it. That coupling is the game.

MuJoCo does the physics, compiled to WebAssembly and running entirely in the browser. Three.js draws it. No server.

**Live:** https://nabramoff.github.io/orbital-assembly-sim/

**Status:** milestone 1 of 7, the physics pipeline. A free-floating 150 kg box spins about its intermediate axis and flips end over end every ~15 s (the tennis-racket effect), with live momentum and energy readouts.

## Run it locally

Needs Node 24 or newer (CI uses the version in `.nvmrc`).

```bash
npm install
npm run dev
```

Then open http://localhost:5173. Drag to orbit, scroll to zoom. **Space** pauses, **R** resets, **F** toggles the body-frame axes.

## Test and build

```bash
npm test          # physics checks in Node, against the same WASM build the site uses
npm run build     # typecheck, then production build into dist/
npm run preview   # serve dist/ at http://localhost:4173
```

## Deploy

Every push to `main` runs [`.github/workflows/deploy.yml`](.github/workflows/deploy.yml): install, test, build, and publish `dist/` to GitHub Pages. Pull requests run the tests and the build only. One-time setup: **Settings → Pages → Source: GitHub Actions**.

GitHub Pages can't send the cross-origin isolation headers (COOP/COEP) that multi-threaded WebAssembly needs, so the site uses MuJoCo's single-threaded build, which doesn't need them. The build uses relative asset paths, so it works at any URL path.

## How the physics works

- **MuJoCo is the single source of truth.** The scene is MJCF in [`models/`](models/), compiled by the official MuJoCo WebAssembly bindings ([`@mujoco/mujoco`](https://www.npmjs.com/package/@mujoco/mujoco), pinned to the exact engine release). Each frame, Three.js copies body positions and orientations out of MuJoCo. The renderer never moves anything by itself.
- **Fixed timestep, decoupled from rendering.** Physics steps at 1 kHz. Each animation frame runs as many whole steps as fit the elapsed time and carries the remainder. If a frame would need more than 50 steps (below about 20 fps), the backlog is dropped and the sim runs in slow motion instead of falling further behind.
- **Zero-g, no orbit (yet).** Gravity is off. For a few-minute assembly task that's a reasonable approximation. Orbital relative-motion terms (Clohessy–Wiltshire) are a later milestone.
- **Conservation check.** With no external forces, total linear momentum, total angular momentum about the system's centre of mass, and kinetic energy must stay constant. The HUD shows each one's drift since reset, and `npm test` asserts it in CI. With the RK4 integrator at 1 kHz, measured drift over 60 s is about 3e-14. Semi-implicit Euler drifts about 1e-3 over the same run, which is why the model uses RK4.

## Editing models

[`models/`](models/) holds plain MJCF (MuJoCo XML), meant to be edited by hand; the dev server reloads on save. Every file is copied into MuJoCo's in-memory file system before compiling, so `<include file="..."/>` works between them. Initial conditions live in `<keyframe>`; the app starts from the `spin` key.

## Layout

```
models/        MJCF scene files (hand-editable)
src/sim/       MuJoCo loading, fixed-step planner, momentum checks
src/render/    Three.js view and the body mirror
src/ui/        HUD
tests/         Node tests against the same WASM build
```

## Credits

- [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0), through its official WebAssembly bindings.
- [three.js](https://threejs.org) (MIT).
- [mjorbit](https://github.com/johnzhang3/mjorbit) (Apache-2.0) is the modelling reference for the spacecraft, reaction wheels and orbital terms. Anything adapted from it will be credited here as it lands.
