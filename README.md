# Orbital Assembly Sim (working title)

A browser-based zero-gravity robotics simulator: fly a robot arm on a free-floating spacecraft and assemble structures in orbit. In orbit there's nothing to push against, so every arm motion pushes back on the spacecraft carrying it. That coupling is the game.

MuJoCo does the physics, compiled to WebAssembly and running entirely in the browser. Three.js draws it. No server.

**Live:** https://nabramoff.github.io/orbital-assembly-sim/

**Status:** milestone 2 of 7. A free-floating 150 kg servicer with a 7-joint arm and three reaction wheels (idle for now). Scripted arm moves show the coupling: swing the arm one way and the bus turns the other, while total momentum stays fixed.

## Run it locally

Needs Node 24 or newer (CI uses the version in `.nvmrc`).

```bash
npm install
npm run dev
```

Then open http://localhost:5173. Drag to orbit, scroll to zoom.

| Key | Button | What it does |
| --- | --- | --- |
| **1** | Sweep | The shoulder turns 90° and back. The bus turns ~25° the other way, then returns. Plays once on load. |
| **2** | Loop | Tuck, swing out, reach, swing back, return. The arm ends where it started, but the bus ends ~18° rotated. |
| **Space** | Pause | Pause or resume. |
| **R** | Reset | Back to the start. |
| **G** | | Show or hide the dashed outline of where the bus started. |
| **F** | | Show or hide the bus's axes. |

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
- **The servicer.** A 150 kg ESPA-class bus (0.8 × 0.8 × 1.0 m), a 7-joint arm (16.5 kg, about 1.5 m from shoulder to tool tip) and three reaction wheels. Each arm joint has gearbox friction, viscous damping, the motor's rotor inertia reflected through the gearbox, and a torque-limited position servo. The wheels are real spinning rotors (0.0064 kg·m², ~3.8 N·m·s at 600 rad/s), so the momentum they store is part of the bookkeeping. They sit idle until attitude hold arrives in milestone 4.
- **Why the bus moves.** Every force between parts of the servicer (servos, friction, wheel motors, contacts) acts equally and oppositely on two of its bodies, so it can't change the total momentum. When the arm swings one way, the bus must turn the other so the total stays put. The HUD splits the angular momentum into arm, bus and wheels; even idle wheels carry about 1% because they're carried around by the bus. The camera follows the system's centre of mass, which never accelerates, so you see the bus's own motion, with a dashed outline marking where it started.
- **Non-holonomic.** A single joint moving out and back returns the bus to where it started. A closed loop through two or more joints doesn't: the Loop demo ends with the arm back in its start pose and the bus rotated ~18°, with no net momentum at any point. It's the falling-cat trick, and it's how a free-flying robot can reorient itself without thrusters.
- **Zero-g, no orbit (yet).** Gravity is off. For a few-minute assembly task that's a reasonable approximation. Orbital relative-motion terms (Clohessy–Wiltshire) are a later milestone.
- **Conservation check.** With no external forces, total linear momentum and total angular momentum about the system's centre of mass must stay constant. The HUD shows their drift since reset, and `npm test` asserts it in CI:
  - With the arm holding still, the bus tumbling and the wheels spinning, angular momentum holds to ~1.5e-14 over 10 s.
  - During arm moves it holds to ~1e-8 of the arm's own momentum. Dry friction has a kink where a joint switches between sticking and sliding, and RK4 loses some accuracy at each one.
  - Two settings make this possible. RK4 instead of semi-implicit Euler, which drifts ~1e-3 in 60 s even for a lone tumbling box. And a solver tolerance of 1e-12 instead of MuJoCo's default 1e-8: at the default, the friction forces aren't solved exactly, and drift jumps to ~1e-5 over 10 s.
- **Performance.** A physics step costs about 20 µs in the browser, so 1 kHz uses about 2% of one CPU core.

## Editing models

[`models/`](models/) holds plain MJCF (MuJoCo XML), meant to be edited by hand; the dev server reloads on save.

| File | What's in it |
| --- | --- |
| [`scene.xml`](models/scene.xml) | Simulation options and starting states (`<keyframe>`); includes the rest |
| [`defaults.xml`](models/defaults.xml) | Joint friction, damping and rotor inertia, servo gains and torque limits, wheel motor limits |
| [`servicer.xml`](models/servicer.xml) | The bus, its reaction wheels and the arm mount |
| [`arm.xml`](models/arm.xml) | The 7-joint arm |
| [`actuators.xml`](models/actuators.xml) | Arm servos and wheel motors |

Every file is copied into MuJoCo's in-memory file system before compiling, so `<include file="..."/>` works between them. The app starts from the `ready` keyframe. Keyframes list every joint in order, so adding or removing a joint means updating them too.

## Layout

```
models/        MJCF scene files (hand-editable)
src/sim/       MuJoCo loading, fixed-step planner, momentum checks, scripted arm moves
src/render/    Three.js view and the body mirror
src/ui/        HUD
tests/         Node tests against the same WASM build (fixtures/ holds test-only models)
```

## Credits

- [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0), through its official WebAssembly bindings.
- [three.js](https://threejs.org) (MIT).
- [mjorbit](https://github.com/johnzhang3/mjorbit) (Apache-2.0) is the modelling reference for the spacecraft, reaction wheels and orbital terms. Anything adapted from it will be credited here as it lands.
