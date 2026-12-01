# Orbital Assembly Sim (working title)

A browser-based zero-gravity robotics simulator: fly a robot arm on a free-floating spacecraft and assemble structures in orbit. In orbit there's nothing to push against, so every arm motion pushes back on the spacecraft carrying it. That coupling is the game.

MuJoCo does the physics, compiled to WebAssembly and running entirely in the browser. Three.js draws it. No server.

**Live:** https://nabramoff.github.io/orbital-assembly-sim/

**Status:** milestone 5 of 7. Fly the end effector of a free-floating servicer's 7-joint arm and capture a floating payload by its grapple pin, 400 km above the Gulf of Mexico, while three reaction wheels hold the bus steady. Turn attitude hold off and the bus swings freely every time the arm moves.

## Run it locally

Needs Node 24 or newer (CI uses the version in `.nvmrc`).

```bash
npm install
npm run dev
```

Then open http://localhost:5173. Drag empty space to orbit, scroll to zoom.

The tool target is a translucent canister the arm steers its end effector onto. Move it with the keys, or press **T** for drag handles. Line the tool up on the pin of the floating box (the approach line turns green inside the capture envelope) and grab. Press **?** in the app for the full list.

| Key | Button | What it does |
| --- | --- | --- |
| **W A S D Q E** | | Move the target forward, left, back, right, down, up, relative to the camera (8 cm/s). |
| **I J K L U O** | | Turn the target about the tool's own axes (20°/s). |
| **Shift** | | Fine control: a quarter of the speed. |
| **G** | Grab | Capture the pin, or let go. |
| **H** | Hold | Turn reaction-wheel attitude hold on (the default) or off. |
| **X** | X-ray | See through the bus to the wheels, which glow amber, then red, as they near their speed limit. |
| **T** | Handles | Drag handles on the target: move, turn, hidden. |
| **C** | Tool cam | Show or hide the end-effector camera. |
| **1** | Sweep | The shoulder turns 90° and back. With hold off the bus turns ~25° the other way; with it on, under 2°. |
| **2** | Loop | Tuck, swing out, reach, swing back, return. With hold off the arm ends where it started but the bus ends ~18° rotated; with it on, the bus comes back. |
| **Space** | Pause | Pause or resume. |
| **R** | Reset | Back to the start. |
| **B** | | Show or hide the dashed outline of where the bus started. |
| **F** | | Show or hide the bus's and the tool's axes. |
| **?** | ? | Controls reference. |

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
- **Steering the tool.** The player moves a target; inverse kinematics turns it into joint angles 250 times a second. Each update solves damped least squares for a small change in the commanded joint angles that moves the tool toward the target. It uses the bus's current pose, so as the bus recoils the command keeps correcting and the tool converges in inertial space. The arm's spare (seventh) degree of freedom drifts gently back toward its rest pose. Kinematics are evaluated for the command, not the measured arm, so servo lag can't cause overshoot. Joint speeds are capped at 20°/s, commands stay inside the joint limits, and a command can't run more than 0.15 rad ahead of a blocked joint.
- **Grabbing.** The end effector is a latching canister and the payload carries a grapple pin, which is how real space arms (Canadarm2, for one) grab things; finger grasps on free-floating objects push them away. Pressing Grab inside the capture envelope (within 4 cm of the pin, axes within 12°, closing under 3 cm/s, turning under 3°/s) starts the draw-in. The arm steers the canister down over the pin, keeping the roll it was captured at, and the canister and pin don't collide with each other. Once the pin sits in the seat, a weld constraint switches on at exactly that pose.
- **Why the weld closes last.** MuJoCo's weld pushes its two bodies at two slightly different points whenever it's stretched, which adds a tiny net torque. Easing the weld's target pose to pull the pin in stretched it for a second and leaked 1e-3 N·m·s. Letting the arm do the drawing in and closing the weld unstretched, with a stiff 5 ms weld so carrying doesn't flex it, keeps the whole capture–carry–release sequence within 1e-7 N·m·s.
- **Attitude hold.** The three wheels hold the bus at the attitude it had at reset. The controller is a cascade: the attitude error sets a desired turn rate, capped at 2°/s, and the wheels torque the bus toward that rate. It also cancels the gyroscopic coupling from the bus's spin and the momentum stored in the wheels. Gains are critically damped (natural frequency 0.5 rad/s), so a 10° error comes back in about 20 s without overshooting. Each wheel's motor torque turns its rotor one way and the bus the other.
  - Limits follow mjorbit's wheel model: no more than 0.2 N·m per wheel, and no torque that would push a wheel past 600 rad/s (~3.8 N·m·s stored).
  - When the controller wants more than 0.2 N·m, all three wheels are scaled down together. Clamping each wheel separately bends the direction of the push and made big disturbances worse.
- **Why the arm moves gently.** Small-sat wheels can't out-push an arm that lurches. Between the target you steer and the arm sits a motion profile: the tool accelerates at 0.03 m/s² to a top speed of 8 cm/s and brakes to arrive without overshoot, however abruptly the target moves. That keeps the arm's push-back near what the wheels can absorb. Measured, holding a bus that turns freely as much as shown:

  | Move | Hold off | Hold on |
  | --- | --- | --- |
  | Sweep demo (90° shoulder turn and back) | 25.5° | 1.8° |
  | 30 cm teleop move and back | 10° | under 2.5° |

  Faster scripted moves still swamp the wheels: at half the demo's duration the sweep reaches 17° even with hold on. With hold off, how far the bus turns depends only on the arm's path, not its speed.
- **Zero-g, no orbit (yet).** Gravity is off. For a few-minute assembly task that's a reasonable approximation. Orbital relative-motion terms (Clohessy–Wiltshire) are a later milestone.
- **Conservation check.** With no external forces, total linear momentum and total angular momentum about the system's centre of mass must stay constant. The HUD shows their drift since reset, and `npm test` asserts it in CI:
  - With the arm holding still, the bus tumbling and the wheels spinning, angular momentum holds to ~1.5e-14 over 10 s.
  - During arm moves it holds to ~1e-8 of the arm's own momentum. Dry friction has a kink where a joint switches between sticking and sliding, and RK4 loses some accuracy at each one.
  - Two settings make this possible. RK4 instead of semi-implicit Euler, which drifts ~1e-3 in 60 s even for a lone tumbling box. And a solver tolerance of 1e-12 instead of MuJoCo's default 1e-8: at the default, the friction forces aren't solved exactly, and drift jumps to ~1e-5 over 10 s.
- **Performance.** A physics step costs about 20 µs in the browser, so 1 kHz uses about 2% of one CPU core.

## How it looks

- **Two passes.** The Earth, the stars and the sun are drawn first, in their own scene at planetary scale (kilometres, camera at the origin). The spacecraft is drawn over them in metres. Neither pass has to cover both scales, so there are no depth-precision problems.
- **The Earth is ray-traced per pixel** in a full-screen shader rather than drawn as a sphere mesh, so its limb stays a perfect curve however close you look. The shader adds the day texture with clouds, a soft day/night line, sun glint on open water, haze that thickens toward the horizon, and a thin glowing atmosphere above the limb (blue in daylight, warm at the terminator; a visual approximation, not a scattering model). The orbit is 400 km up at 51.6°, and the ground turns beneath at the real orbital rate. The sun and stars hold still for now; day/night and eclipse are for later.
- **Real stars.** 8,404 naked-eye stars from the Yale Bright Star Catalogue, sized by magnitude and coloured by temperature. They're dimmer than you'd like on purpose: a camera exposed for sunlit hardware barely sees them.
- **Hard sunlight.** One shadow-casting sun with a tight shadow box that follows the action, blue earthshine from below, almost no ambient light. Metal and foil reflect a prefiltered environment map rendered from the sky itself, so they pick up the Earth and the sun.
- **Materials** are generated in code, so nothing extra is downloaded: crinkled gold and silver insulation foil (a normal map of randomly tilted facets), dark-blue solar cells with busbars under a clearcoat, white paint, anodized metal. Each MJCF geom names its finish (`material="mli_gold"`), so the models stay the single source of geometry.

## Editing models

[`models/`](models/) holds plain MJCF (MuJoCo XML), meant to be edited by hand; the dev server reloads on save.

| File | What's in it |
| --- | --- |
| [`scene.xml`](models/scene.xml) | Simulation options and starting states (`<keyframe>`); includes the rest |
| [`materials.xml`](models/materials.xml) | Surface finishes (foil, solar cells, paint...), mapped to rendered materials by name |
| [`defaults.xml`](models/defaults.xml) | Joint friction, damping and rotor inertia, servo gains and torque limits, wheel motor limits |
| [`servicer.xml`](models/servicer.xml) | The bus, its reaction wheels and the arm mount |
| [`arm.xml`](models/arm.xml) | The 7-joint arm and its latching end effector |
| [`payload.xml`](models/payload.xml) | A free-floating payload with a grapple pin |
| [`actuators.xml`](models/actuators.xml) | Arm servos and wheel motors |

Every file is copied into MuJoCo's in-memory file system before compiling, so `<include file="..."/>` works between them. The app starts from the `ready` keyframe. Keyframes list every joint in order, so adding or removing a joint means updating them too.

## Layout

```
models/        MJCF scene files (hand-editable)
src/sim/       MuJoCo loading, the session (one step of control + physics), latch, momentum checks, scripted moves
src/control/   inverse kinematics, motion profile, reaction-wheel attitude hold
src/render/    Three.js view, sky (Earth, atmosphere, stars, sun), materials, body mirror, target gizmo, tool camera
src/ui/        HUD panels, buttons, keyboard jog
public/        Earth texture and star catalogue
scripts/       build-stars.mjs: converts the star catalogue
tests/         Node tests against the same WASM build (fixtures/ holds test-only models)
```

## Credits

- [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0), through its official WebAssembly bindings.
- [three.js](https://threejs.org) (MIT).
- Earth: NASA Visible Earth's Blue Marble (*Land ocean ice cloud*, public domain), from [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Land_ocean_ice_cloud_hires.jpg), recompressed.
- Stars: the Yale Bright Star Catalogue, 5th revised edition (Hoffleit & Warren 1991), from [brettonw/YaleBrightStarCatalog](https://github.com/brettonw/YaleBrightStarCatalog) (MIT), converted with [`scripts/build-stars.mjs`](scripts/build-stars.mjs).
- [mjorbit](https://github.com/johnzhang3/mjorbit) (Apache-2.0) is the modelling reference for the spacecraft, reaction wheels and orbital terms. The reaction-wheel limits (torque clamp, and no torque past the speed limit) follow its wheel model in `src/cpp/src/coupling_passive.cc`.
