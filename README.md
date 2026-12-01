# Orbital Assembly Sim (working title)

A browser-based zero-gravity robotics simulator: fly a robot arm on a free-floating spacecraft and assemble structures in orbit. In orbit there's nothing to push against, so every arm motion pushes back on the spacecraft carrying it. That coupling is the game.

MuJoCo does the physics, compiled to WebAssembly and running entirely in the browser. Three.js draws it. No server.

**Live:** https://nabramoff.github.io/orbital-assembly-sim/

**Status:** milestone 7 of 7. **Level 1:** four rigid solar-wing panels drift and turn slowly beside a 150 kg servicer, 400 km above the Gulf of Mexico. Grab each one by its grapple pin with the 7-joint arm and latch it onto the wing, in order, while three reaction wheels hold the bus steady; then the arm stows itself and the wing swings out. Keep the bus within 10° and don't ram anything. Turn attitude hold off and the bus swings freely every time the arm moves. Press **Z** to put the whole thing in a real orbit: every part then feels the small differences in Earth's gravity across the spacecraft, ported from [mjorbit](https://github.com/johnzhang3/mjorbit). The training scene from milestones 3 to 5, a single floating box with the demo moves, is at [`?scene=training`](https://nabramoff.github.io/orbital-assembly-sim/?scene=training).

## Run it locally

Needs Node 24 or newer (CI uses the version in `.nvmrc`).

```bash
npm install
npm run dev
```

Then open http://localhost:5173 for Level 1, or http://localhost:5173/?scene=training for the floating box. Drag empty space to orbit, scroll to zoom.

The tool target is a translucent canister the arm steers its end effector onto. Move it with the keys, or press **T** for drag handles. Line the tool up on a pin (the approach line turns green inside the capture envelope) and grab. Press **?** in the app for the full list.

| Key | Button | What it does |
| --- | --- | --- |
| **W A S D Q E** | | Move the target forward, left, back, right, down, up, relative to the camera (8 cm/s). |
| **I J K L U O** | | Turn the target about the tool's own axes (20°/s). |
| **Shift** | | Fine control: a quarter of the speed. |
| **G** | Grab | Capture the pin, or let go. |
| **H** | Hold | Turn reaction-wheel attitude hold on (the default) or off. |
| **Z** | Orbit | Zero-g (the default), or a 400 km orbit with differential gravity and gravity-gradient torque. Restarts the run. |
| **X** | X-ray | See through the bus to the wheels, which glow amber, then red, as they near their speed limit. |
| **T** | Handles | Drag handles on the target: move, turn, hidden. |
| **C** | Tool cam | Show or hide the end-effector camera. |
| **M** | Sandbox | Level 1: switch between mission (fail conditions, scored) and sandbox (neither). Restarts the level. |
| **1** | Sweep | Training scene: the shoulder turns 90° and back. With hold off the bus turns ~25° the other way; with it on, under 2°. |
| **2** | Loop | Training scene: tuck, swing out, reach, swing back, return. With hold off the arm ends where it started but the bus ends ~18° rotated; with it on, the bus comes back. |
| **Space** | Pause | Pause or resume. |
| **R** | Restart | Back to the start. |
| **B** | | Show or hide the dashed outline of where the bus started. |
| **F** | | Show or hide the bus's and the tool's axes. |
| **?** | ? | Controls reference. |

## Level 1: the solar wing

- **Goal.** Latch four panels onto the wing, in order: panel 1 onto the root bracket at the bottom of the bus's +y side, each later panel onto the top edge of the one before. Only the panel the wing wants next can be grabbed. It's tagged in the scene, and a pulsing cyan ghost marks where it goes.
- **Grab.** Fly the tool down onto the panel's pin, pointing along it, and press G inside the capture envelope. The panels' pins are keyed. During the draw-in the tool turns about the round pin to the one roll the fixture accepts, so every panel ends up held the same way, and that grip reaches every slot.
- **Latch.** Bring the panel's bottom edge within 5 cm and 10° of its slot, moving under 3 cm/s and turning under 3°/s. The latch then takes over:
  - the arm draws the panel the rest of the way in;
  - a weld closes at the exact pose the two panels are in (unstretched, like the grapple's, so momentum stays clean);
  - the grip lets go, and the next slot lights up.

  The easy way in is edge-on from the front (+x), sliding the panel in its own plane, so it passes beside the lower panel's pin instead of over it.
- **Deploy.** With all four on, the arm folds itself away over the bus's −y side and stays parked there. It takes 40 s, slow enough for the wheels to keep up. The hinge then swings the wing out 90° in 24 s.
- **Fail.** In mission mode the run fails if the bus's attitude error stays over 10° for 3 s (the HUD counts down), or on a hard collision: any contact pushing harder than 80 N.
  - The wrist brushing the bus at jog speed measures about 35 N; driving a held panel into the bus, about 100 N.
  - Drifting panels bumping into each other don't count.
  - Sandbox mode (M) has no fail conditions and no score.
- **Score.** 10,000, minus 2 per second, 300 per degree of RMS attitude error, and 1 per 4 J of actuator energy.
  - Most of that energy is the reaction wheels': the faster your moves spin them up, the more every correction costs.
  - A careful run (the test autopilot) takes about nine minutes, stays under 1° RMS and scores about 8,000.
- **Why the panels are narrower than they are tall.** Each panel spins slowly about its pin axis, so the pin keeps pointing roughly the same way. A spin is only stable about a body's axis of least or greatest inertia.
  - On the first design, 0.62 m wide and 0.45 m tall, the pin axis was the intermediate one. Every panel started flipping end over end within a few minutes: the Dzhanibekov, or tennis-racket, effect.
  - At 0.42 × 0.45 m the pin axis has the least inertia. Each spin is also aimed along the true principal axis, which leans 3° off the pin toward the pin's own mass. The pins stay within about 13° of where they started for as long as you like.
- **Why the wrist roll is continuous.** Carrying a panel from one side of the bus to the wing swings the shoulder half a turn, and the wrist has to turn the other way to keep the panel's orientation. With end stops, a panel grabbed at the wrong roll couldn't be brought round. With a slip ring, as on the roll joints of some 7-joint arms, it always can.
- **The autopilot.** [`tests/level1.test.ts`](tests/level1.test.ts) flies the whole level like a careful player:
  - it routes waypoints around the front of the bus (the IK follows the tool but doesn't plan around obstacles or its own joint limits);
  - it pauses for the wheels to settle, and slides each panel into its slot edge-on.

  It checks that every latch holds and the wing deploys, and that the mission completes with the bus never more than 10° off (3.6° at worst). Angular momentum has to be conserved through the nine minutes: it drifts 4.5e-7 N·m·s. The same file checks each fail condition and sandbox mode.

## In orbit

Zero-g is a fine approximation for a few minutes of assembly, but it isn't the whole story. Press **Z** and the spacecraft is 400 km up on a circular, ISS-like orbit (51.6°), and the orbital terms come from [mjorbit](https://github.com/johnzhang3/mjorbit), ported to TypeScript in [`src/sim/orbit.ts`](src/sim/orbit.ts):

- **The frame.** MuJoCo's world rides along a reference orbit, the *chief*, with axes fixed in inertial space. That's mjorbit's choice. Nothing rotates, so there are no Coriolis or centrifugal terms to add, and MuJoCo's rigid-body dynamics stay exact. The chief sits at the system's centre of mass at reset and moves on by its own RK4 step, in km, every physics step.
- **Differential gravity.** The frame falls freely with the chief, so all that's left of Earth's gravity on each part is the *difference* between where it is and where the chief is, m [g(R + ρ) − g(R)], applied at its centre of mass.
  - The two vectors are about 8.7 m/s² each and differ by about a millionth of that per metre apart. Subtracting them directly would throw away 7 of float64's 16 digits at a metre, and 10 at a millimetre.
  - Encke's formula gives the same difference exactly without ever subtracting them.
  - Earth's equatorial bulge (J2) is included too.
- **Gravity-gradient torque.** Gravity also varies across each part, which twists it toward Earth: 3μ/r³ r̂ × (J r̂). It's the reason a long spacecraft left alone ends up pointing at the ground.
- **What you see.** The pull stretches things apart along the line to Earth and squeezes them together across it, by about 1.3 µm/s² per metre. That's nothing at any instant, but it adds up:
  - the Level 1 panels, about a metre out, end up 3 cm from where zero-g would leave them after 200 s, and 10–14 cm after 400 s;
  - the attitude hold quietly soaks up the gravity-gradient torque;
  - the world frame doesn't turn, so Earth swings round the spacecraft once an orbit, 0.065°/s, about 36° over a level.
- **Momentum.** In orbit, momentum isn't conserved any more: the orbital terms are external forces. The port keeps account of what they add, so the HUD's conservation check becomes a balance (**BALANCED**). The change in the spacecraft's angular momentum, less what the orbital terms put in, should still be nothing.
- **Cost.** The forces change by about a millionth per millisecond, so they're recomputed at the 250 Hz control rate, along with the chief's orbit, rather than every step. In orbit a physics step costs about a quarter more, 35 µs against 28 µs in Node. Most of the extra is MuJoCo carrying each part's force into the joints at every RK4 stage.
- **Checks** (in [`tests/orbit.test.ts`](tests/orbit.test.ts) and [`tests/level1.test.ts`](tests/level1.test.ts)):
  - A free body drifting 10 m from the chief follows the closed-form Clohessy–Wiltshire solution to 0.1 µm after a minute and 31 µm after ten. That's mjorbit's own check, which allows 1%. CW is the linearized version of the same physics, so the two should only part ways by about ρ/R.
  - Encke's formula matches the direct difference where that's still accurate, and the linear field up close.
  - J2 is the gradient of its potential, about any axis.
  - The chief comes back to its start after a whole revolution, to a millimetre.
  - The gravity-gradient torque is what differential gravity does to a dumbbell.
  - Sweeping the arm in orbit, the orbit adds 8.7e-4 N·m·s and 1e-8 is left unaccounted, the same 1e-8 the arm's dry friction leaves in zero-g.
  - The Level 1 autopilot completes the level in orbit too, with the bus never more than 4.9° off. The orbit adds 5.7e-3 N·m·s over the nine minutes, and 1.6e-7 is left unaccounted.

## Test and build

```bash
npm test          # physics checks in Node, against the same WASM build the site uses
npm run build     # typecheck, then production build into dist/
npm run preview   # serve dist/ at http://localhost:4173
LEVEL1_LOG=1 npx vitest run tests/level1.test.ts --silent=false   # the Level 1 autopilot, leg by leg
```

## Deploy

Every push to `main` runs [`.github/workflows/deploy.yml`](.github/workflows/deploy.yml): install, test, build, and publish `dist/` to GitHub Pages. Pull requests run the tests and the build only. One-time setup: **Settings → Pages → Source: GitHub Actions**.

GitHub Pages can't send the cross-origin isolation headers (COOP/COEP) that multi-threaded WebAssembly needs, so the site uses MuJoCo's single-threaded build, which doesn't need them. The build uses relative asset paths, so it works at any URL path.

## How the physics works

- **MuJoCo is the single source of truth.** The scene is MJCF in [`models/`](models/), compiled by the official MuJoCo WebAssembly bindings ([`@mujoco/mujoco`](https://www.npmjs.com/package/@mujoco/mujoco), pinned to the exact engine release). Each frame, Three.js copies body positions and orientations out of MuJoCo. The renderer never moves anything by itself.
- **Fixed timestep, decoupled from rendering.** Physics steps at 1 kHz. Each animation frame runs as many whole steps as fit the elapsed time and carries the remainder. If a frame would need more than 50 steps (below about 20 fps), the backlog is dropped and the sim runs in slow motion instead of falling further behind.
- **The servicer.** A 150 kg ESPA-class bus (0.8 × 0.8 × 1.0 m), a 7-joint arm (16.5 kg, about 1.5 m from shoulder to tool tip), three reaction wheels, and a hinged mount for a solar wing on its +y side. Each arm joint has gearbox friction, viscous damping, the motor's rotor inertia reflected through the gearbox, and a torque-limited position servo. The wheels are real spinning rotors (0.0064 kg·m², ~3.8 N·m·s at 600 rad/s), so the momentum they store is part of the bookkeeping.
- **Why the bus moves.** Every force between parts of the servicer (servos, friction, wheel motors, contacts) acts equally and oppositely on two of its bodies, so it can't change the total momentum. When the arm swings one way, the bus must turn the other so the total stays put. The HUD splits the angular momentum into arm, bus and wheels; even idle wheels carry about 1% because they're carried around by the bus. The camera follows the system's centre of mass, which never accelerates, so you see the bus's own motion, with a dashed outline marking where it started.
- **Non-holonomic.** A single joint moving out and back returns the bus to where it started. A closed loop through two or more joints doesn't: the Loop demo ends with the arm back in its start pose and the bus rotated ~18°, with no net momentum at any point. It's the falling-cat trick, and it's how a free-flying robot can reorient itself without thrusters.
- **Steering the tool.** The player moves a target; inverse kinematics turns it into joint angles 250 times a second. Each update solves damped least squares for a small change in the commanded joint angles that moves the tool toward the target. It uses the bus's current pose, so as the bus recoils the command keeps correcting and the tool converges in inertial space. The arm's spare (seventh) degree of freedom drifts gently back toward its rest pose. Kinematics are evaluated for the command, not the measured arm, so servo lag can't cause overshoot. Joint speeds are capped at 20°/s, commands stay inside the joint limits (the tool roll has none; see Level 1), and a command can't run more than 0.15 rad ahead of a blocked joint.
- **Grabbing.** The end effector is a latching canister and the payload carries a grapple pin, which is how real space arms (Canadarm2, for one) grab things; finger grasps on free-floating objects push them away. Pressing Grab inside the capture envelope (within 4 cm of the pin, axes within 12°, closing under 3 cm/s, turning under 3°/s) starts the draw-in. The arm steers the canister down over the pin, and the canister and pin don't collide with each other. An unkeyed pin, like the box's, keeps the roll it was captured at; a keyed one, like the panels', turns the tool to the one roll it accepts. Once the pin sits in the seat, a weld constraint switches on at exactly that pose.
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
- **Zero-g by default.** Gravity is off. For a few-minute assembly task that's a reasonable approximation; **Z** switches on the orbital terms (see [In orbit](#in-orbit)).
- **Conservation check.** With no external forces, total linear momentum and total angular momentum about the system's centre of mass must stay constant. The HUD shows their drift since reset, and `npm test` asserts it in CI:
  - With the arm holding still, the bus tumbling and the wheels spinning, angular momentum holds to ~1.5e-14 over 10 s.
  - During arm moves it holds to ~1e-8 of the arm's own momentum. Through the whole of Level 1 (four grabs, carries and latches, the stow and the deploy, nine minutes) it drifts 4.5e-7 N·m·s. Dry friction has a kink where a joint switches between sticking and sliding, and RK4 loses some accuracy at each one.
  - Two settings make this possible. RK4 instead of semi-implicit Euler, which drifts ~1e-3 in 60 s even for a lone tumbling box. And a solver tolerance of 1e-12 instead of MuJoCo's default 1e-8: at the default, the friction forces aren't solved exactly, and drift jumps to ~1e-5 over 10 s.
  - In orbit the check becomes a balance (see [In orbit](#in-orbit)).
- **Performance.** A physics step costs about 20 µs in the browser, so 1 kHz uses about 2% of one CPU core.

## How it looks

- **Two passes.** The Earth, the stars and the sun are drawn first, in their own scene at planetary scale (kilometres, camera at the origin). The spacecraft is drawn over them in metres. Neither pass has to cover both scales, so there are no depth-precision problems.
- **The Earth is ray-traced per pixel** in a full-screen shader rather than drawn as a sphere mesh, so its limb stays a perfect curve however close you look. The shader adds the day texture with clouds, a soft day/night line, sun glint on open water, haze that thickens toward the horizon, and a thin glowing atmosphere above the limb (blue in daylight, warm at the terminator; a visual approximation, not a scattering model). The orbit is 400 km up at 51.6°. In zero-g the Earth stays below and the ground turns beneath at the real orbital rate; in orbit the world frame doesn't turn, so the Earth goes round instead, wherever the physics' chief puts it. The earthshine and the reflections follow it. The sun and stars hold still; day/night and eclipse are for later.
- **Real stars.** 8,404 naked-eye stars from the Yale Bright Star Catalogue, sized by magnitude and coloured by temperature. They're dimmer than you'd like on purpose: a camera exposed for sunlit hardware barely sees them.
- **Hard sunlight.** One shadow-casting sun with a tight shadow box that follows the action, blue earthshine from below, almost no ambient light. Metal and foil reflect a prefiltered environment map rendered from the sky itself, so they pick up the Earth and the sun.
- **Materials** are generated in code, so nothing extra is downloaded: crinkled gold and silver insulation foil (a normal map of randomly tilted facets), dark-blue solar cells with busbars under a clearcoat, white paint, anodized metal. Each MJCF geom names its finish (`material="mli_gold"`), so the models stay the single source of geometry.

## Editing models

[`models/`](models/) holds plain MJCF (MuJoCo XML), meant to be edited by hand; the dev server reloads on save.

| File | What's in it |
| --- | --- |
| [`level1.xml`](models/level1.xml) | Level 1: simulation options, the panels' starting poses, drift and spin (`<keyframe>`), the grips and the wing's latches; includes the rest |
| [`panels.xml`](models/panels.xml) | The four solar-wing panels, with their grapple pins and latch points |
| [`scene.xml`](models/scene.xml) | The training scene: simulation options and starting states; includes the rest |
| [`materials.xml`](models/materials.xml) | Surface finishes (foil, solar cells, paint...), mapped to rendered materials by name |
| [`defaults.xml`](models/defaults.xml) | Joint friction, damping and rotor inertia, servo gains and torque limits, wheel motor limits |
| [`servicer.xml`](models/servicer.xml) | The bus, its reaction wheels, the arm mount and the wing's hinged root bracket |
| [`arm.xml`](models/arm.xml) | The 7-joint arm and its latching end effector |
| [`payload.xml`](models/payload.xml) | A free-floating payload with a grapple pin |
| [`actuators.xml`](models/actuators.xml) | Arm servos, wheel motors and the wing's deploy servo |

Every file is copied into MuJoCo's in-memory file system before compiling, so `<include file="..."/>` works between them. The app starts from the `ready` keyframe. Keyframes list every joint in order, so adding or removing a joint means updating them too.

## Layout

```
models/        MJCF scene files (hand-editable)
src/sim/       MuJoCo loading, the session (one step of control + physics), grapple, wing assembly, mission rules and score, level setup, orbital terms, momentum checks, scripted moves
src/control/   inverse kinematics, motion profile, reaction-wheel attitude hold
src/render/    Three.js view, sky (Earth, atmosphere, stars, sun), materials, body mirror, target gizmo, slot ghost, tool camera
src/ui/        HUD panels, end card, tags on the panels, buttons, keyboard jog
public/        Earth texture and star catalogue
scripts/       build-stars.mjs: converts the star catalogue
tests/         Node tests against the same WASM build (fixtures/ holds test-only models)
```

## Credits

- [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0), through its official WebAssembly bindings.
- [three.js](https://threejs.org) (MIT).
- Earth: NASA Visible Earth's Blue Marble (*Land ocean ice cloud*, public domain), from [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Land_ocean_ice_cloud_hires.jpg), recompressed.
- Stars: the Yale Bright Star Catalogue, 5th revised edition (Hoffleit & Warren 1991), from [brettonw/YaleBrightStarCatalog](https://github.com/brettonw/YaleBrightStarCatalog) (MIT), converted with [`scripts/build-stars.mjs`](scripts/build-stars.mjs).
- [mjorbit](https://github.com/johnzhang3/mjorbit) (Apache-2.0) is the modelling reference for the spacecraft, reaction wheels and orbital terms. The orbital terms in [`src/sim/orbit.ts`](src/sim/orbit.ts) are translated from its `gravity.cc`, `propagator.cc`, `lvlh.cc` and `coupling_passive.cc`. The reaction-wheel limits (torque clamp, and no torque past the speed limit) follow its wheel model in `coupling_passive.cc`.

Licences and notices for all of these, and what was changed in the parts adapted from mjorbit, are in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).

## Licence

MIT: see [`LICENSE`](LICENSE). The exceptions are the parts adapted from mjorbit, which stay under its Apache License 2.0: the orbital code in [`src/sim/orbit.ts`](src/sim/orbit.ts), and the reaction-wheel limits in [`src/control/attitude.ts`](src/control/attitude.ts). [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) has the details, along with the licences of everything else the project uses.
