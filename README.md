# Orbital Assembly

A browser-based zero-gravity robotics simulator: fly a robot arm on a free-floating spacecraft and assemble structures in orbit. In orbit there's nothing to push against, so every arm motion pushes back on the spacecraft carrying it. That coupling is the game.

MuJoCo does the physics, compiled to WebAssembly and running entirely in the browser. Three.js draws it. No server.

**Live:** https://nabramoff.github.io/orbital-assembly-sim/

**Status:** the game opens on a landing page: what it's about, how to play, a big Play button, and three things to fly. Behind it, the spacecraft fits a solar panel by itself while the camera circles.

- **Training** ([`?mission=training`](https://nabramoff.github.io/orbital-assembly-sim/?mission=training)). A two-minute tour of the controls, flown by the autopilot in Mission 1's scene, lighting each key as it's used: moving and turning the arm, what the thrusters are for, the tool camera and the approach panel, and a first grab. Then panel 1 is yours to carry in, and panel 2 after, or watch the autopilot fit them. It isn't scored.
- **Mission 1, solar panel repair** ([`?mission=solar`](https://nabramoff.github.io/orbital-assembly-sim/?mission=solar)). The 150 kg servicer, 400 km above the Gulf of Mexico, has lost the solar panels from both its sides, and two replacements drift alongside. Fit both yourself, against the clock.
- **Mission 2, tumbling satellite** ([`?mission=tumbler`](https://nabramoff.github.io/orbital-assembly-sim/?mission=tumbler)). A dead 350 kg satellite turns 4° a second beside the servicer. Catch its handle as it comes round, with Match Rotation (**Y**) to move the tool with it, then bring both spacecraft to rest together.

Three more missions are listed as coming soon: debris cleanup, a space-station payload, and docking. Press **Z** to put the whole thing in a real orbit. Every part then feels the small differences in Earth's gravity across the spacecraft, ported from [mjorbit](https://github.com/johnzhang3/mjorbit).

## Run it locally

Needs Node 24 or newer (CI uses the version in `.nvmrc`).

```bash
npm install
npm run dev
```

Then open http://localhost:5173 for the landing page, or go straight in with http://localhost:5173/?mission=training or `?mission=solar`. Drag empty space to orbit the camera, scroll to zoom.

The tool target is a translucent tube showing where the claw should go, with a ring at its front where a handle's bar has to be for a grab. The arm steers the real claw onto it at its own pace. While the training or a tip is taking you to a handle, the target flashes gold and a ripple spreads from the ring, to show where the bar goes. Move the target with the keys, or drag its arrows (to move) and rings (to turn). Line the tool up on a handle and grab. Press **?** in the app for the full list, or **M** for the menu.

The same keys are drawn on screen. They light up while held, or while the training's autopilot would be holding them; the ones the coach asks for, or the training's step uses, glow. They're buttons too, for a mouse or a finger.

| Key | What it does |
| --- | --- |
| **W A S D** | Move the target forward, left, back, right, by your view and kept level (8 cm/s). |
| **Q E** | Move it down, up. |
| **F** | Steer the move keys by the tool instead, as the tool camera sees it: W goes straight down the tool's axis. |
| **I K · J L · U O** | Turn the tool about its own axes, as the tool camera sees them: tip its axis up or down, swing it left or right, roll it (20°/s). |
| **Shift** | Fine control: a quarter of the speed. |
| **Space** | Grab a handle whose bar is between the fingers, square and still (see [Grab](#mission-1-solar-panel-repair)), or let go. |
| **H** | Reaction-wheel attitude hold on (the default) or off. |
| **R** | RCS thrusters on or off. They stop a tumble the wheels can't, and drain full wheels; their propellant costs score. |
| **C** | The tool camera, on or off. |
| **G** | Tips on or off. |
| **Y** | Mission 2: Match Rotation on or off. Within 60 cm of the handle, the tool moves with it as it turns; line up, close in and grab as usual. |
| **N** | Mission (fails on a hard collision, scored) or sandbox (neither). Restarts. The training is never scored. |
| **Z** | Zero-g (the default), or a 400 km orbit with differential gravity and gravity-gradient torque. Restarts. |
| **X** | X-ray: see through the bus to the wheels, which glow amber, then red, as they near their speed limit. |
| **T** | Show or hide the target's drag handles. |
| **B** | Show or hide the dashed outline of where the bus started. |
| **P** | Pause or resume. |
| **V** | Ambient music on or off (also on the landing page). It starts with your first click or key press, and the choice is remembered. |
| **⌫** | Back to the start. |
| **M** | The menu: missions and how to play. |
| **?** | Every control. |

## Lining up

The tool camera and the approach panel beside it put the tool on a handle without guessing at depth.

- **Tool camera.** Rides on the wrist, looking past the claw along the tool, the way a real arm's end-effector camera does. A crosshair marks the grab point between the fingers, a dashed line the tool's axis, and a diamond the handle; the crosshair turns green when a grab would take. With **F** on, the move keys steer exactly as this view sees it. **C** hides it.
- **Approach panel.** The handle on a scope, with a ring for the 2 cm a grab needs and where the arm would stop if you let go now. Each row is one limit of a grab, range, angle, roll, speed and spin, and turns green once it's met. Space only grabs when they all are.

The Arm panel gives the distance and angle to the nearest handle, and while a panel is carried, a glowing ghost in its bay and a line to it show what's left to line up.

## Training

A tour of the controls. The autopilot flies, and the coach card at the top tells each step: its keys glow on the on-screen keyboard and light up as it presses them, and what it's talking about glows gold. Each card stays up at least as long as its words take to read, and **Speed** runs it at 2× or 4×. **Take over**, a move key or a drag of the target hands you the arm at any point.

1. **Moving and turning.** W A S D move the target round a 10 cm square, then E and Q up and down, one key at a time, with the arm following. Then I and K, J and L, and U and O turn the tool 20° each way about its own axes.
2. **Thrusters.** A thruster valve sticks open for 2.5 s, with three and a half times the torque the wheels have, and the spacecraft tumbles. **R** switches on the thrusters, and they stop it. A Momentum panel, under Attitude, keeps count meanwhile: the arm, the spacecraft and the wheels trade angular momentum, the total doesn't change, and the thrusters add to it from outside, by exactly what they push (see [Why the bus moves](#how-the-physics-works)). Narrow screens, under 720 px, hide the panels while the coach card is up.
3. **A first grab.** The autopilot flies 25 cm over panel 1's handle, and the tool camera and the approach panel are explained. It turns the tool square to the handle and rolls it until the bar lies across the fingers, closes in along the tool (**F**, then **W**), and presses **Space** 8 cm out: the claw shuts on nothing, and the callout says why. Then it creeps in (**Shift**) until every row is green, and grabs.
4. **Your turn.** Carry panel 1 into its bay and fit panel 2, with tips that follow what you're doing, or watch the autopilot do it, a step at a time.

It takes two minutes, and it always starts with the wheel hold on, the thrusters off and the keys steering by the view. [`tests/training.test.ts`](tests/training.test.ts) flies it, checking that each key lights on its own, that the stuck valve sets the spacecraft turning and the thrusters stop it, that the early Space is refused for being too far, and that nothing touches; then it fits both panels. The old `?mission=demo` link opens it too.

## Mission 1: solar panel repair

- **Goal.** The servicer's two side bays are empty. Panel 1 goes into bay 1 (+y, on the right as the mission opens), then panel 2 into bay 2 (−y).
  - Each panel is 0.6 × 0.75 m and 3 kg, drifting and turning slowly off its side of the bus.
  - The next panel is tagged, and a pulsing ghost in its bay shows exactly where it goes.
- **Tips.** The coach card follows what you're doing: fly to the handle, point down at it, close in, grab, lift clear, turn the panel to face out, carry it round, square it up, push it in. **G** hides them. The [training](#training) grabs panel 1 for you first.
- **Grab.** Fly the tool to about 25 cm out from the panel's handle, point it straight at the handle, roll it until the bar lies across the fingers, and close in slowly.
  - Press **Space** with the bar between the fingers: within 2 cm of the grab point, the tool within 8° of square to the handle and the bar within 10° of lying across the fingers, closing under 3 cm/s and turning under 3°/s.
  - Anywhere else the claw shuts on nothing, and a callout says why. Nothing pulls a bar in from further out or turns the claw to it: the fingers only close on what's already between them.
- **Latch.** Bring the panel within 5 cm and 10° of its bay, moving under 3 cm/s and turning under 3°/s. The latch then takes over:
  - the arm draws the panel the rest of the way in;
  - a weld closes at the exact pose the panel and bay are in (unstretched, like the grapple's, so momentum stays clean);
  - the grip lets go, and the next panel lights up.
- **Fail.** In mission mode the only way to fail is a hard collision: two things meeting faster than 5 cm/s along the contact normal.
  - Bringing a panel in to latch is under 3 cm/s, and full jog speed is 8 cm/s, so it takes a real knock.
  - Drifting parts bumping into each other don't count.
  - Losing attitude doesn't end the run. Past 10° of attitude error or 2°/s of turn rate the bus is flagged as **tumbling**, and **R** fires the thrusters to recover.
  - Sandbox mode (**N**) has no fail conditions and no score.
- **Score.** 10,000, minus 2 per second, 300 per degree of RMS attitude error, 1 per 4 J of actuator energy, and 40 per N·s of thruster impulse.
  - Most of that energy is the reaction wheels': the faster your moves spin them up, the more every correction costs.
  - The autopilot scores about 9,100.
- **Why the panels are taller than they are wide.** Each panel spins slowly about its long axis, the way its handle points, so the handle keeps pointing roughly the same way. A spin is only stable about a body's axis of least or greatest inertia.
  - On a panel wider than tall, that axis would be the intermediate one, and the same spin would start flipping it end over end within minutes: the Dzhanibekov, or tennis-racket, effect.
  - Taller than wide, it has the least inertia, and the handles stay pointing where they started.
- **Why the wrist roll is continuous.** Turning a panel to face its bay while carrying it round the bus winds the wrist roll a long way. With end stops, some grips couldn't be brought round. With a slip ring, as on the roll joints of some 7-joint arms, they always can.
- **The autopilot.** [`src/sim/autopilot.ts`](src/sim/autopilot.ts) flies the mission like a careful player, in legs a person would recognise: move first, then turn, then close in, and pause for the wheels to settle. It moves the same target the keys do, and the arm follows it the same way.
  - The training flies the approach and grab, told step by step, and **Watch it** at its end has it fit the rest.
  - [`tests/level1.test.ts`](tests/level1.test.ts) flies both panels and checks:
    - that each latch holds;
    - that the mission completes with nothing touching and the bus never more than 3.8° off (1.04° RMS);
    - that angular momentum is conserved through it: it drifts 1.9e-7 N·m·s.
  - The same file checks each mission rule: a tumble the thrusters recover from, full wheels drained, a panel rammed into the bus failing the run, and sandbox mode.

## In orbit

Zero-g is a fine approximation for a few minutes of assembly, but it isn't the whole story. Press **Z** and the spacecraft is 400 km up on a circular, ISS-like orbit (51.6°), and the orbital terms come from [mjorbit](https://github.com/johnzhang3/mjorbit), ported to TypeScript in [`src/sim/orbit.ts`](src/sim/orbit.ts):

- **The frame.** MuJoCo's world rides along a reference orbit, the *chief*, with axes fixed in inertial space. That's mjorbit's choice. Nothing rotates, so there are no Coriolis or centrifugal terms to add, and MuJoCo's rigid-body dynamics stay exact. The chief sits at the system's centre of mass at reset and moves on by its own RK4 step, in km, every physics step.
- **Differential gravity.** The frame falls freely with the chief, so all that's left of Earth's gravity on each part is the *difference* between where it is and where the chief is, m [g(R + ρ) − g(R)], applied at its centre of mass.
  - The two vectors are about 8.7 m/s² each and differ by about a millionth of that per metre apart. Subtracting them directly would throw away 7 of float64's 16 digits at a metre, and 10 at a millimetre.
  - Encke's formula gives the same difference exactly without ever subtracting them.
  - Earth's equatorial bulge (J2) is included too.
- **Gravity-gradient torque.** Gravity also varies across each part, which twists it toward Earth: 3μ/r³ r̂ × (J r̂). It's the reason a long spacecraft left alone ends up pointing at the ground.
- **What you see.** The pull stretches things apart along the line to Earth and squeezes them together across it, by a few µm/s² per metre. That's nothing at any instant, but it adds up:
  - over a few minutes, a part a metre out ends up centimetres from where zero-g would leave it;
  - the attitude hold quietly soaks up the gravity-gradient torque;
  - the world frame doesn't turn, so Earth swings round the spacecraft once an orbit, 0.065°/s, about 4° a minute.
- **Momentum.** In orbit, momentum isn't conserved any more: the orbital terms are external forces. The port keeps account of what they add, so the conservation check becomes a balance (**Balanced**, in the training's Momentum panel): the change in the spacecraft's angular momentum, less what the orbital terms put in, should still be nothing.
- **Cost.** The forces change by about a millionth per millisecond, so they're recomputed at the 250 Hz control rate, along with the chief's orbit, rather than every step. In orbit a physics step costs about a quarter more, 35 µs against 28 µs in Node. Most of the extra is MuJoCo carrying each part's force into the joints at every RK4 stage.
- **Checks** (in [`tests/orbit.test.ts`](tests/orbit.test.ts) and [`tests/level1.test.ts`](tests/level1.test.ts)):
  - A free body drifting 10 m from the chief follows the closed-form Clohessy–Wiltshire solution to 0.1 µm after a minute and 31 µm after ten. That's mjorbit's own check, which allows 1%. CW is the linearized version of the same physics, so the two should only part ways by about ρ/R.
  - Encke's formula matches the direct difference where that's still accurate, and the linear field up close.
  - J2 is the gradient of its potential, about any axis.
  - The chief comes back to its start after a whole revolution, to a millimetre.
  - The gravity-gradient torque is what differential gravity does to a dumbbell.
  - Sweeping the arm in orbit, the orbit adds 8.7e-4 N·m·s and 1e-8 is left unaccounted, the same 1e-8 the arm's dry friction leaves in zero-g.
  - The Mission 1 autopilot fits both panels in orbit too, with the bus never more than 3.8° off. The orbit adds 1.6e-3 N·m·s over the four minutes, and 1.8e-7 is left unaccounted.

## Test and build

```bash
npm test          # physics checks in Node, against the same WASM build the site uses
npm run build     # typecheck, then production build into dist/
npm run preview   # serve dist/ at http://localhost:4173
LEVEL1_LOG=1 npx vitest run tests/level1.test.ts --silent=false   # the Mission 1 autopilot, leg by leg
```

## Deploy

Every push to `main` runs [`.github/workflows/deploy.yml`](.github/workflows/deploy.yml): install, test, build, and publish `dist/` to GitHub Pages. Pull requests run the tests and the build only. One-time setup: **Settings → Pages → Source: GitHub Actions**.

GitHub Pages can't send the cross-origin isolation headers (COOP/COEP) that multi-threaded WebAssembly needs, so the site uses MuJoCo's single-threaded build, which doesn't need them. The build uses relative asset paths, so it works at any URL path.

## How the physics works

- **MuJoCo is the single source of truth.** The scene is MJCF in [`models/`](models/), compiled by the official MuJoCo WebAssembly bindings ([`@mujoco/mujoco`](https://www.npmjs.com/package/@mujoco/mujoco), pinned to the exact engine release). Each frame, Three.js copies body positions and orientations out of MuJoCo. The renderer never moves anything by itself.
- **Fixed timestep, decoupled from rendering.** Physics steps at 1 kHz. Each animation frame runs as many whole steps as fit the elapsed time and carries the remainder. If a frame would need more than 50 steps (below about 20 fps), the backlog is dropped and the sim runs in slow motion instead of falling further behind.
- **The servicer.** A 150 kg ESPA-class bus (0.8 × 0.8 × 1.0 m) carries:
  - a 7-joint arm (16.5 kg, about 1.5 m from shoulder to tool tip);
  - three reaction wheels;
  - sixteen 1 N RCS thrusters, in four pods on its vertical edges;
  - an empty solar-panel bay on each side.

  Each arm joint has gearbox friction, viscous damping, the motor's rotor inertia reflected through the gearbox, and a torque-limited position servo. The wheels are real spinning rotors (0.0064 kg·m², ~3.8 N·m·s at 600 rad/s), so the momentum they store is part of the bookkeeping.
- **Why the bus moves.** Every force between parts of the servicer (servos, friction, wheel motors, contacts) acts equally and oppositely on two of its bodies, so it can't change the total momentum. When the arm swings one way, the bus must turn the other so the total stays put. The training's Momentum panel splits the spacecraft's angular momentum the usual way for a free-floating robot, L = I(q)ω + H(q)q̇ + h: the whole spacecraft turning as one rigid body, the wheels' spin relative to the bus, and the arm's share from its joints moving. With the hold off, the arm's share all goes into turning the spacecraft; with it on, mostly into the wheels. The camera follows the system's centre of mass, which never accelerates, so you see the bus's own motion, with a dashed outline marking where it started.
- **Non-holonomic.** A single joint moving out and back returns the bus to where it started. A closed loop through two or more joints doesn't: a scripted loop (tuck, swing out, reach, swing back, return; checked in [`tests/servicer.test.ts`](tests/servicer.test.ts)) ends with the arm back in its start pose and the bus rotated ~18°, with no net momentum at any point. It's the falling-cat trick, and it's how a free-flying robot can reorient itself without thrusters.
- **Steering the tool.** The player moves a target; inverse kinematics turns it into joint angles 250 times a second.
  - Each update solves damped least squares for a small change in the commanded joint angles that moves the tool toward the target.
  - It uses the bus's current pose, so as the bus recoils the command keeps correcting and the tool converges in inertial space.
  - The arm's spare (seventh) degree of freedom drifts gently back toward its rest pose.
  - Kinematics are evaluated for the command, not the measured arm, so servo lag can't cause overshoot.
  - Joint speeds are capped at 20°/s, and commands stay inside the joint limits. The wrist roll has no limits: see Mission 1.
  - A command can't run more than 0.15 rad ahead of a blocked joint.
  - The move keys steer by the view, kept level however steeply the camera looks down, or with **F** by the tool. The turn keys always turn the tool about its own axes, as the tool camera sees them.
- **Grabbing.** The end effector is a claw: three jointed fingers on a round palm, two on one side and one on the other, which curl shut round the bar of a grab handle, the single finger closing between the pair so they clasp it from both sides. Grabbing by a fixture made for it, rather than the object itself, is how real space arms (Canadarm2, for one) handle things. Pressing Grab only takes a bar that's already between the fingers: within 2 cm of the grab point, the tool within 8° of square to the handle and the bar within 10° of lying straight across the fingers, closing under 3 cm/s and turning under 3°/s. The fingers then curl shut while the arm centres the bar on the grab point, a centimetre or two and a few degrees, whichever way round the claw is (it holds a bar just as well half a turn about its axis). Anywhere else the claw snaps shut on nothing, and a callout beside it says why: too far, not square, not across the fingers, or moving or turning too fast. The fingers pass through the handle, but the palm is solid: a bar pushed past the grab point stops against it, 1.8 cm on. Once the bar is on the grab point, a weld constraint switches on at exactly that pose. The claw is only drawn: the weld does the holding, and a hidden cylinder carries its mass and stands in for it in collisions.
- **Why the weld closes last.** MuJoCo's weld pushes its two bodies at two slightly different points whenever it's stretched, which adds a tiny net torque. Easing the weld's target pose to pull the handle in stretched it for a second and leaked 1e-3 N·m·s. Letting the arm do the drawing in and closing the weld unstretched, with a stiff 5 ms weld so carrying doesn't flex it, keeps the whole capture–carry–release sequence within 1e-7 N·m·s.
- **Attitude hold.** The three wheels hold the bus at the attitude it had at reset. The controller is a cascade: the attitude error sets a desired turn rate, capped at 2°/s, and the wheels torque the bus toward that rate. It also cancels the gyroscopic coupling from the bus's spin and the momentum stored in the wheels. Gains are critically damped (natural frequency 0.5 rad/s), so a 10° error comes back in about 20 s without overshooting. Each wheel's motor torque turns its rotor one way and the bus the other.
  - Limits follow mjorbit's wheel model: no more than 0.2 N·m per wheel, and no torque that would push a wheel past 600 rad/s (~3.8 N·m·s stored).
  - When the controller wants more than 0.2 N·m, all three wheels are scaled down together. Clamping each wheel separately bends the direction of the push and made big disturbances worse.
- **Thrusters.** Wheels only move momentum around inside the spacecraft, and only so fast. Thrusters push on it from outside, so they can stop a tumble the wheels can't, and empty wheels that have filled up. The RCS in [`src/control/rcs.ts`](src/control/rcs.ts) works like this:
  - **The thrusters.** Four pods of four 1 N nozzles (specific impulse 220 s) sit on the bus's vertical edges. Each pod's opposing nozzles act as one two-way thruster: four push sideways, four up and down.
  - **Torque without a push.** For the torque it wants, the controller sets the eight by least squares with zero net force. For this layout that's a set of pure couples. If any would need more than full thrust, all are scaled back together, so the torque keeps its direction. Throttles are averages over each 4 ms control update, as pulse-width-modulated thrusters would deliver.
  - **Standby.** Switched on, it stays quiet while the bus is within 4° and 1.5°/s, and the wheels do the fine work.
  - **Recovering.** Past either limit it takes over: the attitude error sets a turn rate (capped at 5°/s), and the thrusters chase it. It hands back to the wheels inside 0.8° and 0.15°/s.
  - **Unloading.** When a wheel passes 60% of its speed limit, gentle thruster torque (at most 0.12 N·m) drains the wheels to 15%, while they keep holding the attitude.
  - **The books.** Everything the thrusters push is booked, so the momentum check still balances.
  - **Checks.**
    - A bus set tumbling past what the wheels can catch comes back to 0.2° in 19 s, on 10.6 N·s and 4.9 g of propellant. Its angular momentum changes by 2.0 N·m·s, and 2.8e-8 is left unaccounted.
    - Full wheels drain to 15% in 36 s, with the bus never more than 1.3° off.
  - The plumes on screen are drawn at each firing nozzle, sized by its throttle.
- **Why the arm moves gently.** Small-sat wheels can't out-push an arm that lurches. Between the target you steer and the arm sits a motion profile: the tool accelerates at 0.03 m/s² to a top speed of 8 cm/s and brakes to arrive without overshoot, however abruptly the target moves. That keeps the arm's push-back near what the wheels can absorb. Measured, holding a bus that turns freely as much as shown:

  | Move | Hold off | Hold on |
  | --- | --- | --- |
  | Scripted sweep (90° shoulder turn and back) | 25.5° | 1.8° |
  | 30 cm teleop move and back | 10° | under 2.5° |

  Faster scripted moves still swamp the wheels: at half the sweep's duration it reaches 17° even with hold on. With hold off, how far the bus turns depends only on the arm's path, not its speed.
- **Zero-g by default.** Gravity is off. For a few-minute assembly task that's a reasonable approximation; **Z** switches on the orbital terms (see [In orbit](#in-orbit)).
- **Conservation check.** With no external forces, total linear momentum and total angular momentum about the system's centre of mass must stay constant. The training's Momentum panel shows how far the total has moved since the start, `npm test` asserts it in CI, and `sim.measure()` in the browser console reads it live:
  - With the arm holding still, the bus tumbling and the wheels spinning, angular momentum holds to ~1.5e-14 over 10 s.
  - During arm moves it holds to ~1e-8 of the arm's own momentum. Through the whole of Mission 1 (two grabs, carries and latches, about four minutes) it drifts 1.9e-7 N·m·s. Dry friction has a kink where a joint switches between sticking and sliding, and RK4 loses some accuracy at each one.
  - Two settings make this possible. RK4 instead of semi-implicit Euler, which drifts ~1e-3 in 60 s even for a lone tumbling box. And a solver tolerance of 1e-12 instead of MuJoCo's default 1e-8: at the default, the friction forces aren't solved exactly, and drift jumps to ~1e-5 over 10 s.
  - With the thrusters, or in orbit, the check becomes a balance (see [In orbit](#in-orbit)).
- **Performance.** A physics step costs about 20 µs in the browser, so 1 kHz uses about 2% of one CPU core.

## How it looks

- **The landing page sits over the live sim.** Until you pick something, the autopilot fits panel 1 over and over, unscored, while the camera circles. A lens shift (`setViewOffset`) puts the spacecraft in the gap beside the menu rather than behind it, so the camera still orbits its centre.
- **Two passes.** The Earth, the stars and the sun are drawn first, in their own scene at planetary scale (kilometres, camera at the origin). The spacecraft is drawn over them in metres. Neither pass has to cover both scales, so there are no depth-precision problems.
- **The Earth is ray-traced per pixel** in a full-screen shader rather than drawn as a sphere mesh, so its limb stays a perfect curve however close you look. The shader adds the day texture with clouds, a soft day/night line, sun glint on open water, haze that thickens toward the horizon, and a thin glowing atmosphere above the limb (blue in daylight, warm at the terminator; a visual approximation, not a scattering model). The orbit is 400 km up at 51.6°. In zero-g the Earth stays below and the ground turns beneath at the real orbital rate; in orbit the world frame doesn't turn, so the Earth goes round instead, wherever the physics' chief puts it. The earthshine and the reflections follow it. The sun and stars hold still; day/night and eclipse (with a light on the arm to work by) are for later.
- **Earth up close.** From 400 km the day texture (8K, about 5 km a texel) is magnified ten times or more, where plain bilinear filtering turns each texel into a diamond. The shader filters it with a cubic B-spline instead (four bilinear taps), so it blends smoothly. Along the first ten minutes or so of the ground track, a strip of 500 m detail from NASA's Blue Marble Next Generation sharpens coastlines, rivers and lakes: each texel stores how much brighter or darker the fine imagery is than the globe there, and the shader multiplies it in. The detail fades out under cloud, since the cloud-free imagery has none. [`scripts/earthtool.swift`](scripts/earthtool.swift) builds the strip.
- **Real stars.** 8,404 naked-eye stars from the Yale Bright Star Catalogue, sized by magnitude and coloured by temperature. They're dimmer than you'd like on purpose: a camera exposed for sunlit hardware barely sees them.
- **Hard sunlight, readable shadows.** One shadow-casting sun with a tight shadow box that follows the action, blue earthshine from below, and a little ambient light. A soft fill light rides with whichever camera is drawing (the main view or an inset), so the sides of the hardware in shadow still read. Metal and foil reflect a prefiltered environment map rendered from the sky itself, so they pick up the Earth and the sun.
- **Materials** are generated in code, so nothing extra is downloaded: crinkled gold and silver insulation foil (a normal map of randomly tilted facets), dark-blue solar cells with busbars under a clearcoat, white paint, anodized metal. Each MJCF geom names its finish (`material="mli_gold"`), so the models stay the single source of geometry.

## How it sounds

The ambient music is generated live in the browser with Web Audio; there's no audio file. A slow round of four chords (A minor 9, F major 9, C major 9, E minor 11) swells and fades on detuned saw and triangle voices under a sweeping low-pass filter, over a low drone, with sparse bell notes through an echo, all in a synthetic six-second hall. Browsers only allow sound after a click or a key press, so it starts with your first one. It pauses while the tab is hidden, and **V** or the switch on the landing page turns it off.

## Editing models

[`models/`](models/) holds plain MJCF (MuJoCo XML), meant to be edited by hand; the dev server reloads on save.

| File | What's in it |
| --- | --- |
| [`level1.xml`](models/level1.xml) | Mission 1: simulation options, the panels' starting poses, drift and spin (`<keyframe>`), the grips and the bays' latches; includes the rest |
| [`panels.xml`](models/panels.xml) | The two replacement solar panels, with their grab handles |
| [`scene.xml`](models/scene.xml) | The tests' scene, a box with a grab handle floating by the servicer: simulation options and starting states; includes the rest |
| [`materials.xml`](models/materials.xml) | Surface finishes (foil, solar cells, paint...), mapped to rendered materials by name |
| [`defaults.xml`](models/defaults.xml) | Joint friction, damping and rotor inertia, servo gains and torque limits, wheel motor limits, how bays and thruster pods look |
| [`servicer.xml`](models/servicer.xml) | The bus, its reaction wheels and thruster pods, the arm mount and the two empty solar-panel bays |
| [`arm.xml`](models/arm.xml) | The 7-joint arm and its claw end effector |
| [`payload.xml`](models/payload.xml) | A free-floating payload with a grab handle |
| [`actuators.xml`](models/actuators.xml) | Arm servos and wheel motors |

Every file is copied into MuJoCo's in-memory file system before compiling, so `<include file="..."/>` works between them. The app starts from the `ready` keyframe. Keyframes list every joint in order, so adding or removing a joint means updating them too.

## Layout

```
models/          MJCF scene files (hand-editable)
src/missions.ts  the missions on the landing page, which one the URL asks for, and the one you last played
src/sim/         MuJoCo loading, the session (one step of control + physics), grapple, panel assembly, mission rules and score, level setup, orbital terms, momentum checks, scripted moves, the autopilot
src/control/     inverse kinematics, motion profile, reaction-wheel attitude hold, RCS thrusters
src/render/      Three.js view, sky (Earth, atmosphere, stars, sun), materials, body mirror, target gizmo, bay ghost, tool cameras, thruster plumes
src/tutor/       the training (the autopilot's run, told step by step) and Mission 1's tips
src/ui/          landing page and its icons, HUD panels, coach card, on-screen keys, end card, help, tags, keyboard jog
src/audio/       the ambient music, generated with Web Audio
public/          Earth textures and star catalogue
scripts/         build-stars.mjs converts the star catalogue; earthtool.swift builds the Earth textures
tests/           Node tests against the same WASM build (fixtures/ holds test-only models)
```

## Credits

- [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0), through its official WebAssembly bindings.
- [three.js](https://threejs.org) (MIT).
- Earth: NASA Visible Earth's Blue Marble (*Land ocean ice cloud*, public domain), from [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Land_ocean_ice_cloud_hires.jpg), recompressed. The ground-track detail comes from the Blue Marble Next Generation (July 2004, 500 m; Reto Stöckli, NASA Earth Observatory; public domain), built with [`scripts/earthtool.swift`](scripts/earthtool.swift).
- Stars: the Yale Bright Star Catalogue, 5th revised edition (Hoffleit & Warren 1991), from [brettonw/YaleBrightStarCatalog](https://github.com/brettonw/YaleBrightStarCatalog) (MIT), converted with [`scripts/build-stars.mjs`](scripts/build-stars.mjs).
- [mjorbit](https://github.com/johnzhang3/mjorbit) (Apache-2.0) is the modelling reference for the spacecraft, reaction wheels and orbital terms. The orbital terms in [`src/sim/orbit.ts`](src/sim/orbit.ts) are translated from its `gravity.cc`, `propagator.cc`, `lvlh.cc` and `coupling_passive.cc`. The reaction-wheel limits (torque clamp, and no torque past the speed limit) follow its wheel model in `coupling_passive.cc`.

Licences and notices for all of these, and what was changed in the parts adapted from mjorbit, are in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).

## Licence

MIT: see [`LICENSE`](LICENSE). The exceptions are the parts adapted from mjorbit, which stay under its Apache License 2.0: the orbital code in [`src/sim/orbit.ts`](src/sim/orbit.ts), and the reaction-wheel limits in [`src/control/attitude.ts`](src/control/attitude.ts). [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) has the details, along with the licences of everything else the project uses.
