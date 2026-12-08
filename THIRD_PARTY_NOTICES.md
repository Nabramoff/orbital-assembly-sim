# Third-party notices

This project is under the MIT License ([`LICENSE`](LICENSE)). It also uses, or includes code adapted from, the following, and their licences apply to those parts.

## mjorbit

> mjorbit
> Copyright 2026 The mjorbit contributors
>
> Original project code and documentation are licensed under the Apache License, Version 2.0.

https://github.com/johnzhang3/mjorbit · Apache License 2.0, [`licenses/Apache-2.0.txt`](licenses/Apache-2.0.txt)

Adapted from it, by translation to TypeScript. The adapted code stays under the Apache License 2.0, not this project's MIT License:

| Here | From mjorbit | Changes |
| --- | --- | --- |
| [`src/sim/orbit.ts`](src/sim/orbit.ts) | `src/cpp/src/gravity.cc` (point-mass, J2 and Encke differential gravity), `propagator.cc` (RK4 chief), `lvlh.cc` (LVLH frame), `coupling_passive.cc` (per-body differential gravity and gravity-gradient torque); the Clohessy–Wiltshire reference from `examples/free_drift.py` | J2 written about an arbitrary spin axis, since the scene's axes aren't Earth's; forces applied through MuJoCo's `xfrc_applied` and updated at the 250 Hz control rate; the chief placed at the system's centre of mass; momentum bookkeeping added so the conservation check can become a balance |
| [`src/control/attitude.ts`](src/control/attitude.ts) | the reaction-wheel limits in `src/cpp/src/coupling_passive.cc` (torque clamp; no torque past the speed limit) | used inside a different attitude controller |

## MuJoCo

https://github.com/google-deepmind/mujoco, through its official WebAssembly bindings, [`@mujoco/mujoco`](https://www.npmjs.com/package/@mujoco/mujoco). Apache License 2.0. The built site ships its WebAssembly binary.

## three.js

https://threejs.org. MIT License.

## Earth imagery

NASA Visible Earth's Blue Marble (*Land ocean ice cloud*), public domain, from [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Land_ocean_ice_cloud_hires.jpg), recompressed: [`public/textures/earth_8k.avif`](public/textures/earth_8k.avif), and [`public/textures/earth_8k.jpg`](public/textures/earth_8k.jpg) for browsers without AVIF.

The Blue Marble Next Generation (July 2004, 500 m tiles A1 and B1; Reto Stöckli, NASA Earth Observatory), public domain, from [NASA](https://assets.science.nasa.gov/content/dam/science/esd/eo/images/bmng/bmng-base/july/world.200407.3x21600x21600.A1.jpg): its detail relative to the globe, along the start of the orbit's ground track, is [`public/textures/earth_track.jpg`](public/textures/earth_track.jpg), built with [`scripts/earthtool.swift`](scripts/earthtool.swift).

## Star catalogue

The Yale Bright Star Catalogue, 5th revised edition (Hoffleit & Warren 1991), from [brettonw/YaleBrightStarCatalog](https://github.com/brettonw/YaleBrightStarCatalog) (MIT License), converted by [`scripts/build-stars.mjs`](scripts/build-stars.mjs): [`public/stars.json`](public/stars.json).
