<p align="center">
  <img src="assets/readme/hero.png" width="100%"
       alt="MJKPhysics: a quadrotor drawn in perspective with per-rotor thrust vectors, weight, drag, velocity, yaw rate and FRD body axes over a NED ground frame, beside a flying-wing spanwise lift distribution and an integrator convergence-order plot.">
</p>

<h1 align="center">MJKPhysics</h1>

<p align="center">
  <strong>A validated six-degree-of-freedom flight dynamics engine for small unmanned aircraft,<br>
  written in Rust and rendered in the browser with WebGPU.</strong>
</p>

<p align="center">
  <a href="https://github.com/MatthewK84/MJKPhysics/actions/workflows/ci.yml?query=branch%3Amain"><img alt="CI" src="https://github.com/MatthewK84/MJKPhysics/actions/workflows/ci.yml/badge.svg?branch=main"></a>
  <a href="https://matthewk84.github.io/MJKPhysics/"><img alt="Docs" src="https://github.com/MatthewK84/MJKPhysics/actions/workflows/docs.yml/badge.svg?branch=main"></a>
  <a href="https://matthewk84.github.io/MJKPhysics/engineering-standards.html"><img alt="Standards: Power of Ten, mutation-tested" src="https://img.shields.io/badge/standards-Power%20of%20Ten%20%C2%B7%20mutation--tested-b79bff"></a>
  <a href="https://matthewk84.github.io/MJKPhysics/validation/full-report.html"><img alt="Validation: 21 studies pass" src="https://img.shields.io/badge/validation-21%20studies%20pass-5ee1ff"></a>
  <a href="https://matthewk84.github.io/MJKPhysics/demo/"><img alt="Live demo" src="https://img.shields.io/badge/live%20demo-fly%20it-7cf29c"></a>
  <img alt="Status: alpha" src="https://img.shields.io/badge/status-alpha-ffb547">
  <img alt="Rust 1.97" src="https://img.shields.io/badge/rust-1.97-cfe0ff">
  <a href="#license"><img alt="License: MIT OR Apache-2.0" src="https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-7cf29c"></a>
</p>

---

MJKPhysics is a flight simulator built the way an aerospace engineer would want to audit it.
Every force and moment comes from a model that is derived in the docs, cited to its source, tested
against a closed-form answer or published data, and stated with the range where it is valid. The same
engine runs natively for batch analysis and in the browser, through WebAssembly, behind a renderer
aiming for modern game-engine quality: physically based lighting, real terrain, and effects such as
rotor blur and downwash that are computed from the simulated physics rather than faked.

It targets four small unmanned aircraft with public, well-documented data: two quadrotors and two
fixed-wing aircraft.

<p align="center">
  <a href="https://matthewk84.github.io/MJKPhysics/demo/"><img src="assets/readme/flight.webp" width="800"
     alt="Three clips from the viewer: the Skywalker X8 is thrown into the wind and climbs away; the Holybro X500 V2 carries a box on a rope; the X500 strikes a lamp post, loses propellers and its battery, and falls."></a>
</p>

*Drawn by the viewer from three of the [example scenarios](scenarios/): [a hand launch](https://matthewk84.github.io/MJKPhysics/demo/?scenario=fixed-wing/x8-hand-launch),
[a load on a rope](https://matthewk84.github.io/MJKPhysics/demo/?scenario=x500-slung-load) and [a crash](https://matthewk84.github.io/MJKPhysics/demo/?scenario=x500-crash). Follow a link to fly it yourself.*

## Quickstart

**In the browser, now:** open the [live demo](https://matthewk84.github.io/MJKPhysics/demo/). Choose a flight at the top. Press **Take control** to fly a multirotor by hand.

**Without building anything:** download the program for your system from the
[latest release](https://github.com/MatthewK84/MJKPhysics/releases), unpack it, and open a terminal in its folder:

```bash
./mjk run scenarios/x500-hover.toml --log flight.json
```

On Windows the program is `mjk.exe`. The programs are not signed, so the system warns the first time. On macOS, run
`xattr -d com.apple.quarantine mjk` once. On Windows, choose **More info**, then **Run anyway**.

**From the source:** you need [git](https://git-scm.com) and [Rust](https://rustup.rs), which fetches the right version by itself.

```bash
git clone https://github.com/MatthewK84/MJKPhysics.git && cd MJKPhysics
```

```bash
cargo run -p mjk-cli --release -- run scenarios/x500-hover.toml --log flight.json
```

The first run compiles the engine. Either way, the Holybro X500 V2 hovers through a push and a knock, and the program prints whether it
did what the scenario asks. To watch that very flight, open the [demo](https://matthewk84.github.io/MJKPhysics/demo/), choose **Film**, then **Open flight…**, and pick `flight.json`.

**Next:** [more to run](#more-to-run), [your own scenario](https://matthewk84.github.io/MJKPhysics/scenarios.html), or
[your own aircraft](https://matthewk84.github.io/MJKPhysics/adding-an-airframe.html).

> [!NOTE]
> **Status: alpha, version 0.1.0.** The physics planned for it is built and [validated](https://matthewk84.github.io/MJKPhysics/validation/full-report.html).
> File formats and interfaces may change in the next minor version ([what a version promises](https://matthewk84.github.io/MJKPhysics/versions.html),
> [changelog](CHANGELOG.md)), and nothing is on crates.io or npm. One gap in the physics is known: at speed, the
> two propellers that were checked lose their thrust sooner than they did in the wind tunnel
> ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).

| | |
|---|---|
| ![The Skywalker X8 over the foothills of the Rocky Mountains](assets/readme/x8-foothills.png) | ![The Holybro X500 V2, half a meter above worn soil and grass](assets/readme/x500-low.png) |
| **Skywalker X8** over [real hills](https://matthewk84.github.io/MJKPhysics/hills.html) near Boulder, Colorado | **Holybro X500 V2** over worn soil and [grass that bends](https://matthewk84.github.io/MJKPhysics/plants.html) under its rotors |
| ![The Aerosonde on its way in the evening](assets/readme/aerosonde-evening.png) | ![The X500's rotor disks in the color of their thrust, with the air on its way through them](assets/readme/x500-loads.png) |
| **Aerosonde** in the [evening light](https://matthewk84.github.io/MJKPhysics/daylight.html) | The [engineering view](https://matthewk84.github.io/MJKPhysics/engineering-view.html): thrust over the disks, and the air through them |

The banner at the top is an illustration, generated from code in [`assets/readme/`](assets/readme/). The film and the pictures are
the viewer's own.

## Contents

- [Quickstart](#quickstart)
- [Documentation](#documentation)
- [Why this exists](#why-this-exists)
- [Design principles](#design-principles)
- [What is modeled, and how we know it is right](#what-is-modeled-and-how-we-know-it-is-right)
- [Airframes](#airframes)
- [Conventions](#conventions)
- [Architecture](#architecture)
- [Rendering](#rendering)
- [Roadmap](#roadmap)
- [More to run](#more-to-run)
- [Contributing](#contributing)
- [Citing](#citing)
- [References](#references)
- [Acknowledgments and trademarks](#acknowledgments-and-trademarks)
- [License](#license)

## Documentation

The engineering book is published at **<https://matthewk84.github.io/MJKPhysics/>**, with its
source in [`docs/`](docs/). It covers conventions and notation, architecture, decision records
for the major design choices, and one page per physical model with its equations, assumptions,
validity range, sources and validation. New words are in its [glossary](https://matthewk84.github.io/MJKPhysics/glossary.html). Equations have stable IDs, such as
`CONV-9`, that code comments cite and CI checks.

## Why this exists

Game physics engines look superb but treat aircraft as boxes with a thrust force. Engineering
simulators are rigorous but rarely pleasant to watch, and their models are often hard to trace back
to a source. MJKPhysics sits between the two:

- **Rigorous enough to check.** Rotor thrust comes from blade element momentum theory, not
  `T = k·ω²`. Attitude is integrated on the rotation group, not by renormalizing a drifting
  quaternion. Turbulence has the spectrum the military specification says it should.
- **Good enough to watch.** The renderer, inputs and camera system are built so that flying a
  Crazyflie through a gust or watching an X8 flare on landing is worth doing for its own sake.
- **Honest about its limits.** Every model page lists where the model stops being valid, and the
  engine flags when a run leaves that range.

## Design principles

1. **The physics is derived, not borrowed.** Engine crates use no third-party physics, math or
   collision libraries. Quaternions, the SO(3) maps, the contact solver and GJK/EPA are written here
   and tested here.
2. **Every model states its assumptions, its validity range and its sources.** Parameters carry a
   unit, a citation and an uncertainty. Leaving a validity range is reported, never silently clamped.
3. **Fidelity is a ladder.** Each subsystem offers selectable tiers, from `T = k·ω²` up to BEMT with
   blade flapping, so the effect of each modeling choice can be shown side by side.
4. **Deterministic.** The same scenario, inputs and seed produce an identical state hash on every
   run, natively and in WebAssembly. Recorded flights replay bit for bit.
5. **Rendering never feeds back into physics.** The viewer reads snapshots; nothing it does can
   change a simulated result.
6. **Checked by tools, not trust.** The code follows NASA/JPL's Power of Ten rules, adapted to
   Rust and TypeScript, and CI enforces each one it can: no recursion (found in the compiled call
   graph), bounded loops, short functions, no `unsafe`, no panicking shortcuts. The tests are
   tested in turn: every change is mutation-tested, and a surviving mutant fails the build.

## What is modeled, and how we know it is right

| Subsystem | Model | Fidelity tiers | Roadmap |
|---|---|---|---|
| Rigid body | Newton–Euler with full inertia tensor and gyroscopic coupling; frame-typed vectors so body and world quantities cannot be mixed | — | [#8](https://github.com/MatthewK84/MJKPhysics/issues/8), [#10](https://github.com/MatthewK84/MJKPhysics/issues/10) |
| Integration | Explicit and semi-implicit Euler, RK4, and Runge–Kutta–Munthe-Kaas on SO(3) | 4 integrators, compared for drift and order | [#11](https://github.com/MatthewK84/MJKPhysics/issues/11), [#12](https://github.com/MatthewK84/MJKPhysics/issues/12) |
| Atmosphere and gravity | U.S. Standard Atmosphere 1976, Sutherland viscosity, WGS-84 normal gravity | constant or altitude-dependent | [#15](https://github.com/MatthewK84/MJKPhysics/issues/15) |
| Rotors | Blade element momentum theory with Prandtl losses; oblique-flow inflow, H-force and first-harmonic flapping; optional Pitt–Peters dynamic inflow; ground effect | `k·ω²` → `C_T(J)` tables → axial BEMT → BEMT + forward flight | [#21](https://github.com/MatthewK84/MJKPhysics/issues/21)–[#24](https://github.com/MatthewK84/MJKPhysics/issues/24) |
| Electric propulsion | BLDC electrical model, ESC latency and slew, Thevenin battery with voltage sag | first-order lag or full electrical | [#19](https://github.com/MatthewK84/MJKPhysics/issues/19), [#20](https://github.com/MatthewK84/MJKPhysics/issues/20) |
| Fixed-wing aerodynamics | Stability-axis coefficient model with nonlinear lift through stall; trim, linearization and modal analysis (short period, phugoid, Dutch roll, roll, spiral) | linear derivatives or nonlinear stall blend | [#44](https://github.com/MatthewK84/MJKPhysics/issues/44), [#47](https://github.com/MatthewK84/MJKPhysics/issues/47), [#48](https://github.com/MatthewK84/MJKPhysics/issues/48) |
| Wind | Shear profiles, Dryden (MIL-F-8785C) and von Kármán (MIL-HDBK-1797) turbulence, 1 − cos gusts, evaluated at each rotor and as rotation rates on wings | steady, turbulent, gust | [#53](https://github.com/MatthewK84/MJKPhysics/issues/53), [#54](https://github.com/MatthewK84/MJKPhysics/issues/54) |
| Contact and collision | GJK/EPA narrowphase, dynamic AABB tree, sequential-impulse solver with warm starting and Coulomb friction, joints, cable-suspended payloads, crashes | — | [#55](https://github.com/MatthewK84/MJKPhysics/issues/55)–[#61](https://github.com/MatthewK84/MJKPhysics/issues/61) |
| Control | Control allocation with priority desaturation; PX4-style cascaded controller; geometric SE(3) controller with differential-flatness feedforward; TECS and L1 guidance for fixed-wing | cascaded PID or geometric | [#25](https://github.com/MatthewK84/MJKPhysics/issues/25)–[#28](https://github.com/MatthewK84/MJKPhysics/issues/28), [#49](https://github.com/MatthewK84/MJKPhysics/issues/49) |
| Sensors | IMU with Allan-variance noise terms, GNSS, barometer, magnetometer (WMM), rangefinder, pitot | ideal or noisy | [#72](https://github.com/MatthewK84/MJKPhysics/issues/72), [#73](https://github.com/MatthewK84/MJKPhysics/issues/73) |
| Interoperability | ArduPilot JSON SITL and PX4 MAVLink lockstep bridges, Python bindings, MCAP logs | — | [#74](https://github.com/MatthewK84/MJKPhysics/issues/74)–[#79](https://github.com/MatthewK84/MJKPhysics/issues/79) |

### How we know it is right

The **[validation report](https://matthewk84.github.io/MJKPhysics/validation/full-report.html)** has all 21 studies in one place, each with what it is held
against, its limits, its results and its known limitations. `mjk validate all` writes it, and CI checks on every pull request
that it still says the same. The studies are of four kinds:

1. **Analytic solutions:** free fall, projectile with linear drag, torque-free precession, the
   intermediate-axis (Dzhanibekov) flip, bouncing and sliding contact, pendulum energy.
2. **Numerical properties:** measured convergence order for every integrator, energy and angular
   momentum drift, and unit-norm preservation on SO(3).
3. **Published data and reference implementations:** propeller performance against the UIUC
   Propeller Data Site, the X500's hover time against Holybro's, the Aerosonde's trim, eigenvalues
   and answers against a separate program written from the textbook, and the X8's coefficients,
   steady flight and poles against the NTNU papers.
4. **Statistical checks:** turbulence power spectra against the Dryden PSD, and IMU noise recovered
   from Allan deviation plots.

No flight of a real aircraft is compared yet.

The tests are checked too. Engine line coverage must stay at or above 90 %, and mutation testing
changes the code in small ways and fails CI if any change goes unnoticed by every test; no mutant
of the engine survives. The
[Engineering standards](https://matthewk84.github.io/MJKPhysics/engineering-standards.html) page
explains what that process found.

Every issue shares one definition of done, kept in the tracking issue
([#1](https://github.com/MatthewK84/MJKPhysics/issues/1)): lint-clean, no `unsafe` in engine crates,
no heap allocation in the step loop, a docs page with numbered equations, and at least one test
against an analytic result or published data.

## Airframes

Each airframe is a TOML file in which every parameter carries a unit, a source and, where known, an
uncertainty. A docs page is generated from each file, so the provenance of every number is visible.

| Airframe | Class | Why it is here | Primary sources | Roadmap |
|---|---|---|---|---|
| [**Bitcraze Crazyflie 2.x**](https://matthewk84.github.io/MJKPhysics/airframes/crazyflie-2.html) | Nano quadrotor | Open hardware with a published system-identification study | Förster (2015); Eschmann, Albani & Loianno (2024) | [#29](https://github.com/MatthewK84/MJKPhysics/issues/29) |
| [**Holybro X500 V2**](https://matthewk84.github.io/MJKPhysics/airframes/holybro-x500-v2.html) | 500 mm quadrotor | PX4's reference airframe; links the sim to PX4's Gazebo model and SITL | PX4 Gazebo `x500` model; Holybro's bench test | [#30](https://github.com/MatthewK84/MJKPhysics/issues/30) |
| [**Aerosonde**](https://matthewk84.github.io/MJKPhysics/airframes/aerosonde.html) | Small fixed-wing | The standard textbook small-UAS model, with a public reference implementation to cross-check against | Beard & McLain (2012); BYU `mavsim_public` | [#50](https://github.com/MatthewK84/MJKPhysics/issues/50) |
| [**Skywalker X8**](https://matthewk84.github.io/MJKPhysics/airframes/skywalker-x8.html) | Flying wing | Wind-tunnel, CFD and flight-test-identified models published by NTNU | Gryte et al. (2018); Reinhardt et al. (2022); Løw-Hansen et al. (2025) | [#51](https://github.com/MatthewK84/MJKPhysics/issues/51) |

Airframes were chosen for the quality of their public data. Aircraft without published aerodynamic
or mass-property data are out of scope until such data exists.

| | |
|---|---|
| [![The Crazyflie 2.x in the viewer](docs/src/images/airframe-crazyflie.png)](https://matthewk84.github.io/MJKPhysics/demo/?scenario=crazyflie-hover) | [![The Holybro X500 V2 in the viewer](docs/src/images/airframe-x500.png)](https://matthewk84.github.io/MJKPhysics/demo/?scenario=x500-hover) |
| **Crazyflie 2.x**, 28 g: [fly it](https://matthewk84.github.io/MJKPhysics/demo/?scenario=crazyflie-hover) | **Holybro X500 V2**, 2 kg: [fly it](https://matthewk84.github.io/MJKPhysics/demo/?scenario=x500-hover) |
| [![The Aerosonde in the viewer](docs/src/images/airframe-aerosonde.png)](https://matthewk84.github.io/MJKPhysics/demo/?scenario=fixed-wing/aerosonde-speeds) | [![The Skywalker X8 in the viewer](docs/src/images/airframe-x8.png)](https://matthewk84.github.io/MJKPhysics/demo/?scenario=fixed-wing/x8-rectangle) |
| **Aerosonde**, 11 kg: [fly it](https://matthewk84.github.io/MJKPhysics/demo/?scenario=fixed-wing/aerosonde-speeds) | **Skywalker X8**, 3.4 kg: [fly it](https://matthewk84.github.io/MJKPhysics/demo/?scenario=fixed-wing/x8-rectangle) |

Another aircraft needs a file and no code: [Adding an airframe](https://matthewk84.github.io/MJKPhysics/adding-an-airframe.html).

## Conventions

Convention errors are the most common simulator bug, so they are fixed before any math is written.
The full specification, with equations, sign tables and the symbol table, is
[`docs/src/conventions.md`](docs/src/conventions.md). In short:

- **Frames:** world is local-level **NED** (flat earth); body is **FRD**; stability and wind axes
  follow Stevens, Lewis & Johnson. Conversion to the renderer's Y-up frame happens in exactly one place.
- **Attitude:** unit quaternion `q_wb`, **Hamilton** convention, scalar first, rotating body vectors
  into the world frame. Euler angles (3-2-1) are used for input and output only, never as state.
- **Units:** SI throughout, with unit suffixes in field names (`mass_kg`, `omega_rad_s`).
- **Multirotor layout:** PX4 quad-X motor numbering and spin directions.
- **Types enforce frames:** `Vec3<Body>` and `Vec3<World>` are different types, so adding a body
  vector to a world vector is a compile error.

## Architecture

```mermaid
flowchart LR
  subgraph engine["Engine crates · no unsafe · no I/O · zero allocation per step"]
    core["mjk-core · errors"] --> math["mjk-math"]
    math --> dynamics["mjk-dynamics"]
    math --> env["mjk-env"]
    dynamics --> aero["mjk-aero"]
    env --> aero
    dynamics --> contact["mjk-contact"]
    dynamics --> control["mjk-control"]
    env --> sensors["mjk-sensors"]
    contact --> sensors
    aero --> sim["mjk-sim"]
    contact --> sim
    control --> sim
    sensors --> sim
  end
  sim --> cli["mjk-cli · batch runs, validation, SITL bridges"]
  sim --> wasm["mjk-wasm"]
  wasm --> viewer["viewer · TypeScript, three.js, WebGPU"]
  sim --> py["mjk-py · Python package"]
```

Arrows point from a crate to the crates that build on it. The layering is enforced by a check over
`cargo metadata`, so an engine crate cannot accidentally depend on a front end.

- **Fixed-step core:** physics runs at a fixed 1 kHz with subsystems (control, sensors) at integer
  divisors. Real-time front ends use an accumulator and interpolate between states for display.
- **Determinism:** transcendental functions go through `libm`, random streams are seeded per
  subsystem, and CI requires a WebAssembly build to print the same state hashes as the native
  build, byte for byte ([Determinism and replay](https://matthewk84.github.io/MJKPhysics/determinism.html)).
- **In the browser:** the engine runs in a Web Worker and hands snapshots to the renderer as
  transferable buffers, so the demo runs on GitHub Pages without cross-origin isolation.

## Rendering

The viewer aims for the look of a modern game engine while staying honest to the simulation:

- Linear HDR pipeline with a physical camera (shutter, aperture, ISO), physically based sun and sky,
  image-based lighting, and cascaded shadow maps.
- Procedural airframes generated from the same files that drive the physics, including propeller
  blades lofted from the BEMT chord and twist distributions.
- **Rotor blur computed, not faked:** when a rotor turns more than one blade spacing during the
  exposure, it is drawn as a disk whose opacity at each radius equals the blade coverage `N·c(r)/(2πr)`.
- Real-world terrain from public elevation models, vegetation that moves with the simulated wind,
  downwash dust driven by momentum-theory induced velocity, and rotor audio at the simulated
  blade-passing frequency.
- An engineering view that overlays thrust, drag, lift distribution and inflow straight from the
  physics snapshot.

## Roadmap

The nine milestones below end in version 0.1.0, tracked in [#1](https://github.com/MatthewK84/MJKPhysics/issues/1). One piece
of work is left: the propeller's thrust at speed
([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).

| Milestone | Delivers | Issues in total |
|---|---|---|
| [M0 · Foundation](https://github.com/MatthewK84/MJKPhysics/milestone/1) | Workspace, lint policy, CI, conventions, docs site, config loading, engineering standards enforced in CI | 7 |
| [M1 · Core dynamics](https://github.com/MatthewK84/MJKPhysics/milestone/2) | Frame-typed math, rigid body, four integrators, deterministic loop, analytic validation | 10 |
| [M2 · Multirotor](https://github.com/MatthewK84/MJKPhysics/milestone/3) | Motor, ESC and battery; BEMT rotors with forward-flight effects; allocation; two controllers; Crazyflie and X500 | 14 |
| [M3 · Renderer foundation](https://github.com/MatthewK84/MJKPhysics/milestone/4) | WebAssembly build, browser viewer, lighting and shadows, rotor blur, piloting, HUD | 11 |
| [M4 · Fixed-wing](https://github.com/MatthewK84/MJKPhysics/milestone/5) | Aerodynamics through stall, trim and modal analysis, TECS/L1 autopilot, Aerosonde and X8 | 10 |
| [M5 · Environment, contact and collision](https://github.com/MatthewK84/MJKPhysics/milestone/6) | Turbulence, GJK/EPA, BVH, sequential impulses, slung payload, crashes | 9 |
| [M6 · Visual fidelity](https://github.com/MatthewK84/MJKPhysics/milestone/7) | Terrain, vegetation, physical atmosphere, post-processing, downwash, audio, replay | 10 |
| [M7 · Sensors, SITL and tooling](https://github.com/MatthewK84/MJKPhysics/milestone/8) | Sensor models, ArduPilot and PX4 SITL, fault injection, Monte Carlo, Python, MCAP logs | 8 |
| [M8 · Showcase and release](https://github.com/MatthewK84/MJKPhysics/milestone/9) | Validation report, benchmarks, live demo, v0.1.0 | 6 |

## More to run

These use the program that the [Quickstart](#quickstart) builds. The book lists
[all of its commands](https://matthewk84.github.io/MJKPhysics/cli.html).

Record the reference scenario and replay it, to the bit:

```bash
cargo run -p mjk-cli --release -- run reference --log run.json
```

```bash
cargo run -p mjk-cli --release -- replay run.json
```

Fly the example quadrotor around a square and check its assertions
([Scenario files](https://matthewk84.github.io/MJKPhysics/scenarios.html)):

```bash
cargo run -p mjk-cli --release -- run scenarios/square.toml
```

Hover the Crazyflie 2.x through a push and a knock
([how it was identified](https://matthewk84.github.io/MJKPhysics/validation/crazyflie.html)):

```bash
cargo run -p mjk-cli --release -- run scenarios/crazyflie-hover.toml
```

Fly the Skywalker X8 around a rectangle and home
([how it follows a route](https://matthewk84.github.io/MJKPhysics/models/fixed-wing-routes.html)):

```bash
cargo run -p mjk-cli --release -- run scenarios/fixed-wing/x8-rectangle.toml
```

The [viewer](https://matthewk84.github.io/MJKPhysics/viewer.html) draws the same flight, with the
elevons moving as simulated: add `?scenario=fixed-wing/x8-rectangle` to its address. With
`?scenario=fixed-wing/x8-foothills` it flies over real hills in Colorado.

Let [ArduPilot](https://matthewk84.github.io/MJKPhysics/ardupilot.html) or [PX4](https://matthewk84.github.io/MJKPhysics/px4.html) fly the X500
through a mission, on Linux. Each script downloads the project's own build:

```bash
cargo build -p mjk-cli --release && autopilots/px4/fly.sh x500-mission
```

Check crate layering, equation citations, links and the Power of Ten rules:

```bash
cargo xtask layering && cargo xtask equations && cargo xtask links && cargo xtask standards
```

[CONTRIBUTING.md](CONTRIBUTING.md) lists the full set of checks CI runs, with the commands.

### Repository layout

```text
crates/
  mjk-core       engine error model, beneath every engine crate
  mjk-math       frame-tagged linear algebra, quaternions, SO(3)
  mjk-dynamics   rigid body, integrators, world loop, trim
  mjk-env        atmosphere, gravity, wind, turbulence
  mjk-aero       rotors, propulsion, fixed-wing aerodynamics
  mjk-contact    collision detection, contact and joint solver
  mjk-control    allocation, controllers, guidance
  mjk-sensors    IMU, GNSS, barometer, magnetometer, range, airspeed
  mjk-sim        world composition, airframes, scenarios
  mjk-mcap       writer of MCAP log files
  mjk-cli        the `mjk` command-line tool
  mjk-wasm       WebAssembly bindings for the browser viewer
  mjk-py         the Python package `mjkphysics`
  mjk-alloc-counter  counting allocator for the zero-allocation test (test support only)
airframes/       airframe files, one per aircraft
autopilots/      missions that ArduPilot and PX4 fly, and how to start them
scenarios/       example scenario files: hover, square, figure-eight, fixed-wing routes
xtask/           repository automation (`cargo xtask layering | equations | links | standards | bench | release`)
tools/analysis/  example notebook that reads an exported flight
docs/            the engineering book (mdBook)
viewer/          browser viewer (TypeScript), and the lint policy shared by all scripts
assets/readme/   the README's illustration, film and pictures, and what makes them
```

## Contributing

Issues are written to be picked up independently: each one has a scope, checkbox acceptance
criteria, references and links to the issues it depends on. Labels group them by area
(`area:aero`, `area:contact`, `area:render`, …) and by kind (`kind:validation`, `kind:infra`).
Before starting, read the principles and definition of done in
[#1](https://github.com/MatthewK84/MJKPhysics/issues/1), and
[CONTRIBUTING.md](CONTRIBUTING.md) for the workflow, the checks to run locally and how CI enforces
each coding rule.

## Citing

If you use MJKPhysics in your work, cite it as [`CITATION.cff`](CITATION.cff) says. GitHub's **Cite this repository** button gives
the same in BibTeX.

## References

Core texts and papers the models are built on; each issue and model page cites its own sources.

- B. L. Stevens, F. L. Lewis, E. N. Johnson, *Aircraft Control and Simulation*, 3rd ed., Wiley, 2015.
- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012.
- J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press, 2006.
- R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control of quadrotor," *IEEE Robotics & Automation Magazine*, 2012.
- J. Solà, "Quaternion kinematics for the error-state Kalman filter," arXiv:1711.02508, 2017.
- H. Munthe-Kaas, "Runge–Kutta methods on Lie groups," *BIT Numerical Mathematics*, 1998.
- T. Lee, M. Leok, N. H. McClamroch, "Geometric tracking control of a quadrotor UAV on SE(3)," IEEE CDC, 2010.
- E. Catto, "Iterative Dynamics with Temporal Coherence," Game Developers Conference, 2005.
- MIL-F-8785C, *Flying Qualities of Piloted Airplanes*, 1980.
- S. Hillaire, "A scalable and production ready sky and atmosphere rendering technique," *Computer Graphics Forum*, 2020.
- J. Förster, "System Identification of the Crazyflie 2.0 Nano Quadrocopter," B.Sc. thesis, ETH Zurich, 2015.
- K. Gryte et al., "Aerodynamic modeling of the Skywalker X8 fixed-wing unmanned aerial vehicle," ICUAS, 2018.

## Acknowledgments and trademarks

The airframe models depend on data published by Bitcraze and ETH Zurich (Crazyflie), the PX4
project and Holybro (X500), the BYU MAGICC Lab (Aerosonde reference code), NTNU (Skywalker X8) and
the UIUC Propeller Data Site. Thank you for making it public.

Crazyflie is a trademark of Bitcraze AB. Holybro, PX4, ArduPilot, Aerosonde and Skywalker are
trademarks of their respective owners. Names are used only to identify the aircraft and software
being modeled; this project is not affiliated with or endorsed by any of them, and no
manufacturer artwork or logos are used.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in
the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any
additional terms or conditions.
