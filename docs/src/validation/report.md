**Pass:** all 21 studies.

### Equations of motion

**Against:** Closed-form solutions: free fall, linear drag, torque-free precession, the intermediate-axis flip, and each integrator's order of convergence. [All its numbers](README.md#analytic-checks).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Closed forms: 18 checked, nearest its limit: Convergence order: RKMK4, translation (linear drag) | 0.02 | ≤ 0.2 | Pass |

**Known limitations**

- Translation and rotation are checked apart; the whole-vehicle studies couple them.
- The flip is held to its period, not to its whole path.

### Integrators

**Against:** The energy and angular momentum of a tumbling body over 100 s, which should not change. [All its numbers](../models/integrators.md#study-rk4-with-renormalization-against-rkmk4).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Energy, largest relative change, RKMK4 at 1 ms | 7.3e-14 | none | Reported |
| Angular momentum, largest relative change, RKMK4 at 1 ms | 1.4e-12 | none | Reported |
| Attitude quaternion's norm, farthest from 1, RKMK4 at 1 ms | 1.1e-14 | none | Reported |

**Known limitations**

- A comparison of methods, with no limit; the orders of convergence above have limits.

### Determinism

**Against:** A replay of the recorded inputs, by the fingerprint of every bit of the state. CI holds the WebAssembly build to the same page. [All its numbers](../determinism.md).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Fingerprints that the replay repeats | 11 of 11 | all | Pass |

**Known limitations**

- Only targets with IEEE 754 double precision: x86-64, arm64 and WebAssembly.

### Atmosphere

**Against:** The printed tables of the U.S. Standard Atmosphere, 1976, from 0 to 20 km. [All its numbers](../models/atmosphere.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Heights: 6 checked, nearest its limit: 11000 m, in units of the fourth figure | 0.10 | ≤ 0.50 | Pass |

**Known limitations**

- A standard day in dry air: no weather and no humidity.

### Turbulence

**Against:** The Dryden and von Kármán spectra of MIL-F-8785C, band by band. [All its numbers](../models/wind.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Spectra in bands, from 1: 56 checked, nearest its limit: Dryden, Along the wind | 0.10 | ≤ 0.12 | Pass |
| Variances, from 1: 10 checked, nearest its limit: Dryden, Pitching | 0.02 | ≤ 0.05 | Pass |

**Known limitations**

- Held to the specification, not to wind measured outdoors.
- The specification was written for piloted airplanes, so its rolling, pitching and yawing gusts are untested for aircraft of a few meters.

### Motor and speed controller

**Against:** Closed forms of a DC motor's steady speed, time constant and supply power, and of the controller's delay and slew. [All its numbers](../models/motor.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Closed forms: 13 checked, nearest its limit: Small-signal time constant, 1 % step at 80 % duty | 5.3e-4 (relative) | ≤ 1e-2 | Pass |

**Known limitations**

- No heating, torque ripple or inductance, and no motor test bench to compare with.

### Battery

**Against:** Closed forms of the charge used, the sag and its recovery, and the time to cutoff. [All its numbers](../models/battery.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Closed forms: 9 checked, nearest its limit: Steady-state drop below OCV, 10 A, after 300 s | 7.3e-8 V | ≤ 1e-6 V | Pass |

**Known limitations**

- One temperature, no aging, and no measured discharge to compare with.

### Propeller

**Against:** UIUC's measurements of the APC Slow Flyer 10×4.7 and of its own DA4002 9×6.75, with airfoil data chosen before the comparison and nothing fitted. [All its numbers](../models/propeller.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Slow Flyer, static points: 16 checked, nearest its limit: ΔC_T at 6528 rpm | 0.0101 | ≤ 0.0130 | Pass |
| Slow Flyer, runs whose thrust falls with climb speed | 4 of 4 | all | Pass |
| Slow Flyer, wind-tunnel points within the same allowance | 1 of 68 | none | Reported |
| DA4002, static points within the same allowance | 8 of 19 | none | Reported |
| DA4002, wind-tunnel points within the same allowance | 52 of 75 | none | Reported |

**Known limitations**

- **Known gap.** In the wind tunnel the model loses its thrust sooner than the propellers did: the Slow Flyer beyond an advance ratio of about 0.12, and the DA4002, whose airfoil is published, beyond about 0.75 and at any below about 3500 rpm. The Slow Flyer's static points and trend decide this study, and the other points only show the gap ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).

### Rotor drag

**Against:** A line through the origin, as identified multirotors show, and the axial solution at rest. [All its numbers](../models/rotor-oblique.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Farthest from a line, of the largest drag | 3.21 % | ≤ 5.00 % | Pass |
| Loads at rest, beside the axial solution's | the same bits | the same bits | Pass |

**Known limitations**

- No measured edgewise data exist for a rotor modeled here. Beside another 10-inch rotor in NASA's wind tunnel, the drag grows too slowly with rotor speed.

### Dynamic inflow

**Against:** The quasi-steady rotor once the flow has settled, and the time constant that Pitt and Peters' theory gives. [All its numbers](../models/rotor-oblique.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Settled thrust and torque, from the quasi-steady ones in hover | 0.44 % | ≤ 1.00 % | Pass |
| Time constant, from the theory's | 4.48 % | ≤ 5.00 % | Pass |

**Known limitations**

- Three states with one spread along the blade, and no vortex-ring state.

### Rotor model tiers

**Against:** One another, at the hover where the simpler tiers are calibrated. [All its numbers](../models/rotor-tiers.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Loads at hover: 8 checked, nearest its limit: Tier 1, thrust | 0.00 % | ≤ 1.00 % | Pass |

**Known limitations**

- Braking and fast descent are flagged, not predicted, at every tier.

### Body drag and ground effect

**Against:** Closed forms: a fall with quadratic drag, terminal speed, and Cheeseman and Bennett's ground effect. [All its numbers](../models/body-aero.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Closed forms: 9 checked, nearest its limit: Free fall: distance fallen in 3 s | 3.6e-12 m | ≤ 1e-9 m | Pass |

**Known limitations**

- No measured drag or ground effect of the aircraft modeled here.

### Cascaded controller

**Against:** Rise times, overshoots and ends set for each loop, on the example quadrotor. [All its numbers](../models/flight-control.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Rise times: 9 checked, nearest its limit: Roll | 114.2 ms | ≤ 120.0 ms | Pass |
| Overshoots: 9 checked, nearest its limit: Climb | 5.79 % | ≤ 10.00 % | Pass |
| Ends, from the step: 9 checked, nearest its limit: Pitch rate | 3.79 % | ≤ 5.00 % | Pass |
| Every rotor at its most in the climb before the release | yes | yes | Pass |
| Fastest descent after a climb at full thrust | 0.000 m/s | ≤ 0.500 m/s | Pass |

**Known limitations**

- Flown on the true state, without sensors or an estimator.

### Geometric controller

**Against:** The cascaded controller on a figure-eight, and recovery from knocks of up to 178°. [All its numbers](../models/flight-control.md#the-study-1).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| RMS error on the figure-eight | 17.2 mm | < 74.2 mm, the cascade's | Pass |
| Upright again after a knock: 15 checked, nearest its limit: 150° of pitch | 2.932 s | ≤ 3.500 s | Pass |
| Back in place after a knock: 15 checked, nearest its limit: 178° of roll and pitch | 2.818 s | ≤ 6.000 s | Pass |

**Known limitations**

- Flown on the true state, without sensors or an estimator.
- It has no integral action, so a steady wind leaves a steady error.

### One mission at every rotor tier

**Against:** Tier 3, over a climb, a hover and a 35 m leg. [All its numbers](../models/rotor-tiers.md#one-mission-at-every-tier).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Distances from the mission's end: 5 checked, nearest its limit: Tier 3 | 9.2 cm | ≤ 10.0 cm | Pass |
| Rotor speeds in hover, from tier 3's: 5 checked, nearest its limit: Tier 0 | 0.04 % | ≤ 1.00 % | Pass |

**Known limitations**

- The tiers are compared with one another, not with a flight log.

### Crazyflie 2.x and Holybro X500 V2

**Against:** Momentum theory, the published gains' loops on paper, and Holybro's hover time; with the example quadrotor beside them. [All its numbers](multirotor-report.md).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Example: Thrust less weight, over the weight | 0 | ≤ 1e-6 | Pass |
| Example: Farthest from its start in 10 s | 0.0013 mm | ≤ 1 mm | Pass |
| Crazyflie: Thrust less weight, over the weight | 0 | ≤ 1e-6 | Pass |
| Crazyflie: Farthest from its start in 10 s | 0.0000 mm | ≤ 1 mm | Pass |
| X500: Thrust less weight, over the weight | 3.3e-16 | ≤ 1e-6 | Pass |
| X500: Farthest from its start in 10 s | 0.0003 mm | ≤ 1 mm | Pass |
| Example: Difference from momentum theory, 0 to 5 m/s climb | 2.7e-15 | ≤ 1e-6 | Pass |
| X500: Difference from momentum theory, 0 to 5 m/s climb | 2.9e-15 | ≤ 1e-6 | Pass |
| Example: Least power over momentum theory's, 0 to 5 m/s | 1.358 | ≥ 1 | Pass |
| Example: Least rise in power per 0.5 m/s | 0.677 W | > 0 W | Pass |
| X500: Least power over momentum theory's, 0 to 5 m/s | 1.449 | ≥ 1 | Pass |
| X500: Least rise in power per 0.5 m/s | 1.930 W | > 0 W | Pass |
| Example: Departure from a line, to 5 m/s | 4.09 % | ≤ 5 % | Pass |
| X500: Departure from a line, to 5 m/s | 4.21 % | ≤ 5 % | Pass |
| Crazyflie: Rate steps' overshoot, farthest from the paper loop's | 1.0 points | ≤ 5 points | Pass |
| Crazyflie: Largest overshoot of the six other steps | 10.6 % | ≤ 25 % | Pass |
| Crazyflie: Farthest from the step at the end, nine steps | 1.3 % | ≤ 10 % | Pass |
| X500: Rate steps' overshoot, farthest from the paper loop's | 1.0 points | ≤ 5 points | Pass |
| X500: Largest overshoot of the six other steps | 17.3 % | ≤ 25 % | Pass |
| X500: Farthest from the step at the end, nine steps | 6.7 % | ≤ 10 % | Pass |
| Example: 20° of roll at full thrust, from it after 2 s | 0.4 % | ≤ 10 % | Pass |
| Example: Largest rotor thrust over its limit | 1.000 | ≤ 1 | Pass |
| Crazyflie: 20° of roll at full thrust, from it after 2 s | 0.1 % | ≤ 10 % | Pass |
| Crazyflie: Largest rotor thrust over its limit | 1.000 | ≤ 1 | Pass |
| X500: 20° of roll at full thrust, from it after 2 s | 0.3 % | ≤ 10 % | Pass |
| X500: Largest rotor thrust over its limit | 1.000 | ≤ 1 | Pass |
| X500: Hover time, from Holybro's ~18 min | -4.1 % | ± 10 % | Pass |
| Studies of their models that pass | 8 of 8 | all | Pass |

**Known limitations**

- No flight log is compared.
- The motors' and propellers' data are the makers' and other authors', not measured here.

### Aerosonde

**Against:** A separate program written from the textbook: trims, linear models, eigenvalues and answers to doublets. [All its numbers](aerosonde-report.md).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Steady flights, as a share: 20 checked, nearest its limit: effects of the state at 25 m/s | 3.0e-7 | ≤ 1.0e-3 | Pass |
| Answers to doublets, as a share: 9 checked, nearest its limit: Aileron | 2.7e-10 | ≤ 1.0e-3 | Pass |
| Yaw damper's gain, from the one the textbook prints | 0.0003 s | ≤ 0.0005 s | Pass |
| Yaw damper's washout, from the one the textbook prints | 0.0028 rad/s | ≤ 0.0050 rad/s | Pass |

**Known limitations**

- One author wrote both programs, so a wrong reading of the textbook could be in both.
- It is the textbook's teaching model, not flight data of the real aircraft.

### Skywalker X8

**Against:** The papers of 2018 and 2025: coefficients, a steady flight, its linear model and its poles. [All its numbers](skywalker-x8-report.md).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Coefficients: 12 checked, nearest its limit: Gryte and others, 2018 | rounding | ≤ 1e-13 | Pass |
| Steady flight: 7 checked, nearest its limit: Aileron (°) | 0.62 | ≤ 0.70 | Pass |
| Entries of the linear model: 104 checked, nearest its limit: the one that the paper gives as -0.24 | 0.05 | ≤ 0.06 | Pass |
| Poles: 5 checked, nearest its limit: Roll | 2.80 % | ≤ 5.00 % | Pass |

**Known limitations**

- The throttle's effect on the forward acceleration is 18 % below the paper's, for a reason not known, and has no limit.
- No flight log is compared: the papers' are not published.

### Fixed-wing routes

**Against:** The planned route: a rectangle turned both ways, and changes of airspeed. [All its numbers](../models/fixed-wing-routes.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Beside the rectangle: 2 checked, nearest its limit: Skywalker X8 | 2.57 m | ≤ 3.00 m | Pass |
| Beside the rectangle: 2 checked, nearest its limit: Aerosonde | 1.12 m | ≤ 1.50 m | Pass |
| Height around the rectangle: 4 checked, nearest its limit: Skywalker X8 | 0.28 m | ≤ 0.40 m | Pass |
| Height through changes of airspeed: 2 checked, nearest its limit: Aerosonde | 0.31 m | ≤ 0.40 m | Pass |

**Known limitations**

- Calm air, and limits set a little above what the aircraft fly, to catch a change for the worse.

### Contact and joints

**Against:** Textbook scenes: bouncing, sliding, toppling, stacks, pendulums and Newton's cradle. [All its numbers](contact-report.md).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Closed forms: 25 checked, nearest its limit: Height of the top one | 1.6e-3 m | ≤ 2e-3 m | Pass |

**Known limitations**

- Newton's cradle needs small gaps between its balls.
- No measured landing is compared.

### Inertial sensors

**Against:** The noise configured, recovered from 24 hours of readings by their Allan deviation. [All its numbers](../models/inertial-sensors.md#validation).

| Check | Result | Limit | Verdict |
|---|---:|---:|---|
| Coefficients recovered: 6 checked, nearest its limit: Accelerometer, bias instability B | 1.72 % | ≤ 5.00 % | Pass |
| Slopes of each noise alone: 3 checked, nearest its limit: Rate random walk | 0.006 | ≤ 0.050 | Pass |

**Known limitations**

- No recording of a real sensor is compared.
