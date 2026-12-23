# Rotor fidelity tiers

- **Issue:** [#23](https://github.com/MatthewK84/MJKPhysics/issues/23)
- **Code:** `mjk_aero::rotor::{RotorModel, RotorTier, AdvanceTable, calibrate, advance_table}`,
  `mjk_sim::config::{rotor_model, hover_calibration}`, `mjk_sim::validation::rotor_tiers`
- **Equation prefix:** `ROTT`

## Summary

A rotor can be modeled at four levels of fidelity, from two numbers to the blades in oblique
flow. The simpler tiers are cheap and are what most multirotor simulators use; the blade element
tiers know about climb, descent and forward flight. Every tier answers the same call,
`RotorModel::loads(speed, wind, spin, air)`, in rotor axes, so a vehicle can change tier without
changing anything else.

| Tier | Name in a file | Model | Sees |
|---:|---|---|---|
| 0 | `coefficients` | $`T = k_T\Omega^2`$, $`Q = k_Q\Omega^2`$, (ROTT-1) | Rotor speed |
| 1 | `table` | $`C_T(J)`$ and $`C_P(J)`$, (ROTT-2) to (ROTT-4) | Rotor speed and axial speed |
| 2 | `bemt` | [Blade element momentum theory](propeller.md) in axial flow | Rotor speed, axial speed, air |
| 3 | `bemt-oblique` | The same [in oblique flow](rotor-oblique.md), with flapping blades if hinged | The full relative wind |

Tiers 0 and 1 can be written in the airframe file from measurements, or generated from the
blades. Generated, they pass through the blade element solve at one point, the hover calibration:
sea level, at the rotor speed where each rotor carries an equal share of the weight. All four
tiers then give the same thrust and torque there, and the study below shows where they part.

## Assumptions

1. **Rotor axes,** as for the [oblique model](rotor-oblique.md): thrust along the rotor's axis,
   the H-force against the edgewise motion. The [body aerodynamics](body-aero.md)
   ([#24](https://github.com/MatthewK84/MJKPhysics/issues/24)) place the loads on the body; the
   coupling to the rigid body in flight comes with the vehicle loop
   ([#26](https://github.com/MatthewK84/MJKPhysics/issues/26)).
2. **Tiers 0 to 2 see only the axial part of the wind.** Tiers 0 and 1 have no blades, so their
   in-plane forces, hub moments and flapping are zero; tier 2 solves with the edgewise speed set
   to zero.
3. **Tier 0 ignores the air:** its coefficients hold the density of the point they came from.
   Tier 1 scales with the density through (ROTT-4).
4. **Quasi-steady loads.** No tier carries inflow states of its own. Tier 3 may be flown with Pitt
   and Peters' dynamic inflow, whose states belong to the
   [vehicle](vehicle.md#induced-flow)
   ([#109](https://github.com/MatthewK84/MJKPhysics/issues/109)).
5. **The calibration point is hover at sea level** in the 1976 standard atmosphere, each rotor
   carrying the airframe's weight at standard gravity divided by the number of rotors.

## Equations

### Tier 0

```math
T = k_T\,\Omega^2, \qquad Q = k_Q\,\Omega^2, \qquad P = Q\,\Omega
\qquad\text{(ROTT-1)}
```

### Tier 1

The advance ratio from the rotor speed in revolutions per second, the diameter and the axial
speed $`V_z`$ (positive in climb):

```math
n = \frac{\Omega}{2\pi}, \qquad J = \frac{V_z}{n D}
\qquad\text{(ROTT-2)}
```

Between table points $`J_k < J < J_{k+1}`$ each coefficient is linear; outside the table it is held
at the nearer end and the loads are flagged `outside_table`:

```math
C(J) = C_k + \left(C_{k+1} - C_k\right)\frac{J - J_k}{J_{k+1} - J_k},
\qquad C(J) = C_0 \ \text{for}\ J \le J_0, \qquad C(J) = C_{K-1} \ \text{for}\ J \ge J_{K-1}
\qquad\text{(ROTT-3)}
```

Thrust, power and torque:

```math
T = C_T\,\rho\,n^2 D^4, \qquad P = C_P\,\rho\,n^3 D^5, \qquad Q = \frac{P}{\Omega}
\qquad\text{(ROTT-4)}
```

### Calibration

The calibration speed $`\Omega_c`$ is where the axial blade element solve in hover carries the
rotor's share of the weight $`W = m g_0`$ among $`N_r`$ rotors:

```math
T_{\mathrm{BEMT}}(\Omega_c,\ V_z = 0,\ \rho_0) = \frac{m\,g_0}{N_r}
\qquad\text{(ROTT-5)}
```

It is found by doubling a speed from 1 rad/s until the thrust is reached, at most 40 times, and
then halving the bracket 60 times; the upper end of the bracket is kept, so the calibration
thrust is reached or just exceeded. Thrust rises with speed in hover, so the bracket holds one
root.

### Generated tiers

At the calibration point, with $`T_c`$ and $`Q_c`$ the blade element thrust and torque and
$`n_c = \Omega_c/2\pi`$, tier 0's coefficients and tier 1's table at $`K`$ evenly spaced advance
ratios up to $`J_{\max}`$ are

```math
k_T = \frac{T_c}{\Omega_c^2}, \quad k_Q = \frac{Q_c}{\Omega_c^2}, \qquad
J_k = \frac{k\,J_{\max}}{K - 1}, \quad
C_{T,k} = \frac{T_{\mathrm{BEMT}}(\Omega_c,\ J_k n_c D)}{\rho_0\,n_c^2 D^4}, \quad
C_{P,k} = \frac{P_{\mathrm{BEMT}}(\Omega_c,\ J_k n_c D)}{\rho_0\,n_c^3 D^5}
\qquad\text{(ROTT-6)}
```

with $`J_{\max} = 1`$ and $`K = 41`$. At $`\Omega_c`$ in hover, (ROTT-1) gives $`T_c`$ and $`Q_c`$ by
construction and (ROTT-4) at $`J_0 = 0`$ gives them back too, so tiers 0 to 3 agree there to
rounding.

## Validity range

- **Tier 0:** hover and slow flight near the calibration speed. It ignores climb, descent and
  forward flight, and the change of the coefficients with Reynolds number.
- **Tier 1:** axial flow within the table; outside it the nearer end is used and flagged. A
  generated table covers $`0 \le J \le 1`$; descent, $`J < 0`$, is held at hover.
- **Tiers 2 and 3:** as for the [propeller](propeller.md#validity-range) and
  [oblique](rotor-oblique.md#validity-range) models; tier 2 ignores the edgewise speed.
- **Every tier refuses** a rotor speed that is not positive and finite, an axial speed that is
  not finite, and an edgewise speed that is negative or not finite.

## Parameters

| Symbol | Meaning | Unit | Typical value | Source |
|---|---|---|---|---|
| $`k_T`$ | Thrust coefficient of tier 0 | N·s²/rad² | $`10^{-5}`$ for a 10-inch propeller | Thrust-stand data, or generated |
| $`k_Q`$ | Torque coefficient of tier 0 | N·m·s²/rad² | $`2\times10^{-7}`$ | Thrust-stand data, or generated |
| $`(J, C_T, C_P)`$ | Tier 1's table, 2 to 64 points, $`J`$ rising | — | UIUC wind-tunnel runs | Measurements, or generated |
| $`D`$ | Diameter | m | 0.254 | Manufacturer |
| Blade, airfoil, hinge | As in the [propeller](propeller.md) and [oblique](rotor-oblique.md) models | | | |

## Implementation notes

- **One enum.** `RotorModel` holds the tier's data by value; it is `Copy` and a call of `loads`
  allocates nothing, at any tier. A test counts allocations over a calibration, a generated
  table and 40 loads of each tier.
- **Fixed work.** A calibration costs at most 100 axial solves; a generated table, one per point.
  Tier 1's lookup scans at most 64 points.
- **The same refusals everywhere.** `loads` checks its inputs before choosing the tier, so every
  tier refuses the same inputs with the same errors.
- **In the airframe file** a propeller names its tier with `model`, and may give
  `coefficients`, a `table`, a `blade` with a built-in `airfoil` and its `stations`, and a
  `flap` hinge; the [configuration page](../configuration.md#rotor-models) lists the fields. A
  run overrides the tier through `rotor_model(airframe, rotor, Some(tier))`, and a
  [scenario file](../scenarios.md) overrides it for every rotor with `rotor_model`. The settings
  `inflow` and `rotor_inflow` choose dynamic inflow the same way, at tier 3 only.

## Validation

### Unit tests

- **Agreement at the calibration point:** tiers 0 to 3, generated from a hinged 10-inch
  propeller, give the calibration's thrust, torque and power to $`10^{-12}`$, and nothing is
  flagged.
- **The calibration is the least speed** that reaches the thrust, to the bisection's
  resolution; a thrust below that of 1 rad/s is found by halving alone; a thrust beyond 40
  doublings is an error.
- **Tier 0** scales with the speed squared and ignores the wind, to the bit.
- **Tier 1** gives the blade element solve's thrust and torque at its own points to
  $`10^{-12}`$ N; it is linear between points, held and flagged beyond both ends.
- **Tier 2 ignores the edgewise wind** to the bit, and tier 3 with no edgewise wind is tier 2.
- **Every refusal and error,** for the tables, coefficients, calibration and generated tables.
- **The airframe format:** the example's 10×4.7 is the propeller study's to $`10^{-9}`$, every
  tier can be chosen for it, written coefficients and tables are used as written, and each
  missing or refused field is named.

### Where the tiers diverge

`mjk validate rotor-tiers` builds the four tiers of the [example quadrotor](../airframes/example-quadrotor.md)'s
first rotor, the APC Slow Flyer 10×4.7 from the UIUC geometry and the E63 polars, with rigid
blades. The criterion, fixed before the comparison: at the calibration point tiers 0 to 3 are
within 1 % of the calibration in thrust and torque. A fifth series is tier 1 loaded from the UIUC
wind-tunnel run at 4014 rpm, the run nearest the hover speed. It shows a measured table in use
and is outside the check: the run starts at $`J = 0.142`$, so hover is held there and reads
about 11 % below the blade element hover thrust. Three sweeps then leave the calibration point:
climb speed from 0 to 10 m/s, edgewise speed from 0 to 15 m/s ($`\mu \approx 0.27`$), and rotor
speed from 70 % to 130 %.

{{#include ../validation/rotor-tiers.md}}

*Generated by `mjk validate rotor-tiers`, plot included. A test fails if this page no longer
matches the code, and CI requires the WebAssembly build to print the same bytes.*

- **Climb:** tier 0 keeps its hover thrust at every climb speed, 3.3 N too much at 10 m/s,
  where the blades have passed zero thrust. A generated tier 1 follows the blades to 0.1 % of
  the hover thrust, the error of linear interpolation between its points.
- **Forward flight:** tiers 0 to 2 see no edgewise flow; tier 3 gains half again its hover thrust by
  15 m/s, as the advancing blade's dynamic pressure grows faster than the retreating blade's
  falls, and carries an H-force that grows almost linearly.
- **Rotor speed:** tiers 0 and 1 scale exactly with $`\Omega^2`$; the blades do not, because the
  polars change with Reynolds number. They part by 2.5 % of the hover thrust at 70 % and 6.5 % at 130 %.
- **The measured table** sits above the model in climb, the known gap of the propeller study
  ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)).

### One mission at every tier

The sweeps prescribe the flow; `mjk validate tier-mission` lets it follow from flight. The example
quadrotor flies one mission four times under its [cascaded controller](flight-control.md): a
climb, a hover, a leg north that reaches $`\mu \approx 0.2`$, and time to settle. Only the
rotors' tier changes. A fifth flight, "Tier 3, lagged," gives tier 3 the
[vehicle's dynamic inflow](vehicle.md#induced-flow). The gains are the same, and so is the allocator, built from tier 0's
coefficients at every tier.

The criteria were fixed before the comparison: every tier ends within 10 cm of the mission's end,
and in the hover tiers 0 to 2 turn their rotors within 1 % of tier 3's speed. Differences in the
climb and the leg are reported, not judged. The end was first measured 0.5 s after the leg. Tier 3
**failed** there, at 10.3 cm, because the controller's integrals, wound up by the leg, were still
unwinding. The limit was kept and the time to settle lengthened to 3 s. The lagged flight came later
([#109](https://github.com/MatthewK84/MJKPhysics/issues/109)) and is held to the same limits.

{{#include ../validation/tier-mission.md}}

*Generated by `mjk validate tier-mission`, plot included. Tier 3 solves the blades at 24 azimuths,
so the study takes about ten minutes. Tests fly short pieces of it; CI flies it whole, natively and
in WebAssembly, and requires both to match this page byte for byte.*

- **Hover:** the tiers agree, as they do at the calibration point.
- **Climb:** tier 0 ignores the climb and stays within 6 cm. At tiers 1 to 3 the inflow takes
  thrust away, as in the climb sweep, so the vehicle sinks 13 to 15 cm below its path until the
  controller has turned the rotors up, and spends 9 to 10 % more energy than tier 0. Tiers 2 and 3
  are the same here: there is no edgewise flow.
- **Speeding up, to about 8.8 s:** the vehicle leans forward by up to 30°, so part of its forward
  speed is a climb along the rotors' axes, of about 4 m/s. At the same rotor speed tiers 1 and 2
  lose a quarter of their thrust and sink 35 and 32 cm. Tier 3 loses only a sixth, because its
  edgewise flow gives some back, and sinks 14 cm.
- **Braking, after about 8.8 s:** the vehicle leans back and the air comes up through the rotors.
  Tier 1 holds its hover coefficients there. Tier 2 gains up to 18 % thrust at the same rotor
  speed, and tier 3 up to 54 %, from the edgewise flow and the flow from below together. Tier 3
  rises 39 cm above its path while its motors slow, and slower rotors at the same airspeed are why
  its largest advance ratio is 0.24 rather than 0.20.
- **Settling:** the integrals wound up by the leg decay slowly, with time constants near
  $`K_p/K_i`$, 8 s horizontally and 5 s vertically. Tier 3, pushed farthest, ends farthest away.
- **Energy:** while speeding up, every tier that sees the climb along the axes pays for it: tiers 1
  and 2 use about 20 % more than tier 0 and tier 3, with its edgewise gain, 7 % more. Tier 3 is the
  cheapest over the mission only because it brakes with the least power, which the next paragraph
  says not to rely on.

- **With the lag:** the flight is close to tier 3's until the braking. It sinks 11 cm rather than
  13 cm in the climb, and 14 cm in both while speeding up. While braking it rises 33 cm rather than
  39 cm. From 9.1 to 9.8 s the air comes up through its disks and their wakes are held. On the
  machine this page was written on, forward flight takes about 0.9 s of computing for each second
  flown, against 54 s at tier 3, because the inflow is stepped rather than solved for.

**The braking is outside every model's range.** From about 8.8 s to the end of the leg the flow
comes up through the disks at up to about 3 m/s, less than twice the hover's induced velocity, where
momentum theory does not hold. Tiers 2 and 3 flag `vortex_ring_state` there, tier 1 flags
`outside_table`, and for 1.6 s tier 3 also has annuli whose inflow it cannot bracket. The lagged flight flags its held
wakes. Tier 0 has no flags to raise. How far each tier rises while braking, and how much energy it saves, therefore
shows how the models differ, not what the vehicle would do. The same flags show late in the hover,
as the vehicle settles onto its path at under 1 cm/s, where they matter little.

## Limitations

- **Braking and descent are not predicted** at any tier: see the flags above. Neither is any
  tier compared with a flight test.
- **Quasi-steady unless asked:** only tier 3 can lag, and only when `inflow` or `rotor_inflow` says
  `dynamic`.
- **One calibration point.** Generated coefficients are exact only at hover at sea level; tier 0
  at another density keeps the sea-level thrust.
- **One airfoil is built in,** the E63; others join the `mjk_sim::airfoils` library with their
  provenance.
- **Loads are in rotor axes;** the [body aerodynamics](body-aero.md) place them on the body.

## References

- J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press,
  2006. Momentum and blade element theory (Ch. 2 and 3), forward flight (Ch. 5).
- J. B. Brandt, M. S. Selig, "Propeller performance data at low Reynolds numbers," 49th AIAA
  Aerospace Sciences Meeting, AIAA 2011-1255, 2011.
- UIUC Propeller Data Site, volume 1, https://m-selig.ae.illinois.edu/props/propDB.html: files
  `apcsf_10x4.7_geom.txt` and `apcsf_10x4.7_kt0836_4014.txt`.
- R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control
  of quadrotor," *IEEE Robotics & Automation Magazine*, vol. 19, no. 3, pp. 20–32, 2012.
