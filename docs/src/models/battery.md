# Battery

- **Issue:** [#20](https://github.com/MatthewK84/MJKPhysics/issues/20)
- **Code:** `mjk_aero::propulsion::{OcvTable, Cell, RcPair, Pack, BatteryState, ConstantCurrent,
  PowerSystem, BusRotor, Bus, CutoffEvent}`, `mjk_sim::config::battery_model`,
  `mjk_sim::validation::battery`
- **Equation prefix:** `BAT`

## Summary

The battery supplies the ESCs. Each cell is a Thevenin equivalent circuit (Chen and Rincón-Mora,
2006): an open-circuit voltage that depends on the state of charge, a series resistance
$`R_0`$, and one RC pair $`R_1 \parallel C_1`$ for the polarization that builds up under load and
relaxes at rest. A pack is $`n`$ identical cells in series. The state of charge is counted from
the charge drawn.

The model has three tiers, chosen by the parameters an airframe gives:
- **Ideal source:** no cell resistance and no RC pair. The voltage follows the open-circuit
  voltage only.
- **Resistive:** $`R_0`$ only. The voltage sags at once under load and recovers at once.
- **Thevenin:** $`R_0`$ and an RC pair. The voltage also sags and recovers over $`R_1C_1`$.

The pack's terminal voltage is every ESC's supply, and the motors' current sets that voltage, so
the two are solved together in every stage of the integrator. The voltage sags under load and
the motors slow with it. When the voltage per cell falls below the cutoff, the pack disconnects
for the rest of the run, and each motor coasts or brakes as its ESC does at zero supply.

## Assumptions

1. **Temperature is not modeled.** $`R_0`$, $`R_1`$, $`C_1`$ and the open-circuit voltage curve
   are constant. Real cells sag more when cold.
2. **Cells are identical and balanced.** Each carries the pack current and has the same state of
   charge, so the pack is one cell scaled by $`n`$.
3. **One RC pair.** Diffusion slower or faster than $`R_1C_1`$ is not modeled; Chen and
   Rincón-Mora use two pairs for minutes-long transients.
4. **The capacity is the charge available from full to empty at any current.** There is no
   rate-capacity (Peukert) effect and no recovery of capacity at rest.
5. **The ESCs are lossless,** so a rotor draws $`d\,i`$ from the bus (MOT-10), and the
   lag-tier motor, which has no electrical model, draws nothing.
6. **The cutoff is checked once per physics step,** after the step, and latches: the pack stays
   disconnected for the rest of the run.

## Equations

With $`q`$ the charge drawn since full and $`Q`$ the capacity, the state of charge is

```math
\mathrm{SoC} = 1 - \frac{q}{Q}
\qquad\text{(BAT-1)}
```

and the charge drawn grows with the pack current $`i`$, positive on discharge:

```math
\dot q = i
\qquad\text{(BAT-2)}
```

The voltage $`v_1`$ across a cell's RC pair charges toward $`iR_1`$ with time constant
$`\tau = R_1C_1`$:

```math
\dot v_1 = \frac{i}{C_1} - \frac{v_1}{R_1 C_1}
\qquad\text{(BAT-3)}
```

The terminal voltage of $`n`$ cells in series:

```math
V = n\left(\mathrm{OCV}(\mathrm{SoC}) - v_1 - i R_0\right)
\qquad\text{(BAT-4)}
```

The open-circuit voltage is linear between the table's points $`(s_k, V_k)`$, and continues
along the end segments beyond them:

```math
\mathrm{OCV}(s) = V_k + \left(V_{k+1} - V_k\right)\frac{s - s_k}{s_{k+1} - s_k}, \qquad
s_k \le s < s_{k+1}
\qquad\text{(BAT-5)}
```

**The bus.** With $`E = n(\mathrm{OCV} - v_1)`$ the voltage behind the pack's resistance
$`R = nR_0`$, and $`I(V) = \sum_k d_k\,i_k(d_kV)`$ the current the rotors draw at bus voltage
$`V`$ through (MOT-1), (MOT-2) and (MOT-10), the bus voltage is the root of

```math
V + R\,I(V) - E = 0
\qquad\text{(BAT-6)}
```

Each motor's current does not fall as its voltage rises, so the left side rises strictly with
$`V`$ and the root is unique. It lies between $`E`$ and the voltage the pack would show if the
current stayed at its open-circuit value:

```math
V \in \left[\min\!\left(E,\ E - R\,I(E)\right),\ \max\!\left(E,\ E - R\,I(E)\right)\right]
\qquad\text{(BAT-7)}
```

A braking motor returns current, $`I < 0`$, and lifts the bus above $`E`$.

**Cutoff.** With $`v_{\text{cut}}`$ the cutoff per cell, the pack disconnects at the first step
after which

```math
V/n < v_{\text{cut}} \quad\Rightarrow\quad V = 0,\ i = 0 \ \text{for the rest of the run}
\qquad\text{(BAT-8)}
```

### Closed forms

For the open-circuit voltage linear in the state of charge, $`\mathrm{OCV}(s) = a + bs`$, a pack
at rest and full that delivers a constant current $`i`$ from $`t = 0`$ has, per cell,

```math
v(t) = a + b\left(1 - \frac{it}{Q}\right) - iR_0 - iR_1\left(1 - e^{-t/\tau}\right)
\qquad\text{(BAT-9)}
```

It drops by $`iR_0`$ at once, then by $`iR_1`$ more over $`\tau`$. Once the transient has died
away, the voltage sits a fixed amount below the open-circuit voltage:

```math
n\,\mathrm{OCV} - V \to n\,i\left(R_0 + R_1\right)
\qquad\text{(BAT-10)}
```

When the load ends with the RC pair at $`v_1(0)`$, the voltage recovers toward the open-circuit
voltage:

```math
V(t) = n\left(\mathrm{OCV} - v_1(0)\,e^{-t/\tau}\right)
\qquad\text{(BAT-11)}
```

## Validity range

- **State of charge within the table.** Outside it, (BAT-5) continues along the end segments
  rather than holding the end value, and `Pack::within_table` reports it; nothing is clamped.
  An over-discharged pack shows a state of charge below zero.
- **Currents of a few C.** The Thevenin model fits LiPo cells from rest to a few times their
  capacity per hour; at very high rates the polarization is not linear in current.
- **Step size:** the physics step must resolve the RC time constant, typically tens of seconds,
  which any rate the motors need resolves with room to spare.
- **Cutoff timing:** detected within one physics step of the crossing.

## Parameters

Every electrical parameter is per cell.

| Symbol | Meaning | Unit | Airframe field | Source |
|---|---|---|---|---|
| $`n`$ | Cells in series | — | `battery.cells` | Airframe file |
| $`Q`$ | Capacity | A·s | `battery.capacity` (`mAh`) | Airframe file |
| $`R_0`$ | Series resistance of a cell | Ω | `battery.cell_resistance` (zero if left out) | Airframe file |
| $`R_1`$ | RC-pair resistance of a cell | Ω | `battery.rc_resistance` | Airframe file |
| $`C_1`$ | RC-pair capacitance of a cell | F | `battery.rc_capacitance` | Airframe file |
| $`v_{\text{cut}}`$ | Cutoff voltage per cell | V | `battery.cutoff_voltage` (no cutoff if left out) | Airframe file |
| $`(s_k, V_k)`$ | Open-circuit voltage table, 2 to 32 points | —, V | `[[battery.ocv]]` with `soc` and `voltage` | Airframe file |

`rc_resistance` and `rc_capacitance` come together or not at all. A LiPo cell is typically
4.2 V full and 3.3 V near empty, with $`R_0`$ of a few milliohms to tens of milliohms.

## Implementation notes

- **The coupled system.** `PowerSystem` holds the pack and a fixed-size array of rotors, and
  implements `System` and `LieSystem` over `PowerState`: the battery's two states and each
  rotor's speed. Every integrator steps it alike, and it allocates nothing; a test takes 10⁴
  RKMK4 steps of four rotors under a counting allocator.
- **The bus voltage** is solved in every stage by 64 bisection steps in the bracket of (BAT-7).
  They shrink a bracket up to 10 kV wide to under 10⁻¹⁵ V, so the result is the root to the last
  bit, the solve cannot fail to converge, and every step costs the same.
  - Holding the previous step's voltage instead would add a one-step lag that changes with the
    step size, so it was not used.
- **The cutoff is discrete.** A model calls `PowerSystem::check_cutoff` once per step, as
  `Model::after_step` does in the validation. It returns a `CutoffEvent` with the time and the
  voltage per cell the first time, and latches. The cutoff is part of the state hash.
- **The OCV table holds at most 32 points** in a fixed array, so a pack is `Copy` and reading it
  never allocates.
- **A NaN is never hidden.** A NaN speed or state makes the bus voltage or current NaN.

## Validation

`mjk validate battery` runs the pack through the simulation loop and compares it with the closed
forms: `World` with RKMK4 at 1 kHz.
- **The test pack** is three illustrative LiPo-like cells: 3000 mAh, $`R_0`$ = 10 mΩ, and an RC
  pair of 8 mΩ and 2500 F ($`\tau`$ = 20 s), with an open-circuit voltage linear from 3.5 V to
  4.2 V so (BAT-9) holds exactly.
- **The battery-fed motor** rows use a flat 3.7 V curve and a 2 s RC pair, so the operating point
  holds still, and the motor study's 2212-class motor.
- **Each tolerance** is ten times an error estimate computed before the run, rounded up to a
  power of ten, as in the [analytic suite](../validation/README.md#analytic-checks).

{{#include ../validation/battery.md}}

*Generated by `mjk validate battery`. A test fails if this table no longer matches the code, and
CI requires the WebAssembly build to print the same bytes.*

**The acceptance criteria are rows 1 to 3.**
- **The instantaneous drop** is $`n\,iR_0`$, exactly.
- **The RC transient** matches (BAT-9) at one time constant to rounding.
- **The steady state** sits $`n\,i(R_0 + R_1)`$ below the open-circuit voltage, to within the
  $`e^{-15}`$ of the transient left after 300 s.

**The voltage sag feeds the motor** (rows 6 and 7): the bus settles at the open-circuit voltage
less the pack's resistance times the motor's current, and the motor turns at the steady speed
(MOT-5) for that voltage. **The cutoff** (rows 8 and 9) fires within a step of the closed-form
crossing, and the pack then delivers nothing.

Unit tests in `mjk-aero` check the table's interpolation and limits, each tier, the bus solve
against (BAT-4) and the motors' current, braking that lifts the bus, the lag tier, and the
cutoff latch with both braking modes. Tests in `mjk-sim` load the per-cell parameters and refuse
malformed ones.

## Limitations

- **No temperature or aging:** resistance and capacity are those of one cell at one temperature.
- **One RC pair:** slow diffusion over minutes is folded into $`R_1C_1`$.
- **No cell imbalance:** the weakest cell reaches the cutoff first in a real pack; here all are
  alike.
- **No recovery after cutoff:** the latch is for the run, as a flight controller's failsafe or a
  protection circuit would act.
- **No vehicle yet:** the pack drives motors on a bench. Rotor forces exist
  ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)); the vehicle that carries the pack
  comes with the rotor tiers ([#23](https://github.com/MatthewK84/MJKPhysics/issues/23)).

## References

- M. Chen, G. A. Rincón-Mora, "Accurate electrical battery model capable of predicting runtime
  and I–V performance," *IEEE Transactions on Energy Conversion*, vol. 21, no. 2, pp. 504–511,
  2006. The Thevenin equivalent with an open-circuit voltage against state of charge.
