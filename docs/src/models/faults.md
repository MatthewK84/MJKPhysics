# Faults

- **Issue:** [#76](https://github.com/MatthewK84/MJKPhysics/issues/76)
- **Code:** `mjk_sim::flight::faults::Faults`, `mjk_sim::config::Fault`, `mjk_aero::propulsion::Pack::fail_cells`
- **Equation prefix:** `FLT`

## Summary

Parts that fail at a time the scenario sets: a motor, a propeller, an ESC or cells of the battery. Each is one of a
scenario's [`[[events]]`](../scenarios.md#events), so it comes at the same tick in every run and in every replay.
What breaks because the aircraft hits something is on the page about [crashes](crash.md).

## Assumptions

1. **A failed motor is an open circuit.** Its windings carry no current, so it neither drives nor brakes. A motor that seizes
   would stop its propeller, which this does not cover.
2. **An ESC that loses its motor drives nothing until it finds it again.** A real one gives torque in jerks both ways; here
   those cancel.
3. **A damaged propeller gives less of everything,** as [after a strike](crash.md#assumptions): thrust, torque and drag in the
   same proportion. Its mass stays on the aircraft, 16 g of the X500's 2 kg.
4. **A failed cell is a short circuit:** no voltage and no resistance. The other cells do not notice.
5. **The flight controller is not told.** It flies on with the motors and propellers it knew. It does measure the
   battery's voltage.

## Equations

A motor that nothing drives has the current $`i`$ of a [motor](motor.md) at no voltage without braking:

```math
i = 0, \qquad J\dot\omega = -K_t i_0 - Q \qquad\text{while } t_f \le t < t_f + T
\qquad\text{(FLT-1)}
```

$`t_f`$ is when it fails, and $`T`$ how long the ESC takes to find it again: forever for a motor that failed.

A rotor with a damaged propeller has the share $`k`$ of its loads, which is the product of what a crash leaves,
[Eq. (CRA-4)](crash.md#what-a-strike-breaks), and of what each damage since then has left:

```math
k = k_\text{crash} \prod_j k_j
\qquad\text{(FLT-2)}
```

A battery of $`n`$ cells, $`n_f`$ of which have failed, has the voltage behind its resistance and the resistance of the rest,
in [Eq. (BAT-4)](battery.md):

```math
E = (n - n_f)\,(V_\text{oc} - v_1), \qquad R = (n - n_f)\,R_0
\qquad\text{(FLT-3)}
```

The [cutoff](battery.md) still divides the voltage by all $`n`$ cells, as an ESC does that counted them when it was plugged
in. So a battery that is low already can disconnect when a cell fails.

A damaged propeller can also have a new imbalance $`m e`$. The force $`F`$ with which it pulls on its hub, in
[Eq. (IMU-14)](inertial-sensors.md), is then

```math
F = m e\,\omega^2
\qquad\text{(FLT-4)}
```

Only the [inertial sensors](inertial-sensors.md) feel it, as they do any propeller's imbalance.

## Validity range

Any rotor and any number of cells that the airframe has; others are refused before the flight. An imbalance is from 0 to
10,000 g·mm: 10 g a meter from the axis.

## Parameters

All of them are in the scenario. The airframe files name no failure rates.

## Implementation notes

- A fault applies between two steps, at the first tick at or after its time. The motor or the propeller is
  different from the next step on.
- An aircraft without faults flies the same to the last bit as before there were any: the shares are then exactly 1.
- The state's fingerprint has how many events have been applied, which with the scenario says everything about its faults.

## Validation

`crates/mjk-sim/tests/faults.rs`, with the X500 in hover:

- **A failed motor** changes nothing before its tick, draws no current from then on, and only slows down.
- **Friction.** A rotor that loses its motor slows by its propeller's torque and its friction; one that loses its propeller speeds
  up by the propeller's torque. The two changes of the first tick differ by $`K_t i_0/J`$, to 5 %.
- **A damaged propeller** keeps its share of the thrust to $`10^{-12}`$ N. With 0.75 left on one, the X500 levels off within 0.3 m of
  its height.
- **An ESC that loses its motor for 50 ms** lets it slow down for 50 ticks and speeds it up on the next. The X500 catches itself.
- **A failed cell** of four takes a quarter of the voltage. All four gone, every rotor runs down.
- **An imbalance of 50 g·mm** swings the accelerometer by $`F/m`$, less what its filter takes.
- **A recorded flight with a fault** replays bit for bit.

`crates/mjk-aero/tests/battery.rs`: a battery with failed cells is one with fewer cells.

## Limits

- **Timed, not conditional.** A fault cannot wait for a height or a speed.
- **Quadrotors only,** as all [events](../scenarios.md#events). Fixed-wing routes have none.
- **The viewer shows what a fault does, not what failed.** A propeller that is gone is still drawn, and turns.

## References

- M. W. Mueller, R. D'Andrea, "Stability and control of a quadrocopter despite the complete loss of one, two, or three
  propellers," IEEE International Conference on Robotics and Automation, 2014: the maneuver that a quadrotor without a propeller
  needs, which the controllers here do not fly.
