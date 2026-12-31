# Where the lift is carried

- **Issue:** [#68](https://github.com/MatthewK84/MJKPhysics/issues/68)
- **Code:** `mjk_aero::rotor::DiskLoading`, `mjk_aero::fixed_wing::LiftSpread`, `mjk_sim::loading`
- **Equation prefix:** `LOAD`

## Summary

How a rotor's thrust is spread over its disk, and a wing's lift along its span, at any moment of a
flight. The flight itself needs only the sums, which other models give. This page reads the spread
out of the same state, for a picture or a log, and **changes nothing in the flight**.

- **Rotors with blades.** The [blade elements](propeller.md) already know what each piece of blade
  carries at each angle. Their loads are kept apart instead of added up.
- **Rotors in the coefficient tiers**, which most example flights use for their speed: the coefficients say how much
  thrust there is, and the blades of the same propeller say how it is spread. A propeller whose file has no
  blades presses on the air evenly.
- **The main wing.** The [coefficients](fixed-wing-aero.md) say how much lift and rolling moment there is.
  Prandtl's lifting line says how a wing of this planform spreads them.

`mjk run <scenario.toml> --loading <file.csv>` [logs it](../cli.md#the-loading-log), and
`flight.loading()` gives it to [a page](../bindings.md#where-the-load-is).

## Assumptions

1. **One turn of a rotor is a moment.** The pressure on a sector is the mean over a turn of the blades, not
   what the disk feels as a blade passes.
2. **The wing's lift is all of the aircraft's.** The coefficients do not say how much of the lift is on the tail
   or the fuselage, so the main wing is shown with all of it.
3. **The wing is straight.** The lifting line does not know of sweep, which moves lift toward the tips of a
   flying wing such as the X8, nor of winglets.
4. **The spread is that of attached flow.** In a stall the sum is right and the shape is not.
5. **Ailerons and elevons roll as a twist would.** The lift that makes a rolling moment rises evenly
   along the span, and does not jump where a control surface begins.

## Equations

### Rotors

The disk between the blades' root and tip is cut into 8 rings of one width and 24 sectors, the angles at
which the [oblique solve](rotor-oblique.md) takes the blades. Sector 0 is the trailing one, and they are
counted the way the rotor turns, so that the blades advance in sector 6. Where a sector carries
$`\Delta T`$ over a turn, the pressure there is

```math
p = \frac{\Delta T}{\Delta A}, \qquad
\Delta A = \frac{\pi\,(r_o^2 - r_i^2)}{24}
\qquad\text{(LOAD-1)}
```

An annulus of blade elements from $`a`$ to $`b`$ may lie in two rings. Each gets the share

```math
s = \frac{\max\!\left(0,\ \min(b, r_o) - \max(a, r_i)\right)}{b - a}
\qquad\text{(LOAD-2)}
```

of its thrust. A ring's induced velocity is the mean of its annuli's, by the width that lies in it.

A rotor that flies without blades has the thrust $`T`$ of its own model. Glauert's momentum theory gives its mean
induced velocity in an axial wind $`V_z`$ and an edgewise wind $`V_x`$, for a rotor of radius $`R`$:

```math
v = \frac{T}{2\rho\pi R^2\sqrt{V_x^2 + (V_z + v)^2}}
\qquad\text{(LOAD-3)}
```

The right side falls as $`v`$ grows, so halving an interval finds the one solution. A propeller whose file has no
blades has this $`v`$ and the pressure $`T/(\pi R^2)`$ everywhere.

If the file has blades, the flow is spread along them as in a hover, by the profile $`g(r)`$ of the
[dynamic inflow](rotor-oblique.md#loads-in-a-given-induced-flow), and rises toward the trailing edge as in the steady
state of Pitt and Peters' skewed wake:

```math
v(r,\psi) = g(r)\,v + \frac{15\pi}{32}\tan\frac{\chi}{2}\;v\,\frac{r}{R}\cos\psi, \qquad
\tan\frac{\chi}{2} = \frac{V_x}{\sqrt{V_x^2 + (V_z + v)^2} + V_z + v}
\qquad\text{(LOAD-9)}
```

In that flow the blades carry $`T_b`$ with a pressure $`p_b`$, and

```math
p = \frac{T}{T_b}\,p_b
\qquad\text{(LOAD-10)}
```

has their shape and the thrust that the flight had.
Near the ground, or with part of a blade gone, the vehicle's rotor pushes $`k`$ times as hard as it does alone
([ground effect](body-aero.md), [crashes](crash.md)). The pressure is multiplied by the same factor, so the
sectors add up to the thrust that the vehicle feels:

```math
T = k \sum p\,\Delta A
\qquad\text{(LOAD-4)}
```

### The wing

With the place along the span $`b`$ written as an angle, the circulation is a sum of sines, and the lift per meter
follows from it:

```math
y = -\frac{b}{2}\cos\theta, \qquad
\Gamma = 2 b V_a \sum_{n=1}^{24} A_n \sin n\theta, \qquad
l = \rho V_a \Gamma = 4\,\bar q\,b \sum_{n=1}^{24} A_n \sin n\theta
\qquad\text{(LOAD-5)}
```

Each piece of the wing meets the air at its own angle $`\alpha(\theta)`$ less the downwash of the whole wing.
For a thin section of chord $`c`$, whose lift slope is $`2\pi`$, that is Prandtl's equation:

```math
\sum_{n=1}^{24} A_n \sin n\theta\,(\sin\theta + n\mu) = \mu \sin\theta\,\alpha(\theta), \qquad
\mu = \frac{\pi c(\theta)}{2 b}
\qquad\text{(LOAD-6)}
```

It is solved at 24 angles for three wings: one at an even angle of attack, one whose angle rises from the left tip
to the right, and one with the twist of the real one. The first is scaled to 1 N in all, $`e(y)`$, and the second to a
moment of 1 N·m, $`r(y)`$. The third, for 1 Pa of dynamic pressure, has as much of the first taken away as leaves
no lift in all, $`t(y)`$: a washed-out wing loses at the tips what it gains in the middle. The lift per meter
is

```math
l(y) = L\,e(y) - M_x\,r(y) + \bar q\,t(y), \qquad
L = \bar q\,S\,C_L
\qquad\text{(LOAD-7)}
```

with the lift and the rolling moment $`M_x`$ of the [coefficients](fixed-wing-aero.md), so that over the 24
strips of the span, each $`\Delta y`$ wide,

```math
\sum l\,\Delta y = L, \qquad
-\sum y\,l\,\Delta y = M_x
\qquad\text{(LOAD-8)}
```

A strip's angle of attack is between its chord line and the air that meets it a quarter chord behind the
leading edge. That air's velocity includes the turning of the aircraft: in a roll the wing that goes
down meets it from below.

## Parameters

None of its own. It reads the blades, coefficients and wing of the [airframe file](../configuration.md), and the state.

## Validity range

The sums hold wherever the models that give them do. The shape along the wing is best for a straight wing of
an aspect ratio above about 5 in attached flow; the engine does not check either. The aircraft here have 15.2 (Aerosonde)
and 5.9 (X8, whose sweep of 27° the shape leaves out). A disk that is stopped has no pressure and no induced flow.

## Implementation notes

- The lifting line is solved once per aircraft, by elimination with pivots. After that a moment costs three
  multiplications a strip.
- The blade elements are solved for each reading, so a flight whose loading nobody asks for pays nothing. In a
  browser on the development container a reading takes about 0.1 ms without blades and 1 ms with them. Only the tiers whose
  blades find their own induced flow at each step take 5 to 20 ms, as their steps do.
- Rotors come in the order of the airframe file. The directions of sectors 0 and 6 are given in body axes, so that
  a picture needs to know nothing about the rotor's axis or its turn.

## Validation

| Property                                                                                                  | Check                                                      |
| --------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------- |
| The sectors add up to the thrust of the loads, for 5, 24 and 25 annuli, with and without flapping         | `crates/mjk-aero/tests/disk_loading.rs`, to 1 part in 10¹⁰ |
| A hover is even around the disk; in forward flight the advancing side carries more                        | the same file                                              |
| A disk without blades follows momentum theory in hover, climb, descent and fast forward flight            | the same file, to 10⁻⁵ m/s                                 |
| A thrust from another model has the blades' own spread in a hover, and the slope of a skewed wake forward | the same file, to 1 part in 10⁶ and 10⁻⁹ m/s               |
| An elliptic wing has elliptic lift, and Prandtl's answers for its roll and its twist                      | `crates/mjk-aero/tests/lifting_line.rs`, within 1.2%       |
| The strips add up to the lift and the rolling moment                                                      | the same file, to 10⁻¹⁰                                    |
| In flight, near the ground and after a crash, each disk adds up to the thrust in the telemetry            | `crates/mjk-sim/tests/loading.rs`, to 1 part in 10⁹        |
| A rotor that flies with coefficients is spread as the same rotor flown with its blades                    | the same file, within 2% on each ring of a hover           |
| What a page is shown is what the command line logs                                                        | `viewer/tests/loading.test.ts`, to the bit                 |

## References

- L. Prandtl, "Tragflügeltheorie", _Nachrichten von der Gesellschaft der Wissenschaften zu Göttingen_, 1918.

<!-- typos: off -->

- H. Glauert, _The Elements of Aerofoil and Airscrew Theory_, Cambridge University Press, 1926.

<!-- typos: on -->

- D. M. Pitt, D. A. Peters, "Theoretical prediction of dynamic-inflow derivatives," _Vertica_, vol. 5, no. 1, pp. 21–34, 1981.
- J. G. Leishman, _Principles of Helicopter Aerodynamics_, 2nd ed., Cambridge University Press, 2006.
