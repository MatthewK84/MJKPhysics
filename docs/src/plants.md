# Plants

Around the camera the ground is covered with grass, blade by blade
([#63](https://github.com/MatthewK84/MJKPhysics/issues/63)). The scenario's wind bends it, gusts pass over it, and
the air that the rotors push down blows it aside.

## Grass

A blade's place, height and color follow from its number in a grid over the ground, so it is the same blade whenever
the camera comes back. Near the camera the blades are closest together. Each level after that has a quarter of them.
Toward the end of a level the others sink into the ground, so nothing jumps, and beyond the last level the grass is
in the [photo of the ground](ground.md) alone.

| `?quality=` | From blade to blade | All of them up to | Some of them up to |
|---|---|---|---|
| `low` | no blades | | |
| `medium` | 3 cm | 4.5 m | 18 m |
| `high` | 2 cm | 6 m | 48 m |
| `ultra` | 1.6 cm | 8 m | 64 m |

Grass grows where the ground is drawn as grass: not on concrete or asphalt, on worn soil or on rock, and shorter in
woods. A blade is 6 to 11 cm tall. It leans by itself, and the wind of speed $`u`$ bends it by up to 75° more:
$`1 - e^{-(u / 7\ \text{m/s})^2}`$ of that. That curve is chosen by eye. The blades cast no shadows, and nothing that
touches them bends them.

## Wind

The plants move in the steady wind 2 m above the ground, as the scenario's [profile](models/wind.md) has it. Near the
ground wind is uneven: over open grass its speed varies with a standard deviation of 24% of its mean, 2.5 times the
friction velocity. The grass is drawn with patches of that strength, 6 m and 1.5 m wide, which the wind carries along.
They are not the eddies that the engine's turbulence shakes the aircraft with.

A gust is the engine's own, Eqs. (WIND-18) and (WIND-19). In the engine it has a time at which the aircraft meets it,
and no place. The viewer has the steady wind carry it over the ground: at the aircraft the plants bend as the aircraft
feels it, a meter upwind a little sooner, and a meter downwind a little later. Without a steady wind it passes at 1 m/s,
as in the engine. Up to four gusts are drawn.

## Air from the rotors

Rotors that hover with the thrust $`T`$ and all their disks' area $`A`$ in air of the density $`\rho`$ push the air
through at the speed of momentum theory:

```math
v_h = \sqrt{\frac{T}{2 \rho A}}
\qquad\text{(WASH-1)}
```

Below them the air is up to twice as fast, and the jet keeps the momentum $`T`$ each second as it takes more air along.
From where a free jet would be faster than $`2 v_h`$ it slows with the distance $`z`$:

```math
w(z) = \frac{2 v_h}{1 + z / L},
\qquad
L = \frac{7.1 \sqrt{T / \rho}}{2 v_h}
\qquad\text{(WASH-2)}
```

The time that air takes to come down at that speed says how far the wind, or the aircraft's own motion, carries the
jet to the side before it meets the ground. There it spreads. M. Poreh, Y. G. Tsuei and J. E. Cermak measured the
fastest air at the distance $`r`$ from below a jet that starts at the height $`h`$ (*Investigation of a Turbulent
Radial Wall Jet*, Journal of Applied Mechanics, 1967):

```math
u(r) = 1.32\,\frac{\sqrt{T / \rho}}{h} \left(\frac{r}{h}\right)^{-1.1}
\qquad\text{(WASH-3)}
```

Nearer to the middle than the fastest place the speed falls to 0. That place is at 1.75 radii of a disk with the area
$`A`$, or at a quarter of the height if that is farther. For low rotors Eq. (WASH-3) then gives 1.6 to 2.1 $`v_h`$ there.
Helicopters' outwash was measured to come near 2 $`v_h`$, and to be fastest at 1.7 to 1.8 radii
([NASA](https://ntrs.nasa.gov/citations/20160006428)).

What it leaves out: all rotors count as one jet, the density is that at sea level, and the wash of a propeller that
pulls forward is not drawn.

## Checks

| Claim | Check |
|---|---|
| The wash is Eq. (WASH-3), and near 2 $`v_h`$ for low rotors | `viewer/tests/unit/plants.test.ts` |
| A gust passes over a place upwind sooner, and downwind later, by the distance over the wind's speed | the same file |
| At the aircraft the wind that moves the plants is the one it flies in | `viewer/tests/engine.test.ts`, within 1 cm/s, before, in and after a gust |
| The graphics card has the same air as those tests | `viewer/tests/browser/plants.spec.ts` compares 150,000 places in a gust with rotors above, within 2 mm/s |
| Blades bend when the gust is there, and not before | the same file: the middle of the time in which blades 6 m upwind, below and 6 m downwind of the aircraft are lower, within 0.25 s of 9, 12 and 15 s |
| Squares of grass cover the ground around the camera once | `viewer/tests/unit/plants.test.ts` |
