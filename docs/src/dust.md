# Dust and spray

Rotors close to the ground blow the grass aside, raise dust from bare soil, and spray from water
([#67](https://github.com/MatthewK84/MJKPhysics/issues/67)). How much follows from their thrust, their size and their
height. Fly the scenario `x500-dust` to see all three: it hovers 0.5 m over the worn soil north of the apron, and
then over the pond beyond it.

The air along the ground is the one that moves the plants, Eq. (WASH-3) in [Plants](plants.md#air-from-the-rotors).

## Dust

Wind that blows over soil makes grains of sand jump, and they knock the fine dust loose. What counts is the friction
velocity $`u_*`$: 8% of the jet's speed, as the logarithmic law has it for air that is fastest 3 cm above soil with a
roughness of 0.2 mm. B. R. White measured how much sand jumps along a strip 1 m wide each second (_Soil Transport by
Winds on Mars_, Journal of Geophysical Research, 1979):

```math
Q = 2.61\,\frac{\rho}{g}\,u_*^{3} \left(1 - \frac{u_{*t}}{u_*}\right) \left(1 + \frac{u_{*t}}{u_*}\right)^{2}
\qquad\text{(DUST-1)}
```

Below $`u_{*t} = 0.25`$ m/s, air of 3.1 m/s, nothing moves. The dust that goes up from each square meter each second
is a share of that,

```math
F = \alpha\, Q, \qquad \alpha = 0.01\ \text{m}^{-1}
\qquad\text{(DUST-2)}
```

which is the most that is usual: J. F. Kok and others give 0.00001 to 0.01 for different soils ([_The physics of
wind-blown sand and dust_](https://arxiv.org/abs/1201.4353), 2012). Grass holds back 97% of the dust. Concrete and asphalt have 1% of
what soil has.

A gram of dust stops 0.5 m² of light. After 2.5 s, 37% of it is still in the air.

## Spray

Wind makes waves grow on still water, and tears them apart, once it is faster than

```math
U_c = \sqrt{\frac{2 \sqrt{\sigma\, g\, \rho_w}}{\rho}} = 6.6\ \text{m/s}
\qquad\text{(DUST-3)}
```

with the surface tension $`\sigma`$ and the density $`\rho_w`$ of water (Kelvin and Helmholtz). What faster air tears
off is taken to grow with its pressure on the water:

```math
S = 0.003\,\frac{\rho\,(U^{2} - U_c^{2})}{U_c}
\qquad\text{(DUST-4)}
```

The factor is chosen by eye. The drops are 0.05 mm wide, so that a gram of them stops 0.06 m² of light. After 1.5 s,
37% are still in the air.

## Where it goes

Every tenth of a second the wash throws up a ring, from where the air is fastest to where it is too slow. The parts
of the ring go out with 30% to 90% of the speed of Eq. (WASH-3). For a part that begins $`r_0`$ from the middle that
gives, without small steps from picture to picture,

```math
r(t) = \left(r_0^{2.1} + 2.1\, k\, u(r)\, r^{1.1}\, t\right)^{1 / 2.1}
\qquad\text{(DUST-5)}
```

where $`u(r)\, r^{1.1}`$ is the same at every $`r`$. The scenario's wind carries the parts along, they rise, and each
grows as the jet gets thicker. A ring is drawn for 4 s. Since only the age of a ring counts, a moment of a flight looks
the same whether you fly up to it, go back to it or open the page at it.

| `?quality=` | Small clouds in each ring |
| ----------- | ------------------------- |
| `low`       | 16                        |
| `medium`    | 24                        |
| `high`      | 48                        |
| `ultra`     | 96                        |

## The pond

North of the apron lies a shallow pond, 12 m wide. It reflects the sky, but not the aircraft, and it has no waves.
The engine knows nothing of it: to a flight the pond is ground like any other.

## Checks

| Claim                                                                                                | Check                                                                                                             |
| ---------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| Nothing is raised below the two speeds, and dust goes with the third power of the speed far above it | `viewer/tests/unit/raised.test.ts`                                                                                |
| Parts of a ring go as fast as the air where they are                                                 | the same file, against the slope of Eq. (DUST-5)                                                                  |
| A moment has the same rings however one gets there                                                   | the same file                                                                                                     |
| The graphics card has the same formulas                                                              | `viewer/tests/browser/raised.spec.ts`, within 0.3% at 65,000 speeds and ages                                      |
| Spray stops as much light as its mass should                                                         | the same file: 88%, since the thinnest clouds are left out and the oldest fade                                    |
| The X500 raises visibly more than the Crazyflie, 3 rotor radii up over the same soil                 | the same file: seen from above, its dust stops 5.1% of the light as far as 8 radii out, and the Crazyflie's 0.35% |
