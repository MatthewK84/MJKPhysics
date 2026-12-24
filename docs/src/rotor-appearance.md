# Rotor appearance

A camera sees a propeller as blades, as a smear or as a disk, depending on how far the blades turn while
its shutter is open. The viewer works out which from the rotor's own speed in the simulation, so a rotor
that speeds up looks it.

| `?at=2.5` | `&shutter=8000` | `&shutter=4000&readout=30` |
|---|---|---|
| ![An X500 whose propellers are faint disks](images/rotors-disk.png) | ![The same moment with sharp, straight blades](images/rotors-short.png) | ![The same moment with bent blades](images/rotors-rolling.png) |

All three show the X500 at the same moment of `scenarios/x500-hover.toml`.

## The angle

The engine adds up each rotor's angle from its speed at every 1 ms step and reports it with the
[state](bindings.md#the-state). It is counted beside the physics, which doesn't use it: a flight and its
fingerprint are the same as without it. The page can't work the angle out itself, because it sees a state
only every 8 ms, in which a Crazyflie's propeller turns more than twice.

Between two states the page blends angles linearly. A rotor's speed changes by at most 3.7 rad/s from
one step to the next in the example flights, so the angle drawn is off by less than 2°.

## The blur

A rotor of speed $`\omega`$ sweeps this angle while the shutter is open for $`t`$:

```math
\theta = |\omega|\,t
\qquad\text{(BLUR-1)}
```

The [daylight](daylight.md) has $`t = 1/125`$ s at all times of day.

Seen along the rotor's axis, a blade of chord $`c`$ and twist $`\beta`$ is $`c\cos\beta`$ wide, which is
the angle $`w = c\cos\beta/r`$ at radius $`r`$. With $`N`$ blades the spacing is $`S = 2\pi/N`$. Over
whole turns, blades therefore cover a point for this share of the time:

```math
\sigma(r) = \frac{w}{S} = \frac{N\,c(r)\cos\beta(r)}{2\pi r}
\qquad\text{(BLUR-2)}
```

A film or sensor that sees a dark blade for a share of the time and the ground for the rest records the
average of the two. That is what a surface with that opacity looks like, so the coverage is the opacity.

Over a part of a turn, the coverage depends on where the point is. Let $`u`$ be the angle from the
middle of a blade, halfway through the sweep, to the point. The blade covers it for as long as the
sweep, moved along with it, overlaps:

```math
\sigma(r, u) = \frac{1}{\theta'}\sum_{k=-1}^{1}
\operatorname{clamp}\!\left(\frac{\theta' + w}{2} - |u + kS|,\ 0,\ \min(\theta', w)\right),
\quad \theta' = \min(\theta, S),\ |u| \le \frac{S}{2}
\qquad\text{(BLUR-3)}
```

At $`\theta = S`$ the terms add up to $`w`$ everywhere, so (BLUR-3) is (BLUR-2) there and a smear
settles into a disk by itself. For two blades and 1/125 s that is at 393 rad/s, or 3,750 rpm. An X500
hovers well above it.

Past the first spacing a real picture keeps a faint ripple, because the last part of the sweep covers
some places once more than others. The viewer leaves it out.

## From blades to blur

The blur is flat. While a blade is still recognizable, a flat one would look wrong from the side, so
slow propellers are drawn as solid blades. They hand over while the sweep grows from a quarter of a
blade's width to all of it, both at 75% of the radius.

Meanwhile the share shown as blur, $`s`$, grows from 0 to 1. The solid blades are drawn over the blur
with the opacity $`1 - s`$. Two layers of half the opacity let through a quarter of the light, not half,
so a plain fade would make the propeller flicker. For the two together to have the opacity
$`(1-s)\,\sigma_0 + s\,\sigma`$, where $`\sigma_0`$ is 1 under a solid blade and 0 elsewhere, the blur
needs the opacity

```math
b = \frac{s\,\sigma}{1 - (1-s)\,\sigma_0}
\qquad\text{(BLUR-4)}
```

It is held to $`4s`$, because the solid blade's edge is not exactly where the flat one's is.

## Two other cameras

Both are off unless the address asks for them, and both keep the picture's brightness.

- **`?shutter=2000`** opens the shutter for 1/2000 s. Blades look sharp and seem to jump, stand still
  or turn backward, because the screen shows them only so many times a second, as under a
  stroboscope.
- **`?readout=16`** reads the picture row by row from top to bottom, over 16 ms, as most phone cameras
  do. Each row sees the blades at its own time: in (BLUR-3) they have turned further by $`\omega`$ times
  the time from the middle row to it. With a short shutter this bends the blades. Only the propellers
  are drawn this way, not the vehicle's own motion.

## What is left out

- **The blur is flat**, in the plane of the rotor. Exactly from the side it almost vanishes, where a real
  one shows the height of its twisted blades.
- **A shadow map holds no half shadows.** The shadow of a blur is a pattern of fine dots that cover the
  same share of the ground. From close by one can see the dots.
- **Only propellers blur**, not the vehicle or the ground.
- **Blades don't bend.** Their coning and flapping are not drawn.

## What CI checks

`viewer/tests/browser/rotors.spec.ts` looks along the axis of the X500's propeller in Chromium, in front
of black and of gray. What the gray adds to the picture is what the propeller lets through.

| Property | Limit | Measured |
|---|---|---|
| A disk's opacity against (BLUR-2), at 144 points between 22% and 95% of the radius, both spins | within 0.012 | within 0.008 |
| A smear's opacity against (BLUR-3), at three sweeps, both spins, and with a rolling shutter | within 0.012 | within 0.009 |
| Largest change at any point of the picture when the speed rises by 2.5 rad/s, during the handover | 0.2 | 0.18 |
| the same after it | 0.1 | 0.08 |
| the same as the smear settles into a disk | 0.012 | 0.009 |
| Least mean opacity of the picture against the greatest, from solid blades to disk | 93% | 95% |

The picture has 255 levels, which is most of the 0.009. A small blur changes a lot at its edges by nature,
without any handover: that is the 0.08.

`viewer/tests/unit/coverage.test.ts` compares both formulas with blades counted at many moments of
the sweep. `propeller.test.ts` checks that blades turn to their rotor's angle, each its own way.
`crates/mjk-sim/tests/session.rs` checks the angles against the speeds, and that they don't depend on how
many steps are taken at once.
