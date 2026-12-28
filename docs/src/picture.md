# The picture

The [scene](daylight.md) is drawn in the light's own units. What the camera makes of it then goes through a few
steps before it is on the screen. Each does what light or a lens does, so none has a strength to choose by taste.
How many of them there are depends on the [quality](quality.md).

![The Holybro X500 V2 on the ground, at the level high](images/picture-high.png)

## Shade between things that are close

What stands on the ground keeps some of the sky's light from the ground beside it. The sun's shadow maps know
nothing of that, so without it an aircraft on the ground seems to float.

The viewer finds this shade in the picture itself: for each point it looks around in several directions for what
rises above it, up to 0.4 m away, and takes that share of the sky's light away ("ground truth" ambient occlusion,
Jiménez and others). Sunlight isn't touched.

For a ball of radius $`R`$ that lies on open ground, the light that is left is known. The ball hides this share of
the sky from ground at the distance $`D`$ from the ball's middle, counting the light from above more, as level
ground does:

```math
F = \left(\frac{R}{D}\right)^{3}
\qquad\text{(PIC-1)}
```

## Smooth edges from the pictures before

A point of the picture sees many things at a thin edge, but is drawn from one place in it. `medium` draws each point
of an edge from four places. `high` and `ultra` move the camera by a part of a point each time, and keep what earlier
pictures saw (temporal anti-aliasing). Every point is looked up where it was in the picture before, so that the
vehicle and the camera may move.

That fails for a turning rotor: through it one sees the ground, which moves in one way, while the rotor moves in
another. Its blades would leave ghosts behind. So everything transparent is drawn into a picture of its own, from
four places for each point, and laid over the smoothed one. It never gets into the pictures that are kept.

A fisheye needs more points in the middle than the screen has, so there the earlier pictures don't fit. It smooths
edges as `medium` does.

## Glare

No lens puts all light in its place. A good one spreads a few percent over the whole picture, most of it near where
it belongs: that is why the sun has a glow around it. The viewer takes 3% of every point's light and spreads it with
five blurs, each twice as wide as the one before. It adds no light: what is spread is missing in its place.

## One camera

One set of settings decides how bright a picture is, how far things smear, and what is sharp: the aperture $`N`$, the
time $`t`$ that the shutter is open, the sensitivity $`S`$, and the distance $`s`$ that the lens is focused on. The
light of the hour sets the first three ([Eq. (LIGHT-4)](daylight.md)), and the lens follows what flies.
`?shutter=60`, `?aperture=2` and `?focus=3` choose others. The sensitivity then makes up for the brightness.

### Motion blur

Whatever moves on the picture while the shutter is open leaves a streak. Each point knows how far it has moved since
the picture before; the share of that time in which the shutter was open says how long its streak is. A point then
takes the light of the others whose streaks cross it. What is nearer covers what is farther away, and what a streak
uncovers keeps the light that is seen beside it. A streak reaches at most 4% of the picture's height to each side.

A propeller's blades turn too far in one picture for this. They have a [smear of their own](rotor-appearance.md),
worked out exactly from the same shutter time, and are laid over the picture after this step. A flight that stands
still is drawn sharp.

### Depth of field

A lens of the focal length $`f`$ makes a disk out of a point infinitely far away. On a sensor of the height $`H`$,
24 mm as in a full-frame camera, its width is this share of the picture's height:

```math
c_\infty = \frac{f^{2}}{N\,(s - f)\,H}
\qquad\text{(PIC-2)}
```

and a point at the distance $`z`$ becomes a disk of the width

```math
c(z) = c_\infty \frac{\lvert z - s \rvert}{z}
\qquad\text{(PIC-3)}
```

By day the aperture is so small that hardly anything is out of focus. At dusk, or with `?aperture=2`, the hills behind
an aircraft go soft. The camera on the vehicle is always sharp: the lenses of such cameras are a few millimeters
long, and have everything from half a meter on in focus.

### Colored edges

The lens of a small, cheap camera bends blue light a little more than red. With `?lens=fisheye` the red picture is
0.15% larger than the green one, and the blue one 0.15% smaller, so edges far from the middle have a rim of color.
That is an ordinary amount for such a lens, and not measured from one.

## Leaving effects out

The list that **Picture** opens has a button for each effect: *Contact shade*, *Steady edges*, *Glare*,
*Motion blur*, *Focus* and *Color fringes*. The address keeps what is left out, as in `?without=motion,focus`. What
the [quality](quality.md) leaves out already has a button that can't be pressed. `?timing=on` lists what each effect
takes of the graphics card.

## What was measured

`viewer/tests/browser/effects.spec.ts` draws simple things whose light is known.

| Property | Limit | Measured |
|---|---|---|
| Ground beside a ball, 1.4 to 3 radii from where it touches, against (PIC-1) | up to 6% too bright | 3% to 5% too bright |
| Slanted stripes against the mean of 64 places in each point: how far `history` is off, over one picture alone | less than 1/4 | 0.22 |
| Light missing where a dark bar was one picture ago, turning 11° or 52° with each | less than 0.2% | 0 |
| The darkness of the bar where it is, against what it should be | within 0.5% | within 0.03% |
| All light of the picture with glare, over that without | 99% to 100% | 99.7%, the rest falls beside the picture |
| The streak of a thin line that moves by 12 points, against an even one | within 5% | within 2.1% |
| All light of the picture with the streak, over that without | 97% to 103% | 98.5% |
| Light of a moving thing that shines through a still one in front of it | less than 0.1% | 0 |
| The radius of a point out of focus, nearer and farther than the focus, against (PIC-3) | within 1 point | within 0.9 points |
| All light of that disk | 98% to 102% | 99.2% to 100.1% |

`viewer/tests/browser/spread.spec.ts` has the last five, with WebGL2 and with WebGPU.

The shade is a little weak because it stops 0.4 m away, and fades toward there.

## References

- J. Jiménez, X. Wu, A. Pesce, A. Jarabo, "Practical real-time strategies for accurate indirect occlusion,"
  *SIGGRAPH 2016* course notes.
- B. Karis, "High-quality temporal supersampling," *SIGGRAPH 2014* course notes.

The viewer uses three.js's versions of both; the notes were not read directly.
