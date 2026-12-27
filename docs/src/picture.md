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

## What was measured

`viewer/tests/browser/effects.spec.ts` draws simple things whose light is known.

| Property | Limit | Measured |
|---|---|---|
| Ground beside a ball, 1.4 to 3 radii from where it touches, against (PIC-1) | up to 6% too bright | 3% to 5% too bright |
| Slanted stripes against the mean of 64 places in each point: how far `history` is off, over one picture alone | less than 1/4 | 0.22 |
| Light missing where a dark bar was one picture ago, turning 11° or 52° with each | less than 0.2% | 0 |
| The darkness of the bar where it is, against what it should be | within 0.5% | within 0.03% |
| All light of the picture with glare, over that without | 99% to 100% | 99.7%, the rest falls beside the picture |

The shade is a little weak because it stops 0.4 m away, and fades toward there.

## References

- J. Jiménez, X. Wu, A. Pesce, A. Jarabo, "Practical real-time strategies for accurate indirect occlusion,"
  *SIGGRAPH 2016* course notes.
- B. Karis, "High-quality temporal supersampling," *SIGGRAPH 2014* course notes.

The viewer uses three.js's versions of both; the notes were not read directly.
