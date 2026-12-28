# Hills

The viewer draws ground out to 41 km around the terrain's middle
([#62](https://github.com/MatthewK84/MJKPhysics/issues/62)). `viewer/src/terrain/` has its shape, and
[The ground](ground.md) what it is made of.

![An aircraft with swept wings over green foothills, with rock faces ahead](images/scenery-hills.png)

## What is drawn

| A flight over | Is drawn over |
|---|---|
| a [terrain file](terrain.md) or a grid of heights | those heights: what looks like a touch is one |
| level ground | level ground to 1 km from the start, and real hills from 1.6 km on |
| a [slope](scenarios.md#ground) | the slope to 100 m from the start, and real hills from 600 m on |

Between the two distances one goes over into the other. The hills are those of `terrain/boulder-foothills.terrain`,
with the start on the plain, 5 km east of the mountains. They are only a picture: a flight that has no uneven ground
in its scenario cannot touch them, and `viewer/tests/grounds.test.ts` checks that no example flies through them.

Beyond the last heights of a terrain the ground goes down to a plain within 6 km. The engine has no ground there.

The 2 MB of heights come after the first picture, like the photos, unless the flight itself is over them.

## Fine near by, coarse far away

A million heights are two million triangles, more than a picture needs: a cell of 10 m that is 5 km away is about a
point wide. So the ground is cut into squares that all have the same number of triangles. Near the camera they are
small. From one distance to twice that distance they are twice as wide, and so on, in up to ten levels.

Where two levels meet, one has points that the other lacks, and the ground would tear there. So in the last fifth of
each level the points that the next one lacks slide onto its triangles. They arrive just before it begins, so the
ground has no cracks and nothing jumps as the camera moves. This is Strugar's CDLOD. The graphics card does the
sliding, for a square that is the same every time, so a picture costs one draw call.

Distances for this are counted over the map, together with the camera's height above the ground. That is the same for
every square, so two that share a point agree where it is.

| [Level](quality.md) | Cells along a square | Finest cells reach | Triangles all around | Far ground is off by at most |
|---|---|---|---|---|
| `low` | 16 | 800 m | 0.31 million | 26 points |
| `medium` | 16 | 1.3 km | 0.65 million | 14 points |
| `high` | 32 | 1.9 km | 1.40 million | 11 points |
| `ultra` | 32 | 3.0 km | 2.69 million | 7 points |

A camera sees a sixth to a quarter of those triangles; squares out of sight are left out. The last column is the
worst place in four pictures of the foothills, on the edge of a cliff, in points of a picture 1080 high. In the
first four fifths of the finest level the ground is exactly the engine's.

## The light on it

How steeply the ground rises comes from the heights on either side of each point, in a picture of its own. Every point
on the screen looks it up, so the light on a hill does not change where the triangles do.

## Limits

- **Hills cast no shadows.** They are darker where they face away from the sun, but don't shade one another.
- **The heights are 10 m apart.** A cliff is a steep slope, and there are no houses, roads or trees.
- **A slope with a start on it** has no hills within 600 m, so a long flight up it leaves the slope that the engine has.

## Checks

| Property | Check |
|---|---|
| The squares meet without a gap, from four places | `viewer/tests/unit/terrain.test.ts` finds every edge of 300,000 triangles in a second triangle |
| The sliding ends before the next level begins, at every level of quality | the same file |
| Between the heights the ground has the engine's two triangles | the same file and `crates/mjk-contact/tests/terrain.rs` share a field and its heights |
| The graphics card draws the ground where the engine has it, with no holes | `viewer/tests/browser/terrain.spec.ts` draws the place of each point, from 2 m to 3 km up |
| A vehicle that lands on a hillside stands on the one that is drawn | `viewer/tests/grounds.test.ts` |

## References

- F. Strugar, [*Continuous Distance-Dependent Level of Detail for Rendering
  Heightmaps*](https://github.com/fstrugar/CDLOD), 2010
