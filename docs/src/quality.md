# Drawing quality

The viewer has four levels of quality, so that a small laptop and a large graphics card can each draw as much as
they manage ([#71](https://github.com/MatthewK84/MJKPhysics/issues/71)). The page finds
[the right one by itself](#what-the-page-finds-by-itself). To choose, use **Quality** in the list that
**Picture** opens, or `?quality=` in the address. Another level opens the page again and flies the same flight.
No level changes a flight: the fingerprint is the same in all of them.

| Level | Smooth edges | Shade between things | Glare | Motion blur | Focus | Points for each point of the page | Shadow maps | Shadows reach | Every height of the ground drawn up to |
|---|---|---|---|---|---|---|---|---|---|
| `low` | no | no | no | no | no | 1 | one of 1024 × 1024 | 12 m | 800 m |
| `medium` | from 4 samples | no | yes | no | no | 1 | two of 1024 × 1024 | 60 m | 1.3 km |
| `high`, the first that is tried | from the pictures before | 16 samples | yes | 12 samples | 32 samples | up to 2 | three of 2048 × 2048 | 300 m | 1.9 km |
| `ultra` | from the pictures before | 24 samples | yes | 24 samples | 64 samples | up to 2 | three of 4096 × 4096 | 300 m | 3.0 km |

[The picture](picture.md) says what the middle columns are, and [Hills](hills.md) the last one. *Points for each
point of the page* matters on screens with fine points, such as most laptops': at 2, the viewer draws four times as
many points as at 1. `viewer/src/quality/tiers.ts` has the levels. The pages about [plants](plants.md) and [clouds](clouds.md) say how
many of them each level draws.

## What the page finds by itself

A flight should move smoothly: 60 pictures a second, or as many as the screen shows if that is fewer. The page looks at how long
its pictures take, a second's worth at a time and without the slowest few, and changes two things:

1. **The number of points.** If pictures take more than 1.15 times their share, the next ones have fewer points, down to 0.52 times as many
   across and down, but never fewer than 0.6 for each point of the page. The time of most parts of a picture goes with the number
   of points, so one step is mostly enough. After four good seconds the page tries more again, and waits twice as long before
   the next try each time that was too much, up to a minute.
2. **The level,** if the fewest points are still too many. The page opens again with the next lower level, if the flight began less
   than half a minute ago, or showed fewer than 30 pictures yet, and nobody flies it by hand. It remembers the level
   for a week, in the browser's own storage, and begins with it the next time.

If fewer points don't make pictures faster, something else is slow, and the page goes back to all of them. A flight that stands
still is always drawn with every point, and so are [films](film.md) and pictures with a `?size=` of their own.

| To | Do this |
|---|---|
| have the page find the level again, from the first one | choose **Automatic** in **Quality** |
| keep a level whatever it takes | choose it there, or `?quality=high` in the address |
| always have every point | `?points=all` in the address |

## What a picture takes

`?timing=on` lists over the scene what each picture takes, averaged over a second:

| Row | What it is |
|---|---|
| Scene, Shadows, Outline and so on | the graphics card's time for each part of the picture |
| Graphics card | all of those together |
| Processor | the page's own work: moving the vehicle, the instruments, and telling the graphics card what to draw |

The graphics card and the processor work side by side. To draw 60 pictures a second, each has to finish within
16.7 ms.

The graphics card times itself. A browser that keeps the times back shows *not known*. With WebGL2, only one time can be
taken at once, so the shadows are counted with the scene. Browsers round these times to 0.1 ms, which the average
evens out.

With WebGPU, the viewer reads when each step of a picture began and ended. Many graphics cards, Apple's among them, begin a step
before the last one is done, so the lengths of the steps can't be added up. Each moment counts once instead, for the step that
began first. Together, the parts are the time that the card was busy.

WebGPU takes as many pictures as it is given, so a page that draws faster than the graphics card does would show
the flight later and later. The viewer never has more than three pictures waiting: while the card catches up it
draws nothing, and the frame rate shown is the card's.

A flight that stands still is drawn until it looks its best, which takes 5 pictures, or 40 at the levels that smooth
edges from the pictures before. Then the graphics card rests until something changes: the moment, the camera, the size
of the page, the overlays or what has been loaded. With `?timing=on` it goes on, so that there is something to measure.

Below the times is how much there was to draw: every call and every triangle, those for the shadows and the
reflections included.

`?size=1920x1080` draws a picture of that size, whatever the screen, and fits it into the page.

## What a picture is made of

How much there is to draw in one picture, everything counted that the shadows and reflections take:

| Level | X500, hovering over the pad | X8, over the foothills |
|---|---|---|
| `low` | 19 drawings, 0.19 million triangles | 15 drawings, 0.14 million triangles |
| `medium` | 57 drawings, 0.46 million triangles | 37 drawings, 0.27 million triangles |
| `high` | 131 drawings, 2.51 million triangles | 76 drawings, 1.11 million triangles |
| `ultra` | 131 drawings, 5.58 million triangles | 92 drawings, 3.61 million triangles |

These are from `?timing=on` with WebGL2, for `x500-hover` after 8 s with the orbiting camera and for `x8-foothills` after 62 s, in
pictures of 320 × 180 points. The numbers of drawings and triangles say little about clouds, shade and focus: those take their time for each point of the picture.
How fast they are drawn on a real graphics card is [below](#measured).

## WebGPU and WebGL2

The viewer draws with WebGPU where the browser has it, and else with WebGL2. Every level and every effect is there with both,
from the same code: three.js translates it into the language of each. **Graphics** in the strip above the scene says which one draws.

| Feature | WebGPU | WebGL2 | Compared by |
|---|---|---|---|
| Vehicles, ground, shadows, sky, shade and smooth edges | yes | yes | `graphics.spec.ts`, at noon |
| Haze, mist and low light | yes | yes | the same file, in the evening |
| Motion blur and focus | yes | yes | `spread.spec.ts` |
| Clouds and their shadows | yes | yes | `clouds.spec.ts` |
| Grass and trees in the wind and under rotors | yes | yes | `plants.spec.ts` |
| Dust and spray | yes | yes | `raised.spec.ts` |
| Glare, colored edges, the fisheye | yes | yes | not compared, tested with WebGL2 |
| Time for each part of a picture | yes | the shadows are counted with the scene | `graphics.spec.ts` |
| At most three pictures wait for the graphics card | the page sees to it | the browser sees to it | `viewer/tests/unit/quality.test.ts` |

The files are in `viewer/tests/browser/`. CI's Chromium draws both in software.

## The benchmark

**[Run the benchmark](demo/benchmark.html)** on your own computer: it draws every level at 1920 × 1080 in four
views, which takes about three minutes: a quadrotor, a fixed wing, another one right above the
[foothills](hills.md), and a fisheye. **Copy results** then puts a table into the clipboard, with the names of the graphics card and the browser. Nothing is sent anywhere.

Add `?graphics=webgl2` to its address to measure WebGL2 instead of WebGPU.

- **Keep the page in front.** Browsers pause a page behind other windows or tabs, or when the screen sleeps. The benchmark
  waits then, and starts the step over when the page is seen again.
- **Nothing was drawn** for half a minute means that a step failed. What the viewer said about it stands behind that.
- **Frames/s** can't be higher than the screen's own rate. The columns with milliseconds show how much
  is left.
- **60 fps** says *yes* from 59 pictures a second, since a screen that shows 60 seldom shows quite as many.
- **Plug a laptop in.** Many draw more slowly on the battery.

### Measured

On an Apple M2 Pro, whose graphics are part of its processor, with WebGPU in Chrome 157 at 1920 × 1080, on a screen that
shows 120 pictures a second:

| Level | View | Pictures a second | Longest wait for one | Processor | Graphics card |
|---|---|---|---|---|---|
| `low` | quadrotor | 120 | 9 ms | 1.1 ms | 2.9 ms |
| | fixed wing | 120 | 9 ms | 0.9 ms | 3.3 ms |
| | foothills | 120 | 10 ms | 1.0 ms | 3.4 ms |
| | fisheye | 120 | 9 ms | 1.2 ms | 4.5 ms |
| `medium` | quadrotor | 120 | 10 ms | 2.6 ms | 4.6 ms |
| | fixed wing | 120 | 9 ms | 1.9 ms | 4.5 ms |
| | foothills | 120 | 10 ms | 1.9 ms | 4.7 ms |
| | fisheye | 120 | 9 ms | 2.7 ms | 6.2 ms |
| `high` | quadrotor | 120 | 9 ms | 3.9 ms | 7.1 ms |
| | fixed wing | 120 | 9 ms | 3.1 ms | 6.6 ms |
| | foothills | 120 | 9 ms | 3.0 ms | 6.4 ms |
| | fisheye | 112 | 18 ms | 4.3 ms | 8.8 ms |
| `ultra` | quadrotor | 92 | 18 ms | 4.8 ms | 10.7 ms |
| | fixed wing | 120 | 9 ms | 3.5 ms | 6.9 ms |
| | foothills | 120 | 9 ms | 4.6 ms | 8.0 ms |
| | fisheye | 72 | 18 ms | 5.6 ms | 13.7 ms |

The goal is 60 pictures a second at `medium` on a computer without a graphics card of its own, the hills of 10 × 10 km
included. This one draws twice as many, and more than 60 at every level.

Where the graphics card's time goes for the quadrotor, in milliseconds:

| Part | `low` | `medium` | `high` | `ultra` |
|---|---|---|---|---|
| Scene | 2.4 | 3.5 | 2.5 | 4.0 |
| Focus | – | – | 2.0 | 3.1 |
| Outline | – | – | 1.0 | 1.1 |
| Shadows | 0.1 | 0.1 | 0.4 | 1.0 |
| Glare | – | 0.7 | 0.3 | 0.3 |
| Motion blur | – | – | 0.3 | 0.4 |
| Output | 0.4 | 0.3 | 0.2 | 0.2 |
| Smoothing | – | – | 0.2 | 0.2 |
| Transparent | – | – | 0.2 | 0.2 |
| Occlusion | – | – | 0.1 | 0.2 |

What two parts take at once counts for the one that began first, so a part's number can be smaller at a higher level.
At `medium`, smooth edges are part of the scene: it is drawn from 4 samples.

This is one computer and one run. Slower ones have not been measured.

## What CI checks

| Property | Check |
|---|---|
| WebGPU draws the picture that WebGL2 does | `viewer/tests/browser/graphics.spec.ts` draws one scene with both in software, at noon and in the evening, and compares the light of 640 squares of the two pictures: the worst is 3.4% off, 8% is allowed |
| The viewer flies with WebGPU | the same file, which also reads the times of the picture's parts |
| Another level shows the same flight | the same file, and `viewer/tests/unit/address.test.ts` |
| The benchmark measures | the same file runs its first step |
| Levels ask for more from one to the next, and what a graphics card does at once counts once | `viewer/tests/unit/quality.test.ts` |
| The page takes as few points as it needs, tries more now and then, and is not misled by a slow screen or one late picture | `viewer/tests/unit/pacer.test.ts`, with made-up graphics cards |
| A computer that is too slow gets fewer points, then a lower level, and the same flight | `viewer/tests/browser/graphics.spec.ts`, on CI's machines, which are |
| No more than three pictures wait for the graphics card | `viewer/tests/unit/quality.test.ts` |
| A flight that stands still is drawn a few times, and again when something changes | the same file |

CI has no graphics card, so it can't say how fast any level is. That takes [the benchmark](#the-benchmark) on a computer with one.
How fast the engine computes the flight itself is on the page about [speed](performance.md).
